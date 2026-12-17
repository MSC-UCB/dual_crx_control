"""Acceptance check of the physical arms: plan, clearance, verdicts and baselines (no ROS).

scripts/setup/check_motion.py (motion/motion_check_runner.py) runs the existing
joint_sine.py / joint_step.py once per case from config/check_motion.yaml and judges
each run's summary.json with judge() below. Criteria A1-A13 are absolute; R1-R8
compare with config/check_motion_baseline.yaml when its configuration fingerprint
matches. Plan: agents/journals/2026-12-16/01-plan-check-motion.md.

Everything here is a pure function of its inputs so it can be tested offline; the
URDF geometry needs only urdf_parser_py.
"""

from dataclasses import asdict, dataclass, field
import math
from pathlib import Path
import statistics

import numpy as np
import yaml

from dual_crx_control.robot.initial_pose import load_initial_degrees

SIDES = ('left', 'right')
GROUPS = ('single', 'dual', 'all')
SCRIPTS = {'joint_sine': 'joint_sine.py', 'joint_step': 'joint_step.py'}
PASS, WARN, FAIL, SKIP = 'PASS', 'WARN', 'FAIL', 'SKIP'
LEVEL_ORDER = {SKIP: 0, PASS: 1, WARN: 2, FAIL: 3}
# Hard caps (user decision D4, 2026-12-16), deliberately not in the YAML file.
MAX_AMPLITUDE_DEG = 5.
MAX_SINE_SPEED_DEG_S = 30.
MAX_SINE_FREQ_HZ = 4.
LIMIT_MARGIN_DEG = 1.          # same margin as the interpolator's target check
# Script defaults the plan relies on (motion/joint_test.py, motion/joint_sine.py).
INITIAL_HOLD_S, FINAL_HOLD_S, RAMP_S = 1., .5, 1.
STARTUP_S = 2.                 # node start, discovery and saving, per case (estimate)
# Fingerprint fields that must match the baseline; the others are only recorded.
MATCH_KEYS = ('method', 'input_rate_hz', 'acceleration_limit_fraction', 'jerk_limit_fraction',
              'ruckig_target_timeout', 'out_cmd_interp_buff_target', 'payload', 'speed_clamp_limit')
BASELINE_ENTRY_METRICS = ('lag_ms', 'delay_tg_fb_ms', 'gain', 'err_rms', 'err_max', 'delay_50_ms', 'rise_10_90_ms')
# Loggers whose WARN/ERROR during a case fail it (A5).
STACK_LOGGERS = ('joint_interpolation', 'collision_force_limiter')


# ---------- configuration ----------

def _config_file(name):
    package = Path(__file__).resolve().parents[3]
    if (package / 'package.xml').is_file():          # source checkout / symlink install
        return package / 'config' / name
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('dual_crx_control')) / 'config' / name


def config_path():
    return _config_file('check_motion.yaml')


def baseline_path():
    return _config_file('check_motion_baseline.yaml')


def check_spec(name, spec):
    """Raise ValueError if a case is malformed or beyond the D4 caps."""
    script = spec.get('script')
    if script not in SCRIPTS:
        raise ValueError(f'case {name}: script must be one of {sorted(SCRIPTS)}')
    if script == 'joint_sine':
        a, period, duration = (float(spec[k]) for k in ('amplitude_deg', 'period', 'duration'))
        if not all(math.isfinite(x) and x > 0 for x in (a, period, duration)):
            raise ValueError(f'case {name}: amplitude, period and duration must be positive')
        if duration < 2 * RAMP_S + period:
            raise ValueError(f'case {name}: duration must cover both {RAMP_S:g} s ramps and one period')
        if spec.get('send_derivatives', 'none') not in ('none', 'velocity', 'acceleration'):
            raise ValueError(f'case {name}: send_derivatives must be none, velocity or acceleration')
        speed = a * 2 * math.pi / period
        if a > MAX_AMPLITUDE_DEG or speed > MAX_SINE_SPEED_DEG_S or 1 / period > MAX_SINE_FREQ_HZ:
            raise ValueError(f'case {name}: beyond the caps ({MAX_AMPLITUDE_DEG:g} deg, '
                             f'{MAX_SINE_SPEED_DEG_S:g} deg/s, {MAX_SINE_FREQ_HZ:g} Hz)')
    else:
        step, hold, repeats = float(spec['step_deg']), float(spec['hold']), int(spec['repeats'])
        if not (math.isfinite(step) and 0 < step <= MAX_AMPLITUDE_DEG):
            raise ValueError(f'case {name}: step_deg must be in (0, {MAX_AMPLITUDE_DEG:g}]')
        if not (math.isfinite(hold) and hold > 0 and repeats >= 1):
            raise ValueError(f'case {name}: hold must be positive and repeats at least 1')


def load_config(path=None):
    path = config_path() if path is None else Path(path)
    config = yaml.safe_load(path.read_text())
    for key in ('poses', 'cases', 'tiers', 'thresholds', 'relative', 'clearance'):
        if not isinstance(config.get(key), dict):
            raise ValueError(f'{path}: missing section {key}')
    for name, spec in config['cases'].items():
        check_spec(name, spec)
    for tier, spec in config['tiers'].items():
        for group in GROUPS:
            for name in spec.get(group) or []:
                if name not in config['cases']:
                    raise ValueError(f'{path}: tier {tier} uses unknown case {name}')
        for pose in spec.get('poses') or []:
            pose_degrees(config, pose)
    return config


def pose_degrees(config, name):
    """{side: six ROS degrees} for a pose name; 'default' is config/initial_pose.yaml."""
    if name == 'default':
        return load_initial_degrees()
    pose = (config.get('poses') or {}).get(name)
    if not isinstance(pose, dict) or set(pose) != set(SIDES):
        raise ValueError(f'unknown pose {name!r}')
    for side, values in pose.items():
        if len(values) != 6 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
            raise ValueError(f'pose {name}: {side} needs six finite angles')
    return {side: [float(v) for v in pose[side]] for side in SIDES}


# ---------- plan ----------

@dataclass
class Case:
    id: str
    pose: str
    group: str
    name: str
    arms: tuple
    joints: tuple
    spec: dict
    direction: int = 1
    skip: str = None
    clearance: dict = field(default_factory=dict)

    @property
    def script(self):
        return SCRIPTS[self.spec['script']]

    @property
    def is_sine(self):
        return self.spec['script'] == 'joint_sine'

    @property
    def amplitude_deg(self):
        return float(self.spec['amplitude_deg'] if self.is_sine else self.spec['step_deg'])

    @property
    def run_seconds(self):
        motion = (float(self.spec['duration']) if self.is_sine
                  else 2 * float(self.spec['hold']) * int(self.spec['repeats']))
        return INITIAL_HOLD_S + motion + FINAL_HOLD_S

    @property
    def group_key(self):
        """Cases sharing this key are skipped together after a high force (D10)."""
        return (self.pose, self.arms, self.joints)

    def to_dict(self):
        return asdict(self) | {'script': self.script, 'run_seconds': self.run_seconds}


def joints_text(joints):
    return 'J1-J6' if tuple(joints) == tuple(range(1, 7)) else '+'.join(f'J{j}' for j in joints)


def case_id(pose, arms, joints, name):
    return f'{pose}/{"+".join(arms)}/{joints_text(joints)}/{name}'


def build_plan(config, tier, *, poses=None, arms=SIDES, joints=range(1, 7), skip=(), method='ruckig'):
    """Ordered cases: per pose, single-arm (arm, joint, small to large), dual-arm, all joints.

    Selections only remove cases. Dual-arm cases need both arms; all-joint cases need
    both arms and all six joints. A case that sends derivatives is skipped (SKIP)
    unless the interpolator is Ruckig, the only method that uses them. Cases listed
    under `exclude` in the configuration stay in the plan as SKIP with the reason
    (known characteristics, not failures).
    """
    if tier not in config['tiers']:
        raise ValueError(f'unknown tier {tier!r}; choose from {sorted(config["tiers"])}')
    exclusions = config.get('exclude') or []
    for rule in exclusions:
        unknown = [n for n in rule['cases'] if n not in config['cases']]
        if unknown or not rule.get('reason') or not set(rule['joints']) <= set(range(1, 7)):
            raise ValueError(f'bad exclude entry {rule!r}: needs known cases, joints 1-6 and a reason')
    spec = config['tiers'][tier]
    poses = list(spec.get('poses') or ['default']) if poses is None else list(poses)
    for pose in poses:
        pose_degrees(config, pose)
    arms = tuple(s for s in SIDES if s in arms)
    joints = tuple(sorted(set(joints)))
    plan = []

    def add(pose, group, name, case_arms, case_joints):
        if name in skip:
            return
        case = Case(case_id(pose, case_arms, case_joints, name), pose, group, name, case_arms,
                    case_joints, dict(config['cases'][name]))
        if case.is_sine and case.spec.get('send_derivatives', 'none') != 'none' and method != 'ruckig':
            case.skip = f'method {method} ignores target velocities and accelerations'
        for rule in exclusions:
            if name in rule['cases'] and set(case_joints) & set(rule['joints']):
                case.skip = f'excluded for J{"/J".join(map(str, rule["joints"]))}: {rule["reason"]}'
        plan.append(case)

    for pose in poses:
        for arm in arms:
            for joint in joints:
                for name in spec.get('single') or []:
                    add(pose, 'single', name, (arm,), (joint,))
        if len(arms) == 2:
            for joint in joints:
                for name in spec.get('dual') or []:
                    add(pose, 'dual', name, arms, (joint,))
            if joints == tuple(range(1, 7)):
                for name in spec.get('all') or []:
                    add(pose, 'all', name, arms, joints)
    return plan


def case_argv(case, rate, output_dir):
    """Arguments for the case's script (after the executable)."""
    s = case.spec
    argv = ['--yes', '--arms', *case.arms, '--joints', *map(str, case.joints),
            '--rate', f'{rate:g}', '--output-dir', str(output_dir)]
    if case.is_sine:
        argv += ['--amplitude-deg', f'{float(s["amplitude_deg"]):g}', '--period', f'{float(s["period"]):g}',
                 '--duration', f'{float(s["duration"]):g}',
                 '--send-derivatives', s.get('send_derivatives', 'none')]
    else:
        argv += ['--step-deg', f'{case.direction * float(s["step_deg"]):g}', '--hold', f'{float(s["hold"]):g}',
                 '--repeats', str(int(s['repeats']))]
    return argv


def plan_seconds(plan):
    return sum(c.run_seconds + STARTUP_S for c in plan if not c.skip)


def scope(plan):
    """What a pass covers, from the cases that run."""
    run = [c for c in plan if not c.skip]
    sines = [c for c in run if c.is_sine]
    return {
        'poses': sorted({c.pose for c in run}, key=lambda p: (p != 'default', p)),
        'max_amplitude_deg': max((c.amplitude_deg for c in run), default=0.),
        'max_sine_speed_deg_s': max((c.amplitude_deg * 2 * math.pi / float(c.spec['period']) for c in sines),
                                    default=0.),
        'max_sine_freq_hz': max((1 / float(c.spec['period']) for c in sines), default=0.),
        'arms': sorted({a for c in run for a in c.arms}, key=SIDES.index),
        'joints': sorted({j for c in run for j in c.joints}),
    }


# ---------- geometry and clearance ----------

def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_rotation(axis, angle):
    k = np.asarray(axis, dtype=float)
    k /= np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


class ArmGeometry:
    """World positions of points along one arm, from the URDF.

    points(q) returns J2 axis, elbow (J3 axis), wrist (J5 axis), flange, TCP and the
    tip of a hand of `hand_length` along the flange X axis (the TCP direction).
    """

    def __init__(self, description, side, hand_length):
        from urdf_parser_py.urdf import URDF
        robot = URDF.from_xml_string(description)
        names = robot.get_chain('world', f'{side}_tcp', joints=True, links=False, fixed=True)
        self.steps, self.lower, self.upper = [], [], []
        for name in names:
            joint = robot.joint_map[name]
            origin = joint.origin
            xyz = np.array(origin.xyz if origin is not None and origin.xyz is not None else [0., 0., 0.])
            rpy = origin.rpy if origin is not None and origin.rpy is not None else [0., 0., 0.]
            index = None
            if joint.type == 'revolute':
                index = int(name.rsplit('J', 1)[1]) - 1
                self.lower.append(joint.limit.lower)
                self.upper.append(joint.limit.upper)
            self.steps.append((name, xyz, _rpy(*rpy), index, joint.axis, joint.child))
        if len(self.lower) != 6:
            raise ValueError(f'{side}: expected six revolute joints to {side}_tcp')
        self.lower, self.upper = np.array(self.lower), np.array(self.upper)
        self.side, self.hand_length = side, float(hand_length)

    def points(self, q):
        position, rotation = np.zeros(3), np.eye(3)
        axes, flange = {}, None
        for name, xyz, rot, index, axis, child in self.steps:
            position = position + rotation @ xyz
            rotation = rotation @ rot
            if index is not None:
                axes[index] = position.copy()
                rotation = rotation @ _axis_rotation(axis, q[index])
            if child == f'{self.side}_flange':
                flange = (position.copy(), rotation.copy())
        tcp = position
        tip = flange[0] + self.hand_length * flange[1][:, 0]
        return {'j2': axes[1], 'elbow': axes[2], 'wrist': axes[4], 'flange': flange[0], 'tcp': tcp, 'tip': tip}


LOW_POINTS = ('wrist', 'flange', 'tcp', 'tip')
SKELETON = ('j2', 'elbow', 'wrist', 'flange', 'tip')


def segment_distance(p1, q1, p2, q2, eps=1e-12):
    """Shortest distance between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a <= eps and e <= eps:
        return float(np.linalg.norm(r))
    if a <= eps:
        s, t = 0., min(max(f / e, 0.), 1.)
    else:
        c = d1 @ r
        if e <= eps:
            s, t = min(max(-c / a, 0.), 1.), 0.
        else:
            b = d1 @ d2
            denom = a * e - b * b
            s = min(max((b * f - c * e) / denom, 0.), 1.) if denom > eps else 0.
            t = (b * s + f) / e
            if t < 0.:
                s, t = min(max(-c / a, 0.), 1.), 0.
            elif t > 1.:
                s, t = min(max((b - c) / a, 0.), 1.), 1.
    return float(np.linalg.norm(p1 + d1 * s - (p2 + d2 * t)))


def skeleton_distance(a, b):
    pa, pb = [a[k] for k in SKELETON], [b[k] for k in SKELETON]
    return min(segment_distance(pa[i], pa[i + 1], pb[k], pb[k + 1])
               for i in range(len(pa) - 1) for k in range(len(pb) - 1))


def sweep(case, pose_rad, geometry, direction=None, samples=11):
    """Lowest point of the moving arms and the smallest gap between the arms over the motion."""
    direction = case.direction if direction is None else direction
    amplitude = math.radians(case.amplitude_deg)
    offsets = (np.linspace(-amplitude, amplitude, samples) if case.is_sine
               else np.linspace(0., direction * amplitude, samples))
    lowest, gap = math.inf, math.inf
    limit_hit = None
    margin = math.radians(LIMIT_MARGIN_DEG)
    for s in offsets:
        q = {side: np.array(v, dtype=float) for side, v in pose_rad.items()}
        for side in case.arms:
            for j in case.joints:
                q[side][j - 1] += s
        points = {side: geometry[side].points(q[side]) for side in geometry}
        for side in case.arms:
            g = geometry[side]
            bad = np.flatnonzero((q[side] < g.lower + margin) | (q[side] > g.upper - margin))
            if len(bad) and limit_hit is None:
                limit_hit = f'{side} J{bad[0] + 1} within {LIMIT_MARGIN_DEG:g} deg of its limit'
            lowest = min(lowest, min(points[side][k][2] for k in LOW_POINTS))
        if len(points) == 2:
            gap = min(gap, skeleton_distance(points['left'], points['right']))
    return {'lowest_m': float(lowest), 'arm_gap_m': None if math.isinf(gap) else float(gap), 'limit': limit_hit}


DIRECTION_TIE_M = .005


def apply_clearance(plan, config, geometry):
    """Fill case.clearance, choose the step sign and skip cases that do not fit (D15).

    `geometry` maps side -> ArmGeometry for the arms in the robot description. All
    steps of one pose, arm(s) and joint go to the same side: the one with more
    clearance for the largest of them (within 5 mm: positive). Both arms of a
    dual-arm step use the same sign. `step_directions` in the configuration
    (e.g. `default/left/J2: -1`) fixes the sign instead; the clearance check still runs.
    """
    c = config['clearance']
    hand_radius, table = float(c['hand_radius_m']), float(c['table_z_m'])
    min_table, min_gap = float(c['min_table_clearance_m']), float(c['min_arm_gap_m'])
    poses = {}

    def evaluate(case, direction):
        if case.pose not in poses:
            degrees = pose_degrees(config, case.pose)
            poses[case.pose] = {s: np.radians(degrees[s]) for s in geometry}
        result = sweep(case, poses[case.pose], geometry, direction)
        result['table_clearance_m'] = result['lowest_m'] - hand_radius - table
        score = result['table_clearance_m'] - min_table
        if result['arm_gap_m'] is not None:
            score = min(score, result['arm_gap_m'] - min_gap)
        return result, score

    for case in plan:
        if not case.skip and any(side not in geometry for side in case.arms):
            case.skip = 'arm missing from the robot description'
    largest = {}
    for case in plan:
        if not case.skip and not case.is_sine:
            if case.group_key not in largest or case.amplitude_deg > largest[case.group_key].amplitude_deg:
                largest[case.group_key] = case
    fixed = config.get('step_directions') or {}
    for name, sign in fixed.items():
        if sign not in (1, -1):
            raise ValueError(f'step_directions[{name}] must be 1 or -1, not {sign!r}')
    direction = {}
    for key, c in largest.items():
        name = c.id.rsplit('/', 1)[0]
        direction[key] = (fixed[name] if name in fixed
                          else -1 if evaluate(c, -1)[1] > evaluate(c, 1)[1] + DIRECTION_TIE_M else 1)
    for case in plan:
        if case.skip:
            continue
        if not case.is_sine:
            case.direction = direction[case.group_key]
        result, _ = evaluate(case, case.direction)
        case.clearance = result
        if result['limit']:
            case.skip = result['limit']
        elif result['table_clearance_m'] < min_table:
            case.skip = (f'table clearance {result["table_clearance_m"]:.3f} m < {min_table:g} m '
                         f'(lowest point {result["lowest_m"]:.3f} m, hand radius {hand_radius:g} m)')
        elif result['arm_gap_m'] is not None and result['arm_gap_m'] < min_gap:
            case.skip = f'arm gap {result["arm_gap_m"]:.3f} m < {min_gap:g} m'
    return plan


# ---------- judging one case ----------

def _check(code, level, message, value=None, limit=None, arm=None):
    """One judged criterion. arm: the arm it was measured on, or None if it concerns the
    whole case (gate, limiter, alarms, ...); the overview counts it only for that arm."""
    return {'code': code, 'level': level, 'message': message, 'value': value, 'limit': limit, 'arm': arm}


def _arm_check(arm, code, level, message, value=None, limit=None):
    return _check(code, level, f'{arm}: {message}', value, limit, arm)


def _by_arm(entries):
    out = {}
    for e in entries:
        out.setdefault(e['arm'], []).append(e)
    return out


def worst(levels):
    levels = list(levels)
    return max(levels, key=LEVEL_ORDER.get) if levels else SKIP


def _values(entries, key):
    return [e['metrics'].get(key) for e in entries if e['metrics'].get(key) is not None]


def entry_metrics(entry):
    """Per (arm, joint) values used by the relative criteria and the baseline."""
    m = entry['metrics']
    out = {k: m.get(k) for k in ('lag_ms', 'delay_tg_fb_ms', 'gain', 'err_rms', 'err_max', 'sine_freq_hz')}
    for key in ('delay_50_ms', 'rise_10_90_ms'):
        values = [s[key] for s in entry.get('steps') or [] if s.get(key) is not None]
        out[key] = statistics.fmean(values) if values else None
    return out


def entry_key(entry):
    return f'{entry["arm"]}/J{entry["joint"]}'


def max_force(summary):
    values = [v for v in (summary.get('max_force') or {}).values() if v is not None]
    return max(values) if values else None


def judge(case, run, monitor, config, *, baseline=None, baseline_note=None, single_lags=None, mock=False):
    """Checks for one executed case.

    run: {'returncode', 'timed_out', 'summary' (summary.json dict or None), 'outcome'}.
    monitor: what the parent's monitor saw while the case's process ran:
      {'gate': [non-ACTIVE states], 'limiter': [non-ARMED states], 'limiter_seen': bool,
       'rosout': [warning texts], 'idle_motion_deg': {arm: deg}}.
    baseline: the baseline entry for this case or None (baseline_note says why).
    single_lags: {(pose, arm, joint): command->feedback lag of the single-arm cases}.
    Returns {'level', 'checks', 'abort', 'stop_group'}.
    """
    t, rel = config['thresholds'], config['relative']
    summary = run.get('summary')
    checks, abort, stop_group = [], False, False

    # A4 first: without a completed run there is nothing else to judge.
    completed = (run.get('returncode') == 0 and not run.get('timed_out') and summary is not None
                 and run.get('outcome') == 'completed')
    if not completed:
        why = ('timed out' if run.get('timed_out') else f'exit code {run.get("returncode")}'
               if run.get('returncode') != 0 else 'no summary.json' if summary is None
               else f'outcome {run.get("outcome")!r}')
        checks.append(_check('A4', FAIL, f'run did not complete: {why}'))
        abort = True
    else:
        checks.append(_check('A4', PASS, 'run completed'))
    events = (summary or {}).get('events') or []

    # A1: gate. Non-ACTIVE during the motion (the run's own events) or a failed run stops
    # everything; one that only the monitor saw around start or end is a startup problem.
    during = [e for e in events if e['source'] == 'interpolation' and e['level'] == 'warn']
    if during:
        checks.append(_check('A1', FAIL, f'gate left ACTIVE during the motion: {during[0]["label"]}'))
        abort = True
    elif monitor.get('gate'):
        checks.append(_check('A1', FAIL, f'gate left ACTIVE while the case started or ended '
                                         f'(startup, issue #13/#14): {monitor["gate"][0]}'))
    else:
        checks.append(_check('A1', PASS, 'gate stayed ACTIVE'))

    # A2: limiter.
    tripped = [e for e in events if e['source'] == 'limiter' and e['level'] == 'crit']
    if tripped or monitor.get('limiter'):
        checks.append(_check('A2', FAIL, 'limiter left ARMED: ' +
                             (tripped[0]['label'] if tripped else str(monitor['limiter'][0]))))
        abort = True
    elif not monitor.get('limiter_seen'):
        checks.append(_check('A2', SKIP if mock else FAIL, 'no limiter state received'))
        abort = abort or not mock
    else:
        checks.append(_check('A2', PASS, 'limiter stayed ARMED'))

    # A3: controller alarm, contact stop, speed scaling.
    controller = [e for e in events if (e['source'].endswith('/error_code') and e['level'] == 'crit')
                  or (e['source'].endswith('/contact_stop') and (e['level'] == 'crit' or 'ESCP' in e['label']))
                  or (e['source'].endswith('/speed_scaling') and e['level'] == 'warn')]
    if controller:
        checks.append(_check('A3', FAIL, f'controller: {controller[0]["label"]}'))
        abort = True
    elif mock:
        checks.append(_check('A3', SKIP, 'mock: no controller status'))
    else:
        checks.append(_check('A3', PASS, 'no alarm, contact stop or speed scaling'))

    # A5: stack warnings.
    if monitor.get('rosout'):
        checks.append(_check('A5', FAIL, f'{len(monitor["rosout"])} stack warning(s): {monitor["rosout"][0]}'))
    else:
        checks.append(_check('A5', PASS, 'no interpolator or limiter warnings'))

    entries = (summary or {}).get('arms') or []
    if summary is None or not entries:
        if summary is not None:
            checks.append(_check('A8', FAIL, 'no analysable joint data in the run'))
        return {'level': worst(c['level'] for c in checks), 'checks': checks, 'abort': abort, 'stop_group': True}

    # Per-arm criteria (A6-A9, A11-A13) give one check per arm, so the overview can tell
    # which arm exceeded a limit; the checks above concern the whole case.
    arms = _by_arm(entries)
    # Force of every recorded arm, the idle one too.
    forces = {arm: f for arm, f in (summary.get('max_force') or {}).items() if f is not None}
    force = max(forces.values()) if forces else None

    # A6: force.
    if not forces:
        checks.append(_check('A6', SKIP, 'no wrench recorded'))
    for arm, f in forces.items():
        if f >= t['force_n']:
            checks.append(_arm_check(arm, 'A6', FAIL, f'peak force {f:.1f} N >= {t["force_n"]:g} N; '
                                                      'larger cases of this joint are skipped', f, t['force_n']))
            stop_group = True
        else:
            checks.append(_arm_check(arm, 'A6', PASS, f'peak force {f:.1f} N', f, t['force_n']))

    # A7: commanded acceleration against the controller table.
    for arm, group in arms.items():
        frac = max(e['metrics']['peak_acc_it'] / e['metrics']['acc_table'] for e in group)
        checks.append(_arm_check(arm, 'A7', FAIL if frac >= t['acceleration_fraction'] else PASS,
                                 f'peak commanded acceleration {frac:.0%} of the J519 table',
                                 frac, t['acceleration_fraction']))

    # A8: back at the start.
    for arm, group in arms.items():
        values = _values(group, 'return_err_deg')
        if values:
            v = max(values)
            checks.append(_arm_check(arm, 'A8', FAIL if v > t['return_deg'] else PASS,
                                     f'return to start within {v:.4f} deg', v, t['return_deg']))

    # A9: joints not under test.
    # During motion the limit grows with the amplitude: accelerating J2 drags J3 by about
    # 1.2 % of a step (dynamic coupling, hardware 2026-12-16). At the end they must be back.
    limit = max(float(t['other_joints_deg']), float(t['other_joints_fraction']) * case.amplitude_deg)
    end_limit = float(t['other_joints_final_deg'])
    judged = False
    for arm, group in arms.items():
        others = [max(e['metrics']['other_joints'].values()) for e in group if e['metrics'].get('other_joints')]
        finals = [max(e['metrics']['other_joints_final'].values()) for e in group
                  if e['metrics'].get('other_joints_final')]
        if not others:
            continue
        judged = True
        v = max(others)
        level = FAIL if v > limit else PASS
        message = f'other joints moved at most {v:.4f} deg (limit {limit:.3f} deg)'
        if finals:
            end = max(finals)
            message += f', {end:.4f} deg off at the end (limit {end_limit:g} deg)'
            if end > end_limit:
                level = FAIL
        checks.append(_arm_check(arm, 'A9', level, message, v, limit))
    if not judged:
        checks.append(_check('A9', SKIP, 'every joint is under test'))

    # A10: the idle arm.
    idle = {arm: v for arm, v in (monitor.get('idle_motion_deg') or {}).items() if arm not in case.arms}
    if idle:
        arm, v = max(idle.items(), key=lambda x: x[1])
        checks.append(_check('A10', FAIL if v > t['idle_arm_deg'] else PASS,
                             f'idle {arm} arm moved at most {v:.4f} deg', v, t['idle_arm_deg']))
    else:
        checks.append(_check('A10', SKIP, 'no idle arm'))

    # A11: receive gaps of feedback and the 500 Hz command stream.
    for arm, group in arms.items():
        gaps = _values(group, 'gap_fb_ms') + _values(group, 'gap_it_ms')
        if gaps:
            v = max(gaps)
            level = FAIL if v > t['gap_fail_ms'] else WARN if v > t['gap_warn_ms'] else PASS
            checks.append(_arm_check(arm, 'A11', level, f'longest feedback/command gap {v:.1f} ms',
                                     v, t['gap_warn_ms']))

    # A12, A13: steps.
    if not case.is_sine:
        floor = float(t['overshoot_min_deg'])
        for arm, group in arms.items():
            steps = [s for e in group for s in e.get('steps') or []]
            overshoot = [s['overshoot_pct'] for s in steps if s.get('overshoot_pct') is not None]
            residual = [s['residual_p2p_deg'] for s in steps if s.get('residual_p2p_deg') is not None]
            if overshoot:
                # Both limits: the servo overshoots small steps by a roughly fixed angle
                # (hardware 2026-12-16: up to 0.052 deg on J6), large in percent of a 0.5 deg step.
                v = max(overshoot)
                degrees = [p / 100. * case.amplitude_deg for p in overshoot]
                bad = any(p > t['overshoot_pct'] and d > floor for p, d in zip(overshoot, degrees))
                checks.append(_arm_check(arm, 'A12', FAIL if bad else PASS,
                                         f'step overshoot at most {v:.2f} % ({max(degrees):.3f} deg; fails above '
                                         f'{t["overshoot_pct"]:g} % and {floor:g} deg)', v, t['overshoot_pct']))
            else:
                checks.append(_arm_check(arm, 'A12', FAIL, 'no step response found'))
            if residual:
                v = max(residual)
                checks.append(_arm_check(arm, 'A13', FAIL if v > t['residual_p2p_deg'] else PASS,
                                         f'residual vibration after steps at most {v:.4f} deg p-p',
                                         v, t['residual_p2p_deg']))
            else:
                checks.append(_arm_check(arm, 'A13', SKIP, 'no settled window after the steps'))

    # R1-R6: against the baseline.
    if baseline is None:
        checks.append(_check('R1-R6', SKIP, baseline_note or 'no baseline for this case'))
    else:
        checks.extend(_relative_checks(case, entries, forces, baseline, rel))

    # R7: left vs right in one run.
    if len(case.arms) == 2:
        for joint in case.joints:
            pair = {e['arm']: e for e in entries if e['joint'] == joint}
            if set(pair) != set(SIDES):
                continue
            key = 'delay_tg_fb_ms' if all(pair[s]['metrics'].get('delay_tg_fb_ms') is not None for s in SIDES) \
                else 'lag_ms'
            values = [pair[s]['metrics'].get(key) for s in SIDES]
            if None in values:
                continue
            diff = abs(values[0] - values[1])
            checks.append(_check('R7', FAIL if diff > rel['dual_lag_diff_ms'] else PASS,
                                 f'J{joint} left/right {key} differ by {diff:.1f} ms', diff, rel['dual_lag_diff_ms']))

    # R8: lag with both arms / all joints moving vs the single-arm cases.
    if case.group != 'single':
        for e in entries:
            reference = (single_lags or {}).get((case.pose, e['arm'], e['joint']))
            lag = e['metrics'].get('lag_ms')
            if reference is None or lag is None:
                continue
            diff = lag - reference
            checks.append(_check('R8', FAIL if abs(diff) > rel['lag_vs_single_ms'] else PASS,
                                 f'{entry_key(e)} lag {lag:.0f} ms vs {reference:.0f} ms single-arm',
                                 diff, rel['lag_vs_single_ms'], e['arm']))
    return {'level': worst(c['level'] for c in checks), 'checks': checks, 'abort': abort, 'stop_group': stop_group}


def _relative_checks(case, entries, forces, baseline, rel):
    checks = []
    for e in entries:
        ref = (baseline.get('entries') or {}).get(entry_key(e))
        if not ref:
            checks.append(_check('R1-R5', SKIP, f'{entry_key(e)}: not in the baseline', arm=e['arm']))
            continue
        now = entry_metrics(e)

        def base(key):
            return (ref.get(key) or {}).get('median')

        def compare(code, key, tolerance, label, unit, fraction=False):
            b, v = base(key), now.get(key)
            if b is None or v is None:
                return
            diff = v - b
            bad = abs(diff) > (tolerance * abs(b) if fraction else tolerance)
            checks.append(_check(code, FAIL if bad else PASS,
                                 f'{entry_key(e)} {label} {v:.{3 if unit == "" else 1}f}{unit} vs baseline '
                                 f'{b:.{3 if unit == "" else 1}f}{unit}', diff, tolerance, e['arm']))

        compare('R1', 'lag_ms', rel['lag_ms'], 'command->feedback lag', ' ms')
        if case.is_sine:
            compare('R2', 'delay_tg_fb_ms', rel['delay_ms'], 'target->feedback delay', ' ms')
            freq = now.get('sine_freq_hz') or 0.
            compare('R3', 'gain', rel['gain_low'] if freq <= 1. else rel['gain_high'], 'gain', '')
        for key in ('err_rms', 'err_max'):
            b, v = base(key), now.get(key)
            if b is not None and v is not None:
                limit = max(rel['error_factor'] * b, rel['error_floor_deg'])
                checks.append(_check('R4', FAIL if v > limit else PASS,
                                     f'{entry_key(e)} {key} {v:.4f} deg (limit {limit:.4f})', v, limit,
                                     e['arm']))
        if not case.is_sine:
            compare('R5', 'delay_50_ms', rel['step_timing_fraction'], 'step 50 % delay', ' ms', fraction=True)
            compare('R5', 'rise_10_90_ms', rel['step_timing_fraction'], 'step 10-90 % rise', ' ms', fraction=True)
    # The baseline keeps the peak over the case's arms; each arm is held to it.
    b = (baseline.get('force') or {}).get('median')
    if b is not None:
        for arm, f in forces.items():
            checks.append(_arm_check(arm, 'R6', FAIL if f > b + rel['force_n'] else PASS,
                                     f'peak force {f:.1f} N vs baseline {b:.1f} N', f - b, rel['force_n']))
    return checks


def single_arm_lags(results):
    """Median command->feedback lag per (pose, arm, joint) over the single-arm cases (for R8)."""
    lags = {}
    for r in results:
        if r['group'] != 'single' or not r.get('summary_arms'):
            continue
        for e in r['summary_arms']:
            if e['metrics'].get('lag_ms') is not None:
                lags.setdefault((r['pose'], e['arm'], e['joint']), []).append(e['metrics']['lag_ms'])
    return {k: statistics.median(v) for k, v in lags.items()}


# ---------- suite verdict and overview ----------

def suite_verdict(results, *, aborted=None, baseline_used=False, mock=False, clearance_measured=True):
    run = [r for r in results if r['level'] != SKIP or r.get('executed')]
    fails = [r for r in results if r['level'] == FAIL]
    warns = [r for r in results if r['level'] == WARN]
    if aborted or fails:
        level = FAIL
    elif not run:
        level = SKIP
    else:
        level = WARN if warns else PASS
    notes = []
    if aborted:
        notes.append(f'aborted: {aborted}')
    if not baseline_used:
        notes.append('relative criteria R1-R6 not judged (no matching baseline)')
    if mock:
        notes.append('mock: checks the scripts only, says nothing about the robot')
    if not clearance_measured:
        notes.append('clearance uses assumed hand and table dimensions')
    skipped = [r for r in results if r['level'] == SKIP and not r.get('executed')]
    if skipped:
        notes.append(f'{len(skipped)} case(s) skipped')
    return {'level': level, 'fail': len(fails), 'warn': len(warns), 'run': len(run), 'notes': notes}


def arm_level(result, arm):
    """Level of one arm in a result: its own checks plus those of the whole case."""
    checks = result.get('checks')
    if not checks:
        return result['level']
    return worst(c['level'] for c in checks if c.get('arm') in (None, arm))


def overview(results):
    """{pose: {'arms': {arm: {joint: level}}, 'all': level}}: worst level per arm and joint.

    A dual-arm case counts against an arm only through that arm's checks and the
    checks of the whole case, so a limit exceeded on the left leaves the right cell clean.
    """
    out = {}
    for r in results:
        pose = out.setdefault(r['pose'], {'arms': {}, 'all': None})
        if r['group'] == 'all':
            pose['all'] = worst([pose['all'] or SKIP, r['level']])
            continue
        for arm in r['arms']:
            level = arm_level(r, arm)
            for joint in r['joints']:
                cell = pose['arms'].setdefault(arm, {})
                cell[joint] = worst([cell.get(joint, SKIP), level])
    return out


# ---------- fingerprint and baseline ----------

def fingerprint_match(current, reference):
    """(True, []) if the MATCH_KEYS agree, else (False, [differing keys])."""
    differ = [k for k in MATCH_KEYS if current.get(k) != reference.get(k)]
    return not differ, differ


def baseline_key(case_or_result):
    r = case_or_result
    get = (lambda k: r[k]) if isinstance(r, dict) else (lambda k: getattr(r, k))
    return case_id(get('pose'), get('arms'), get('joints'), get('name'))


def _stats(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return {'median': float(statistics.median(values)), 'min': float(min(values)), 'max': float(max(values)),
            'n': len(values)}


def build_baseline(suites):
    """Baseline from several suite.json dicts with matching fingerprints: median/min/max per case."""
    if not suites:
        raise ValueError('no suites given')
    reference = suites[0]['fingerprint']
    for suite in suites[1:]:
        ok, differ = fingerprint_match(suite['fingerprint'], reference)
        if not ok:
            raise ValueError(f'{suite.get("dir")}: fingerprint differs from {suites[0].get("dir")} in {differ}')
    if any(s.get('mock') for s in suites):
        raise ValueError('a mock run cannot be a baseline')
    collected = {}
    for suite in suites:
        for r in suite['results']:
            if not r.get('executed') or r['level'] == FAIL or not r.get('summary_arms'):
                continue
            case = collected.setdefault(baseline_key(r), {'force': [], 'entries': {}})
            case['force'].append(r.get('max_force'))
            for e in r['summary_arms']:
                metrics = entry_metrics(e)
                bucket = case['entries'].setdefault(entry_key(e), {k: [] for k in BASELINE_ENTRY_METRICS})
                for k in BASELINE_ENTRY_METRICS:
                    bucket[k].append(metrics.get(k))
    cases = {}
    for key, case in collected.items():
        cases[key] = {'force': _stats(case['force']),
                      'entries': {ek: {k: s for k, vs in m.items() if (s := _stats(vs))}
                                  for ek, m in case['entries'].items()}}
    return {'fingerprint': {k: reference.get(k) for k in MATCH_KEYS},
            'recorded': {k: reference.get(k) for k in ('git', 'host')},
            'suites': [s.get('dir') for s in suites], 'cases': cases}


def load_baseline(path=None):
    path = baseline_path() if path is None else Path(path)
    if not path.is_file():
        return None
    return yaml.safe_load(path.read_text())


def baseline_for(baseline, fingerprint):
    """(cases, note): baseline cases when the fingerprint matches, else (None, why not)."""
    if baseline is None:
        return None, 'no baseline file (config/check_motion_baseline.yaml)'
    ok, differ = fingerprint_match(fingerprint, baseline.get('fingerprint') or {})
    if not ok:
        return None, 'baseline recorded with a different configuration: ' + ', '.join(differ)
    return baseline.get('cases') or {}, None
