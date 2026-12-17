"""Run the acceptance check against a running launch (scripts/setup/check_motion.py).

Sender only: it never starts or restarts a launch. Per case it runs the installed
joint_sine.py / joint_step.py as a subprocess, exactly like a manual run, then judges
the run's summary.json together with what its own subscriber saw (gate, limiter,
the idle arm, interpolator and limiter warnings on /rosout). Between poses it runs
move_to_default_pose.py --pose <name>. The rules are in analysis/motion_check.py.

Exit codes: 0 pass (also with warnings or without a baseline), 1 a case failed or the
run was aborted, 2 preflight failed and nothing moved.
"""

import argparse
from collections import deque
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import platform
import re
import signal
import socket
import subprocess
import sys
import time

import numpy as np
import yaml

from dual_crx_control.analysis import motion_check as mc

EXIT_PASS, EXIT_FAIL, EXIT_PREFLIGHT = 0, 1, 2
STILL_WINDOW_S, STILL_DEG = .3, .01
READY_TIMEOUT_S = 15.
REST_CHECK_S = 3.
CASE_TIMEOUT_MARGIN_S = 30.
LEVEL_MARK = {mc.PASS: 'PASS', mc.WARN: 'WARN', mc.FAIL: 'FAIL', mc.SKIP: 'skip'}


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='Acceptance check of both arms on the running launch: every joint, sines and steps, '
                    'one or two poses. See docs/hardware/real_robot_checklist.md step 4.')
    parser.add_argument('--tier', default='quick', help='quick (about 2.5 min) or standard (about 47 min)')
    parser.add_argument('--poses', nargs='+', help='Only these poses of the tier (default, l_shape)')
    parser.add_argument('--arms', nargs='+', choices=mc.SIDES, default=list(mc.SIDES))
    parser.add_argument('--joints', nargs='+', type=int, choices=range(1, 7), default=list(range(1, 7)))
    parser.add_argument('--skip', nargs='+', default=[], metavar='CASE', help='Leave out these case names')
    parser.add_argument('--dry-run', action='store_true', help='Print the plan and clearance, move nothing')
    parser.add_argument('--yes', action='store_true', help='Do not ask before starting and before pose moves')
    parser.add_argument('--mock', action='store_true',
                        help='Software mock: no controller status or limiter required, no baseline')
    parser.add_argument('--config', help='Configuration file (default: config/check_motion.yaml)')
    parser.add_argument('--baseline', help='Baseline file (default: config/check_motion_baseline.yaml)')
    parser.add_argument('--output-dir', help='Parent of the run folder (default: runs/)')
    parser.add_argument('--save-baseline', nargs='+', metavar='SUITE_DIR',
                        help='Write the baseline from these check_motion run folders and exit (no ROS)')
    args = parser.parse_args(argv)
    if len(set(args.arms)) != len(args.arms) or len(set(args.joints)) != len(args.joints):
        parser.error('--arms and --joints must be distinct')
    return args


# ---------- ROS monitor ----------

class Monitor:
    """Subscriber only: states, feedback, wrench, descriptions, controller status, /rosout."""

    def __init__(self, node, t0, events_path):
        from functools import partial
        from geometry_msgs.msg import WrenchStamped
        from rcl_interfaces.msg import Log
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from dual_crx_control.robot.joint_config import (
            INTERPOLATION_STATE_TOPIC, LIMITER_STATE_TOPIC, ROBOT_DESCRIPTION_TOPIC, arm_topic)

        self.node, self.t0 = node, t0
        self.gate = self.limiter = None
        self.description = None
        self.arm_descriptions = {}
        self.history = {side: deque() for side in mc.SIDES}
        self.wrench = {side: deque() for side in mc.SIDES}
        self.speed_clamp = {}
        self.window = None
        self.events_stream = events_path.open('w', newline='')
        self.events = csv.writer(self.events_stream)
        self.events.writerow(['time_s', 'source', 'value'])
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, INTERPOLATION_STATE_TOPIC, partial(self.on_state, 'gate'), latched)
        node.create_subscription(String, LIMITER_STATE_TOPIC, partial(self.on_state, 'limiter'), latched)
        node.create_subscription(String, ROBOT_DESCRIPTION_TOPIC, self.on_description, latched)
        node.create_subscription(Log, '/rosout', self.on_log,
                                 QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        for side in mc.SIDES:
            node.create_subscription(JointState, arm_topic(side, 'joint_states'), partial(self.on_joints, side),
                                     qos_profile_sensor_data)
            node.create_subscription(WrenchStamped, arm_topic(side, 'force_torque_sensor_broadcaster/wrench'),
                                     partial(self.on_wrench, side), qos_profile_sensor_data)
            node.create_subscription(String, arm_topic(side, 'robot_description'),
                                     partial(self.on_arm_description, side), latched)
        try:
            from fanuc_msgs.msg import RobotStatusExt
        except ImportError:
            RobotStatusExt = None
        if RobotStatusExt is not None:
            for side in mc.SIDES:
                node.create_subscription(RobotStatusExt, arm_topic(side, 'fanuc_gpio_controller/robot_status_ext'),
                                         partial(self.on_status_ext, side), qos_profile_sensor_data)

    def now(self):
        return time.monotonic() - self.t0

    def event(self, source, value):
        if not self.events_stream.closed:
            self.events.writerow([f'{self.now():.3f}', source, value])

    def on_state(self, key, message):
        previous = getattr(self, key)
        setattr(self, key, message.data)
        if previous != message.data:
            self.event(key, message.data)
        good = 'ACTIVE' if key == 'gate' else 'ARMED'
        if self.window is not None and message.data.split(':', 1)[0].strip() != good:
            self.window[key].append(message.data)

    def on_description(self, message):
        self.description = message.data

    def on_arm_description(self, side, message):
        self.arm_descriptions[side] = message.data

    def on_log(self, message):
        level = message.level if isinstance(message.level, int) else ord(message.level)
        if level < 30:
            return
        text = f'{message.name}: {message.msg}'
        self.event('rosout', text[:300])
        if self.window is not None and any(name in message.name for name in mc.STACK_LOGGERS):
            self.window['rosout'].append(text[:300])

    def on_joints(self, side, message):
        try:
            values = dict(zip(message.name, message.position))
            q = np.array([values[f'{side}_J{i}'] for i in range(1, 7)], dtype=float)
        except KeyError:
            return
        if not np.isfinite(q).all():
            return
        now = time.monotonic()
        history = self.history[side]
        history.append((now, q))
        while history and now - history[0][0] > 1.:
            history.popleft()
        if self.window is not None and side in self.window['start_q']:
            moved = float(np.degrees(np.abs(q - self.window['start_q'][side]).max()))
            self.window['idle'][side] = max(self.window['idle'].get(side, 0.), moved)

    def on_wrench(self, side, message):
        f = message.wrench.force
        now = time.monotonic()
        self.wrench[side].append((now, max(abs(f.x), abs(f.y), abs(f.z))))
        while self.wrench[side] and now - self.wrench[side][0][0] > REST_CHECK_S + 1.:
            self.wrench[side].popleft()

    def on_status_ext(self, side, message):
        self.speed_clamp[side] = int(message.speed_clamp_limit)

    # --- queries ---
    def positions(self, side, max_age=.5):
        history = self.history[side]
        if not history or time.monotonic() - history[-1][0] > max_age:
            return None
        return history[-1][1]

    def still(self, side):
        history = self.history[side]
        now = time.monotonic()
        recent = [q for t, q in history if now - t <= STILL_WINDOW_S]
        if len(recent) < 5 or now - history[-1][0] > .2:
            return False
        recent = np.array(recent)
        return float(np.degrees(np.ptp(recent, axis=0).max())) < STILL_DEG

    def max_rest_force(self, side, seconds):
        now = time.monotonic()
        values = [v for t, v in self.wrench[side] if now - t <= seconds and math.isfinite(v)]
        return max(values) if values else None       # None: no finite sample (the mock wrench is NaN)

    def start_window(self, idle_arms):
        start_q = {side: self.positions(side) for side in idle_arms}
        self.window = {'gate': [], 'limiter': [], 'rosout': [], 'idle': {},
                       'start_q': {s: q.copy() for s, q in start_q.items() if q is not None}}

    def end_window(self):
        window, self.window = self.window, None
        return {'gate': window['gate'], 'limiter': window['limiter'], 'rosout': window['rosout'],
                'idle_motion_deg': window['idle']}

    def close(self):
        self.events_stream.close()


def spin_for(node, seconds):
    import rclpy
    end = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.02)


# ---------- helpers ----------

def executable(name):
    from ament_index_python.packages import get_package_prefix
    return str(Path(get_package_prefix('dual_crx_control')) / 'lib' / 'dual_crx_control' / name)


def package_dir():
    return Path(__file__).resolve().parents[3]


def git_state():
    try:
        commit = subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], cwd=package_dir(), capture_output=True,
                                text=True, timeout=5).stdout.strip() or None
        dirty = bool(subprocess.run(['git', 'status', '--porcelain', '--untracked-files=no'], cwd=package_dir(),
                                    capture_output=True, text=True, timeout=5).stdout.strip())
    except (OSError, subprocess.SubprocessError):
        return {'commit': None, 'dirty': None}
    return {'commit': commit, 'dirty': dirty}


def payload_config():
    path = mc._config_file('payload.yaml')
    try:
        return yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError):
        return None


def buffer_target(descriptions):
    values = set()
    for text in descriptions.values():
        m = re.search(r'name="out_cmd_interp_buff_target"\s*>\s*(\d+)\s*<', text or '')
        if m:
            values.add(int(m.group(1)))
    return values.pop() if len(values) == 1 else None


def fingerprint(interpolation, limiter_threshold, monitor):
    from dual_crx_control.robot.hardware_check import fastdds_info
    return {
        **{k: interpolation.get(k) for k in ('method', 'input_rate_hz', 'acceleration_limit_fraction',
                                              'jerk_limit_fraction', 'ruckig_target_timeout')},
        'collision_force_threshold_n': limiter_threshold,
        'out_cmd_interp_buff_target': buffer_target(monitor.arm_descriptions),
        'payload': payload_config(),
        'speed_clamp_limit': dict(sorted(monitor.speed_clamp.items())) or None,
        'git': git_state(), 'host': socket.gethostname(), 'kernel': platform.release(),
        'fastdds': fastdds_info().get('version'),
    }


def pose_error_deg(monitor, config, pose, arms):
    """Largest joint distance [deg] of the arms from a pose; None without fresh feedback."""
    target = mc.pose_degrees(config, pose)
    errors = []
    for side in arms:
        q = monitor.positions(side)
        if q is None:
            return None
        errors.append(float(np.abs(np.degrees(q) - np.array(target[side])).max()))
    return max(errors)


def current_pose(monitor, config, arms, poses):
    tolerance = float(config['pose_tolerance_deg'])
    for pose in poses:
        error = pose_error_deg(monitor, config, pose, arms)
        if error is not None and error <= tolerance:
            return pose
    return None


def confirm(args, prompt):
    if args.yes:
        return True
    try:
        return input(f'{prompt} [Enter = yes, n = no] ').strip().lower() not in ('n', 'no')
    except EOFError:
        return False


def run_process(node, command, log_path, timeout, on_tick=None):
    """Run a child in its own session while spinning `node`; Ctrl+C is forwarded once per press.

    Returns (returncode, timed_out, interrupted).
    """
    import rclpy
    with log_path.open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                   start_new_session=True)
    deadline = time.monotonic() + timeout
    timed_out = interrupted = False
    # SIGINT only records the press: a KeyboardInterrupt raised inside rclpy's C++ code
    # comes out as a RuntimeError and would end this process without telling the child.
    presses = []
    previous_handler = signal.signal(signal.SIGINT, lambda *_: presses.append(time.monotonic()))
    forwarded = 0
    try:
        while process.poll() is None:
            rclpy.spin_once(node, timeout_sec=.02)
            if on_tick:
                on_tick()
            if time.monotonic() > deadline and not timed_out:
                timed_out = True
                os.killpg(process.pid, signal.SIGINT)
                deadline = time.monotonic() + 10.
            elif timed_out and time.monotonic() > deadline:
                os.killpg(process.pid, signal.SIGKILL)
            while forwarded < len(presses):
                forwarded += 1
                interrupted = True
                print('\nCtrl+C: passed on to the running script (a sine ramps back to its start, a step stops '
                      'sending); Ctrl+C again stops it at once.', flush=True)
                try:
                    os.killpg(process.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
    finally:
        signal.signal(signal.SIGINT, previous_handler)
    return process.returncode, timed_out, interrupted


def read_json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def key_metrics(summary_arms):
    def values(key):
        return [e['metrics'][key] for e in summary_arms if e['metrics'].get(key) is not None]

    steps = [s for e in summary_arms for s in e.get('steps') or []]
    out = {
        'lag_ms': max(values('lag_ms'), default=None),
        'delay_tg_fb_ms': max(values('delay_tg_fb_ms'), default=None),
        'gain': min(values('gain'), default=None),
        'err_rms': max(values('err_rms'), default=None),
        'return_err_deg': max(values('return_err_deg'), default=None),
        'gap_ms': max(values('gap_fb_ms') + values('gap_it_ms'), default=None),
        'acc_fraction': max((e['metrics']['peak_acc_it'] / e['metrics']['acc_table'] for e in summary_arms),
                            default=None),
        'overshoot_pct': max((s['overshoot_pct'] for s in steps if s.get('overshoot_pct') is not None), default=None),
        'residual_p2p_deg': max((s['residual_p2p_deg'] for s in steps if s.get('residual_p2p_deg') is not None),
                                default=None),
    }
    return out


def case_line(index, total, result):
    m = result.get('metrics') or {}
    parts = []
    for key, label, fmt in (('lag_ms', 'lag', '{:.0f} ms'), ('delay_tg_fb_ms', 'delay', '{:.0f} ms'),
                            ('gain', 'gain', '{:.3f}'), ('overshoot_pct', 'overshoot', '{:.2f} %'),
                            ('residual_p2p_deg', 'residual', '{:.4f} deg')):
        if m.get(key) is not None:
            parts.append(f'{label} {fmt.format(m[key])}')
    if result.get('max_force') is not None:
        parts.append(f'F {result["max_force"]:.1f} N')
    text = f'[{index:>3}/{total}] {LEVEL_MARK[result["level"]]:<4} {result["id"]:<42} ' + ', '.join(parts)
    if result.get('skip'):
        text += f'skipped: {result["skip"]}'
    bad = [c for c in result.get('checks') or [] if c['level'] in (mc.FAIL, mc.WARN)]
    return text + ''.join(f'\n           {c["level"]} {c["code"]}: {c["message"]}' for c in bad)


def print_overview(results):
    grid = mc.overview(results)
    for pose, data in grid.items():
        print(f'  {pose:<8}  ' + '  '.join(f'J{j}  ' for j in range(1, 7)))
        for arm, cells in data['arms'].items():
            print(f'    {arm:<6}  ' + '  '.join(f'{LEVEL_MARK.get(cells.get(j), " -- "):<4}' for j in range(1, 7)))
        if data['all']:
            print(f'    all 12 joints: {LEVEL_MARK[data["all"]]}')


def describe_plan(plan, config, rate):
    run = [c for c in plan if not c.skip]
    print(f'{len(run)} case(s) to run, {len(plan) - len(run)} skipped; about '
          f'{mc.plan_seconds(plan) / 60:.0f} min at {rate:g} Hz targets.')
    s = mc.scope(plan)
    print(f'Scope: poses {", ".join(s["poses"])}; |dq| <= {s["max_amplitude_deg"]:g} deg; sine <= '
          f'{s["max_sine_speed_deg_s"]:.0f} deg/s, <= {s["max_sine_freq_hz"]:g} Hz.')
    c = config['clearance']
    print(f'Clearance ({"measured" if c.get("measured") else "ASSUMED"} hand {c["hand_length_m"]:g} m long, '
          f'radius {c["hand_radius_m"]:g} m; table z = {c["table_z_m"]:g} m; need >= '
          f'{c["min_table_clearance_m"]:g} m to the table, >= {c["min_arm_gap_m"]:g} m between the arms):')
    rows = {}
    for case in plan:
        if not case.clearance:
            continue
        key = (case.pose, '+'.join(case.arms), mc.joints_text(case.joints))
        row = rows.setdefault(key, {'table': math.inf, 'gap': math.inf, 'amp': 0., 'dir': None})
        row['table'] = min(row['table'], case.clearance['table_clearance_m'])
        if case.clearance.get('arm_gap_m') is not None:
            row['gap'] = min(row['gap'], case.clearance['arm_gap_m'])
        row['amp'] = max(row['amp'], case.amplitude_deg)
        if not case.is_sine:
            row['dir'] = '+' if case.direction > 0 else '-'
    for (pose, arms, joints), row in rows.items():
        gap = '' if math.isinf(row['gap']) else f', arm gap {row["gap"]:.2f} m'
        step = f', steps {row["dir"]}' if row['dir'] else ''
        print(f'  {pose:<8} {arms:<10} {joints:<6} up to {row["amp"]:g} deg: table clearance '
              f'{row["table"]:.3f} m{gap}{step}')
    for case in plan:
        if case.skip:
            print(f'  SKIP {case.id}: {case.skip}')


def write_suite(folder, suite):
    (folder / 'suite.json').write_text(json.dumps(suite, ensure_ascii=False, indent=1, default=str) + '\n')


def template_path():
    source = package_dir() / 'templates' / 'check_motion.html'
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('dual_crx_control')) / 'templates' / 'check_motion.html'


def write_report(folder, suite):
    data = {k: v for k, v in suite.items() if k != 'plan'}
    data['results'] = [{k: v for k, v in r.items() if k != 'summary_arms'} for r in suite['results']]
    data['overview'] = mc.overview(suite['results'])
    payload = json.dumps(data, ensure_ascii=False, separators=(',', ':'), default=str).replace('</', '<\\/')
    path = folder / 'report.html'
    path.write_text(template_path().read_text().replace('/*__DATA__*/null', payload))
    return path


def save_baseline(args):
    suites = []
    for folder in args.save_baseline:
        suite = read_json(Path(folder) / 'suite.json')
        if suite is None:
            print(f'{folder}: no suite.json', file=sys.stderr)
            return EXIT_FAIL
        suite['dir'] = str(Path(folder).resolve())
        suites.append(suite)
    try:
        baseline = mc.build_baseline(suites)
    except ValueError as error:
        print(f'Baseline not written: {error}', file=sys.stderr)
        return EXIT_FAIL
    baseline['created'] = datetime.now().isoformat(timespec='seconds')
    path = Path(args.baseline) if args.baseline else mc.baseline_path()
    header = ('# Baseline for check_motion.py (relative criteria R1-R6), written by --save-baseline.\n'
              '# Median, min and max per case and per arm/joint over the listed runs. Used only while the\n'
              '# configuration fingerprint below matches the running stack.\n')
    path.write_text(header + yaml.safe_dump(baseline, sort_keys=False, allow_unicode=True))
    print(f'Saved {path} ({len(baseline["cases"])} cases from {len(suites)} runs)')
    return EXIT_PASS


# ---------- main ----------

def main(argv=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.utilities import remove_ros_args
    from dual_crx_control.motion.joint_test import INTERPOLATION_NODE, LIMITER_NODE, query_parameters
    from dual_crx_control.robot.joint_config import JOINT_TARGETS_TOPIC
    from dual_crx_control.runs import new_run_dir

    args = parse_args(remove_ros_args(sys.argv if argv is None else ['check_motion.py', *argv])[1:])
    if args.save_baseline:
        return save_baseline(args)
    config = mc.load_config(args.config)
    arms = tuple(s for s in mc.SIDES if s in args.arms)

    folder = None if args.dry_run else new_run_dir('check_motion', args.output_dir)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('check_motion')
    t0 = time.monotonic()
    events_path = (folder / 'suite_events.csv') if folder else Path(os.devnull)
    monitor = Monitor(node, t0, events_path)
    suite = None
    try:
        # Discovery: description, states, feedback.
        deadline = time.monotonic() + (3. if args.dry_run else READY_TIMEOUT_S)
        while time.monotonic() < deadline:
            spin_for(node, .1)
            have = (monitor.description and monitor.gate and all(monitor.positions(s) is not None for s in arms))
            if have and (args.mock or monitor.limiter) and time.monotonic() - t0 > 1.:
                break
        interpolation = query_parameters(node, INTERPOLATION_NODE, mc.MATCH_KEYS[:5])
        limiter_threshold = query_parameters(node, LIMITER_NODE, ('collision_force_threshold_n',))[
            'collision_force_threshold_n']
        rate = interpolation.get('input_rate_hz')
        method = interpolation.get('method') or 'ruckig'
        description = monitor.description
        if description is None and args.dry_run:
            import xacro
            description = xacro.process_file(str(package_dir() / 'urdf' / 'dual_crx.urdf.xacro')).toxml()
            print('No running launch: plan from the package URDF.')
        if rate is None:
            if not args.dry_run:
                print('Preflight: interpolation node not found (is the motion launch running?)', file=sys.stderr)
                return EXIT_PREFLIGHT
            rate = 100.

        plan = mc.build_plan(config, args.tier, poses=args.poses, arms=arms, joints=args.joints,
                             skip=set(args.skip), method=method)
        geometry = {}
        for side in mc.SIDES:
            try:
                geometry[side] = mc.ArmGeometry(description, side, config['clearance']['hand_length_m'])
            except (ValueError, KeyError):
                pass
        mc.apply_clearance(plan, config, geometry)
        describe_plan(plan, config, rate)
        if args.dry_run:
            return EXIT_PASS

        # Preflight (nothing moves). Planning did not spin: refresh feedback and states first.
        spin_for(node, .5)
        problems = []
        if not monitor.gate or monitor.gate.split(':', 1)[0] != 'ACTIVE':
            problems.append(f'interpolation state is {monitor.gate!r}, not ACTIVE')
        if not args.mock and (monitor.limiter or '').split(':', 1)[0] != 'ARMED':
            problems.append(f'collision limiter state is {monitor.limiter!r}, not ARMED')
        missing = [s for s in arms if monitor.positions(s) is None]
        if missing:
            problems.append(f'no fresh joint_states from {", ".join(missing)}')
        if node.count_publishers(JOINT_TARGETS_TOPIC) > 0:
            problems.append('another node publishes /crx5ia/joint_targets; stop it first')
        poses_needed = list(dict.fromkeys(['default', *(c.pose for c in plan)]))
        here = None if missing else current_pose(monitor, config, mc.SIDES if len(arms) == 2 else arms,
                                                  poses_needed)
        if not missing and here is None:
            problems.append(f'the arms are not at a test pose (within {config["pose_tolerance_deg"]:g} deg); '
                            'run move_to_default_pose.py --execute first')
        if not args.mock and not problems:
            log = folder / 'preflight_check_hardware.txt'
            code, _, _ = run_process(node, [executable('check_hardware.py'), '--expect-motion', '--no-save',
                                            '--arms', *arms], log, 60.)
            print(log.read_text().rstrip())
            if code != 0:
                problems.append(f'check_hardware.py --expect-motion failed (see {log})')
        stack = fingerprint(interpolation, limiter_threshold, monitor)
        baseline_cases, baseline_note = (None, 'mock run: no baseline') if args.mock else \
            mc.baseline_for(mc.load_baseline(args.baseline), stack)
        suite = {
            'started': datetime.now().isoformat(timespec='seconds'), 'dir': str(folder), 'tier': args.tier,
            'mock': args.mock, 'args': vars(args), 'rate_hz': rate, 'fingerprint': stack,
            'baseline_used': baseline_cases is not None, 'baseline_note': baseline_note,
            'clearance': config['clearance'], 'thresholds': config['thresholds'], 'scope': mc.scope(plan),
            'plan': [c.to_dict() for c in plan], 'results': [], 'aborted': None, 'preflight': problems,
        }
        if problems:
            for problem in problems:
                print(f'Preflight: {problem}', file=sys.stderr)
            suite['verdict'] = {'level': mc.FAIL, 'notes': ['preflight failed; nothing moved'] + problems}
            return EXIT_PREFLIGHT
        print(f'Baseline: {"used" if baseline_cases is not None else baseline_note}.')
        if not confirm(args, f'Run {sum(not c.skip for c in plan)} case(s) now? The E-stop must be at hand.'):
            suite['aborted'] = 'not confirmed'
            return EXIT_FAIL

        results = suite['results']
        stopped_groups = set()
        total = len(plan)
        pose_order = list(dict.fromkeys(c.pose for c in plan))
        cases_dir = folder / 'cases'
        cases_dir.mkdir()
        index = 0
        for pose in pose_order:
            if suite['aborted']:
                break
            if here != pose:
                if not move_to_pose(node, monitor, config, args, rate, here, pose, folder, suite):
                    break
                here = pose
            for case in (c for c in plan if c.pose == pose):
                index += 1
                result = {**case.to_dict(), 'executed': False, 'level': mc.SKIP, 'checks': []}
                if case.skip or case.group_key in stopped_groups:
                    result['skip'] = case.skip or f'force reached {config["thresholds"]["force_n"]:g} N in an ' \
                                                  'earlier case of this joint'
                    results.append(result)
                    print(case_line(index, total, result), flush=True)
                    continue
                problem = wait_ready(node, monitor, config, args, pose)
                if problem:
                    suite['aborted'] = f'before {case.id}: {problem}'
                    break
                result.update(run_case(node, monitor, case, index, args, rate, cases_dir, folder, config,
                                       baseline_cases, baseline_note, results))
                results.append(result)
                print(case_line(index, total, result), flush=True)
                write_suite(folder, suite)
                if result.get('interrupted'):
                    suite['aborted'] = 'interrupted (Ctrl+C)'
                elif result['abort']:
                    failed = [c['code'] for c in result['checks'] if c['level'] == mc.FAIL]
                    suite['aborted'] = f'{case.id}: {", ".join(failed)}'
                if suite['aborted']:
                    break
                if result['stop_group']:
                    stopped_groups.add(case.group_key)
        if not suite['aborted'] and here not in (None, 'default'):
            if move_to_pose(node, monitor, config, args, rate, here, 'default', folder, suite):
                here = 'default'
        if suite['aborted']:
            print(f'\nAborted: {suite["aborted"]}. The arms stay where they are; check the robot, then run '
                  'move_to_default_pose.py --execute.', flush=True)
        return EXIT_FAIL if suite['aborted'] or any(r['level'] == mc.FAIL for r in results) else EXIT_PASS
    except KeyboardInterrupt:
        if suite is not None:
            suite['aborted'] = suite.get('aborted') or 'interrupted (Ctrl+C)'
        print('\nInterrupted.', flush=True)
        return EXIT_FAIL
    finally:
        if suite is not None and folder is not None:
            suite['finished'] = datetime.now().isoformat(timespec='seconds')
            suite['verdict'] = suite.get('verdict') if suite.get('preflight') else mc.suite_verdict(
                suite['results'], aborted=suite['aborted'], baseline_used=suite['baseline_used'], mock=args.mock,
                clearance_measured=bool(config['clearance'].get('measured')))
            write_suite(folder, suite)
            report = write_report(folder, suite)
            v = suite['verdict']
            print(f'\nResult: {v["level"]}' + (f' ({v.get("fail", 0)} FAIL, {v.get("warn", 0)} WARN, '
                                               f'{v.get("run", 0)} run)' if 'run' in v else ''))
            for note in v.get('notes', []):
                print(f'  - {note}')
            if suite['results']:
                print_overview(suite['results'])
            print(f'Saved {folder / "suite.json"}\nSaved {report}', flush=True)
        monitor.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def wait_ready(node, monitor, config, args, pose):
    """None when gate ACTIVE, limiter ARMED, arms at the pose and still; else the reason after a timeout."""
    tolerance = float(config['pose_tolerance_deg'])
    deadline = time.monotonic() + READY_TIMEOUT_S
    reason = None
    while time.monotonic() < deadline:
        spin_for(node, .05)
        error = pose_error_deg(monitor, config, pose, [s for s in mc.SIDES if monitor.positions(s) is not None])
        if (monitor.gate or '').split(':', 1)[0] != 'ACTIVE':
            reason = f'interpolation state {monitor.gate!r}'
        elif not args.mock and (monitor.limiter or '').split(':', 1)[0] != 'ARMED':
            reason = f'limiter state {monitor.limiter!r}'
        elif error is None or error > tolerance:
            reason = f'arms not at pose {pose} (error {error} deg)'
        elif not all(monitor.still(s) for s in mc.SIDES if monitor.positions(s) is not None):
            reason = 'arms not still'
        else:
            return None
    return reason


def run_case(node, monitor, case, index, args, rate, cases_dir, folder, config, baseline_cases, baseline_note,
             results):
    before = set(cases_dir.iterdir())
    command = [executable(case.script), *mc.case_argv(case, rate, cases_dir)]
    idle = [s for s in mc.SIDES if s not in case.arms]
    monitor.event('case', f'start {case.id}')
    monitor.start_window(idle)
    started = time.monotonic()
    log = cases_dir / f'{index:03d}_{case.id.replace("/", "_")}.log'      # index as printed: [  7/268]
    code, timed_out, interrupted = run_process(node, command, log, case.run_seconds + CASE_TIMEOUT_MARGIN_S)
    spin_for(node, .2)
    window = monitor.end_window()
    monitor.event('case', f'end {case.id} (exit {code})')
    window['limiter_seen'] = monitor.limiter is not None
    new = sorted(p for p in set(cases_dir.iterdir()) - before if p.is_dir())
    run_dir = new[-1] if new else None
    summary = read_json(run_dir / 'summary.json') if run_dir else None
    info = read_json(run_dir / 'run.json') if run_dir else None
    run = {'returncode': code, 'timed_out': timed_out, 'summary': summary,
           'outcome': (info or {}).get('outcome')}
    baseline = None if baseline_cases is None else baseline_cases.get(mc.baseline_key(case))
    note = baseline_note if baseline_cases is None else (None if baseline else 'case not in the baseline')
    verdict = mc.judge(case, run, window, config, baseline=baseline, baseline_note=note,
                       single_lags=mc.single_arm_lags(results), mock=args.mock)
    summary_arms = (summary or {}).get('arms') or []
    report = (run_dir / 'report.html') if run_dir else None
    return {
        'executed': True, 'level': verdict['level'], 'checks': verdict['checks'], 'abort': verdict['abort'],
        'stop_group': verdict['stop_group'], 'interrupted': interrupted, 'returncode': code,
        'timed_out': timed_out, 'outcome': run['outcome'], 'seconds': round(time.monotonic() - started, 1),
        'run_dir': str(run_dir.relative_to(folder)) if run_dir else None,
        'report': str(report.relative_to(folder)) if report and report.is_file() else None,
        'log': str(log.relative_to(folder)), 'max_force': mc.max_force(summary) if summary else None,
        'metrics': key_metrics(summary_arms), 'summary_arms': summary_arms, 'monitor': window,
    }


def move_to_pose(node, monitor, config, args, rate, here, pose, folder, suite):
    """Move both arms from a known pose to `pose`; False (and suite['aborted']) on failure."""
    target = mc.pose_degrees(config, pose)
    print(f'\nPose move {here} -> {pose}: left {target["left"]}, right {target["right"]} (ROS deg). '
          'Joint-space line, no collision planning: check the path, hands and cables.', flush=True)
    if not confirm(args, f'Move both arms to {pose}?'):
        suite['aborted'] = f'pose move to {pose} not confirmed'
        return False
    command = [executable('move_to_default_pose.py'), '--execute', '--rate', f'{rate:g}']
    if pose != 'default':
        command += ['--pose', pose]
    log = folder / f'move_to_{pose}.log'
    monitor.event('pose', f'move {here} -> {pose}')
    code, timed_out, interrupted = run_process(node, command, log, 120.)
    if code != 0 or timed_out or interrupted:
        suite['aborted'] = f'pose move to {pose} failed (exit {code}; see {log.name})'
        return False
    # Rest check: still at the pose; force estimate at rest below the threshold.
    spin_for(node, REST_CHECK_S)
    error = pose_error_deg(monitor, config, pose, mc.SIDES)
    still = all(monitor.still(s) for s in mc.SIDES)
    forces = {s: monitor.max_rest_force(s, REST_CHECK_S) for s in mc.SIDES}
    limit = float(config['thresholds']['rest_force_n'])
    high = {s: f for s, f in forces.items() if f is not None and f >= limit}
    monitor.event('pose', f'at {pose}: error {error} deg, still {still}, rest force {forces}')
    print(f'At {pose}: joint error {error if error is None else round(error, 3)} deg; still {still}; '
          f'rest force {", ".join(f"{s} {f:.1f} N" for s, f in forces.items() if f is not None) or "n/a"}.',
          flush=True)
    if error is None or error > float(config['pose_tolerance_deg']) or not still or high:
        suite['aborted'] = f'rest check at {pose} failed' + (f' (force {high})' if high else '')
        return False
    suite.setdefault('pose_moves', []).append({'from': here, 'to': pose, 'rest_force_n': forces})
    return True
