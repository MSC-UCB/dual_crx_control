"""check_motion.py rules: configuration, plan, clearance, judging, baseline (no ROS graph, no robot)."""
import copy
import math

import numpy as np
import pytest

from dual_crx_control.analysis import motion_check as mc


@pytest.fixture(scope='module')
def config():
    """The shipped configuration, with the clearance values of the plan's offline analysis
    (hand 0.20 m x 0.04 m, table at the base plane) so the tests do not follow the site's hand."""
    config = mc.load_config()
    config['clearance'].update(hand_length_m=.20, hand_radius_m=.04, table_z_m=0., measured=False,
                               min_table_clearance_m=.05, min_arm_gap_m=.30)
    return config


@pytest.fixture(scope='module')
def description():
    xacro = pytest.importorskip('xacro')
    from ament_index_python.packages import get_package_share_directory
    from pathlib import Path
    path = Path(__file__).resolve().parents[1] / 'urdf' / 'dual_crx.urdf.xacro'
    if not path.is_file():
        path = Path(get_package_share_directory('dual_crx_control')) / 'urdf' / 'dual_crx.urdf.xacro'
    return xacro.process_file(str(path)).toxml()


@pytest.fixture(scope='module')
def geometry(config, description):
    return {s: mc.ArmGeometry(description, s, config['clearance']['hand_length_m']) for s in mc.SIDES}


# ---------- configuration and plan ----------

def test_config_tiers_match_the_plan(config):
    quick = mc.build_plan(config, 'quick')
    standard = mc.build_plan(config, 'standard')
    assert len(quick) == 13 and len(standard) == 268
    assert {c.pose for c in quick} == {'default'} and {c.pose for c in standard} == {'default', 'bent'}
    # Order: single-arm (arm, joint, small to large), then dual-arm, then all joints; per pose.
    first = [c.id for c in standard[:10]]
    assert first[0] == 'default/left/J1/sine_1deg_4s' and first[8] == 'default/left/J1/step_5'
    assert first[9] == 'default/left/J2/sine_1deg_4s'
    groups = [c.group for c in standard if c.pose == 'default']
    assert groups == sorted(groups, key=mc.GROUPS.index)
    assert [c.name for c in quick if c.group == 'all'] == ['all_sine_1deg_4s']
    assert all(c.joints == tuple(range(1, 7)) and c.arms == mc.SIDES for c in quick if c.group == 'all')
    scope = mc.scope(standard)
    assert scope['max_amplitude_deg'] == 5. and scope['max_sine_freq_hz'] == 4.
    assert scope['max_sine_speed_deg_s'] <= mc.MAX_SINE_SPEED_DEG_S
    assert mc.plan_seconds(quick) / 60 == pytest.approx(2.3, abs=.3)


def test_selections_only_remove_cases(config):
    plan = mc.build_plan(config, 'standard', poses=['bent'], arms=['left'], joints=[2], skip={'step_5'})
    assert [c.id for c in plan] == [f'bent/left/J2/{n}' for n in
                                    ('sine_1deg_4s', 'sine_5deg_4s', 'sine_5deg_1.2s', 'sine_2hz', 'sine_4hz',
                                     'step_0.5', 'step_1', 'step_2')]
    # Dual-arm cases need both arms, all-joint cases all six joints.
    partial = mc.build_plan(config, 'quick', joints=[1, 2])
    assert {c.group for c in partial} == {'dual'} and len(partial) == 4
    with pytest.raises(ValueError):
        mc.build_plan(config, 'nope')
    with pytest.raises(ValueError):
        mc.build_plan(config, 'quick', poses=['nowhere'])


def test_excluded_cases_stay_in_the_plan_as_skip(config):
    plan = mc.build_plan(config, 'standard')
    skipped = [c.id for c in plan if c.skip]
    assert sorted(skipped) == sorted(f'{pose}/{arm}/J6/step_5' for pose in ('default', 'bent')
                                     for arm in ('left', 'right'))
    assert all('J6' in c.skip and 'settles slowly' in c.skip for c in plan if c.skip)
    # Still 268 cases; the J6 cell of the overview is not made worse by the skip.
    assert len(plan) == 268
    results = [{'pose': 'default', 'group': 'single', 'arms': ['left'], 'joints': [6], 'level': lv}
               for lv in (mc.PASS, mc.SKIP)]
    assert mc.overview(results)['default']['arms']['left'][6] == mc.PASS
    bad = copy.deepcopy(config)
    bad['exclude'] = [{'joints': [6], 'cases': ['step_9'], 'reason': 'x'}]
    with pytest.raises(ValueError):
        mc.build_plan(bad, 'standard')


def test_non_ruckig_skips_cases_with_derivatives(config):
    plan = mc.build_plan(config, 'standard', method='quintic', arms=['left'], joints=[1], poses=['default'])
    skipped = {c.name for c in plan if c.skip}
    assert skipped == {'sine_5deg_4s', 'sine_5deg_1.2s', 'sine_2hz', 'sine_4hz'}


@pytest.mark.parametrize('spec', [
    {'script': 'joint_sine', 'amplitude_deg': 6, 'period': 4, 'duration': 8},            # > 5 deg
    {'script': 'joint_sine', 'amplitude_deg': 5, 'period': 1., 'duration': 6},           # 31 deg/s
    {'script': 'joint_sine', 'amplitude_deg': .1, 'period': .2, 'duration': 5},          # 5 Hz
    {'script': 'joint_sine', 'amplitude_deg': 1, 'period': 4, 'duration': 3},            # shorter than ramps
    {'script': 'joint_step', 'step_deg': 5.5, 'hold': 1, 'repeats': 1},
    {'script': 'joint_step', 'step_deg': 1, 'hold': 0, 'repeats': 1},
    {'script': 'cartesian_circle'},
])
def test_case_caps(spec):
    with pytest.raises(ValueError):
        mc.check_spec('x', spec)


def test_case_arguments(config):
    plan = mc.build_plan(config, 'standard', arms=['right'], joints=[3], poses=['default'])
    sine = next(c for c in plan if c.name == 'sine_5deg_1.2s')
    assert mc.case_argv(sine, 100., '/out') == [
        '--yes', '--arms', 'right', '--joints', '3', '--rate', '100', '--output-dir', '/out',
        '--amplitude-deg', '5', '--period', '1.2', '--duration', '6', '--send-derivatives', 'acceleration']
    step = next(c for c in plan if c.name == 'step_2')
    step.direction = -1
    assert mc.case_argv(step, 50., '/out')[-6:] == ['--step-deg', '-2', '--hold', '1.5', '--repeats', '2']
    assert sine.run_seconds == 7.5 and step.run_seconds == 7.5
    # The joint scripts accept exactly these arguments.
    from dual_crx_control.motion import joint_sine, joint_step
    args = joint_sine.parse_args(mc.case_argv(sine, 100., '/out'))
    assert (args.joints, args.amplitude_deg, args.send_derivatives) == ([3], 5., 'acceleration')
    args = joint_step.parse_args(mc.case_argv(step, 50., '/out'))
    assert (args.joints, args.step_deg) == ([3], -2.)
    every = next(c for c in mc.build_plan(config, 'quick') if c.group == 'all')
    assert joint_sine.parse_args(mc.case_argv(every, 100., '/o')).joints == [1, 2, 3, 4, 5, 6]


# ---------- geometry and clearance ----------

def test_geometry_matches_kdl_tcp(description, geometry):
    from dual_crx_control.robot.kinematics import CRXKinematics
    rng = np.random.default_rng(1)
    for side in mc.SIDES:
        kdl = CRXKinematics(description, f'{side}_tcp')
        for _ in range(5):
            q = rng.uniform(-1., 1., 6)
            np.testing.assert_allclose(geometry[side].points(q)['tcp'], kdl.fk(q)[:3, 3], atol=1e-9)


def test_segment_distance():
    p = np.array
    assert mc.segment_distance(p([0., 0, 0]), p([1., 0, 0]), p([0., 1, 0]), p([1., 1, 0])) == pytest.approx(1.)
    assert mc.segment_distance(p([0., 0, 0]), p([1., 0, 0]), p([.5, -1, 1]), p([.5, 1, 1])) == pytest.approx(1.)
    assert mc.segment_distance(p([0., 0, 0]), p([1., 0, 0]), p([2., 0, 0]), p([3., 0, 0])) == pytest.approx(1.)
    assert mc.segment_distance(p([0., 0, 0]), p([0., 0, 0]), p([0., 3, 4]), p([0., 3, 4])) == pytest.approx(5.)


def test_clearance_and_step_direction(config, geometry):
    """The shipped poses and base placement (v2 installation), with the assumed hand."""
    plan = mc.apply_clearance(mc.build_plan(config, 'standard'), config, geometry)
    assert not [c.id for c in plan if c.skip and 'excluded' not in c.skip]   # only the configured exclusions
    by_id = {c.id: c for c in plan}
    radius = config['clearance']['hand_radius_m']
    # Default pose, left J2 +-5 deg: the hand tip comes down to about 0.43 m.
    assert by_id['default/left/J2/sine_5deg_4s'].clearance['lowest_m'] == pytest.approx(.43, abs=.02)
    assert by_id['default/left/J2/sine_5deg_4s'].clearance['table_clearance_m'] == pytest.approx(
        by_id['default/left/J2/sine_5deg_4s'].clearance['lowest_m'] - radius)
    # J1 does not change the height; the bent pose, forearms down, stays above the table.
    j1 = [c.clearance['lowest_m'] for c in plan if c.pose == 'default' and c.joints == (1,) and c.arms == ('left',)]
    assert max(j1) - min(j1) < .005
    assert min(c.clearance['lowest_m'] for c in plan if c.pose == 'bent' and c.clearance) > .15
    # Steps go up: left J2 negative, right J2 positive; one sign per arm and joint.
    signs = {}
    for c in plan:
        if not c.is_sine:
            signs.setdefault((c.pose, c.arms, c.joints), set()).add(c.direction)
    assert all(len(s) == 1 for s in signs.values())
    assert signs[('default', ('left',), (2,))] == {-1} and signs[('default', ('right',), (2,))] == {1}
    assert min(c.clearance['arm_gap_m'] for c in plan if c.clearance) > .35


def test_step_directions_override(config, geometry):
    fixed = copy.deepcopy(config)
    fixed['step_directions'] = {'default/left/J2': 1}
    plan = mc.apply_clearance(mc.build_plan(fixed, 'standard', poses=['default'], joints=[2]), fixed, geometry)
    steps = [c for c in plan if not c.is_sine]
    assert {c.direction for c in steps if c.arms == ('left',)} == {1}
    assert {c.direction for c in steps if c.arms == ('right',)} == {1}       # automatic, as before
    lowest = {c.id: c.clearance['lowest_m'] for c in steps}
    assert lowest['default/left/J2/step_5'] < lowest['default/left/J2/step_0.5']   # going down now
    fixed['step_directions'] = {'default/left/J2': 2}
    with pytest.raises(ValueError):
        mc.apply_clearance(mc.build_plan(fixed, 'standard', poses=['default'], joints=[2]), fixed, geometry)


def test_clearance_skips_what_does_not_fit(config, geometry):
    tight = copy.deepcopy(config)
    tight['clearance']['hand_radius_m'] = .39   # leaves less than 5 cm below the largest J2 sines only
    plan = mc.apply_clearance(mc.build_plan(tight, 'standard', poses=['default'], arms=['left'], joints=[1, 2]),
                              tight, geometry)
    skipped = {c.name for c in plan if c.skip}
    assert {'sine_5deg_4s', 'sine_5deg_1.2s'} <= skipped and all(c.joints == (2,) for c in plan if c.skip)
    assert 'table clearance' in next(c for c in plan if c.skip).skip
    gap = copy.deepcopy(config)
    gap['clearance']['min_arm_gap_m'] = 2.
    plan = mc.apply_clearance(mc.build_plan(gap, 'quick'), gap, geometry)
    assert all(c.skip and c.skip.startswith('arm gap') for c in plan)
    one = mc.apply_clearance(mc.build_plan(config, 'quick'), config, {'left': geometry['left']})
    assert all(c.skip == 'arm missing from the robot description' for c in one)


# ---------- judging ----------

def entry(arm='left', joint=1, **metrics):
    base = {'lag_ms': 92., 'err_rms': .003, 'err_max': .01, 'peak_acc_it': 50., 'acc_table': 937.5,
            'other_joints': {f'J{k}': .001 for k in range(1, 7) if k != joint}, 'return_err_deg': .001,
            'gap_fb_ms': 4., 'gap_it_ms': 4., 'gap_tg_ms': 10., 'sine_freq_hz': .25, 'gain': .999,
            'gain_it': 1., 'delay_tg_it_ms': 14., 'delay_tg_fb_ms': 111., 'fit_resid_deg': .003}
    base.update(metrics)
    return {'arm': arm, 'joint': joint, 'metrics': base, 'steps': []}


def summary(*entries, force=None, events=()):
    return {'arms': list(entries) or [entry()], 'max_force': force if force is not None else {'left': 3., 'right': 1.},
            'events': list(events)}


def run(s=None, code=0, outcome='completed'):
    return {'returncode': code, 'timed_out': False, 'summary': s if s is not None else summary(), 'outcome': outcome}


QUIET = {'gate': [], 'limiter': [], 'limiter_seen': True, 'rosout': [], 'idle_motion_deg': {'right': .001}}


def case(config, name='sine_1deg_4s', group='single', arms=('left',), joints=(1,)):
    return mc.Case(mc.case_id('default', arms, joints, name), 'default', group, name, arms, joints,
                   dict(config['cases'][name]))


def codes(result, level):
    return {c['code'] for c in result['checks'] if c['level'] == level}


def test_clean_case_passes(config):
    result = mc.judge(case(config), run(), QUIET, config)
    assert result['level'] == mc.PASS and not result['abort'] and not result['stop_group']
    assert codes(result, mc.SKIP) == {'R1-R6'}
    assert {'A1', 'A2', 'A3', 'A4', 'A5', 'A6', 'A7', 'A8', 'A9', 'A10', 'A11'} <= codes(result, mc.PASS)


def test_stops_abort_the_suite(config):
    gate = {'source': 'interpolation', 'level': 'warn', 'label': '插值器 WAIT: stale feedback', 't': 3.}
    trip = {'source': 'limiter', 'level': 'crit', 'label': '力限制器 TRIPPED', 't': 3.}
    alarm = {'source': 'left/error_code', 'level': 'crit', 'label': '左臂控制柜报警 SRVO-050', 't': 3.}
    escape = {'source': 'left/contact_stop', 'level': 'info', 'label': '左臂接触停止：ESCP（推开逃离中）', 't': 3.}
    for events, code in (([gate], 'A1'), ([trip], 'A2'), ([alarm], 'A3'), ([escape], 'A3')):
        result = mc.judge(case(config), run(summary(events=events)), QUIET, config)
        assert result['abort'] and code in codes(result, mc.FAIL), code
    for r in (run(code=1), run(outcome='interrupted (Ctrl+C)'), {'returncode': 0, 'timed_out': True,
                                                                  'summary': None, 'outcome': None}):
        result = mc.judge(case(config), r, QUIET, config)
        assert result['abort'] and 'A4' in codes(result, mc.FAIL)
    assert mc.judge(case(config), run(), QUIET | {'limiter': ['TRIPPED']}, config)['abort']


def test_startup_gate_problem_fails_without_abort(config):
    result = mc.judge(case(config), run(), QUIET | {'gate': ['WAIT: stale feedback']}, config)
    assert 'A1' in codes(result, mc.FAIL) and not result['abort']
    assert 'startup' in next(c['message'] for c in result['checks'] if c['code'] == 'A1')


def test_absolute_limits(config):
    t = config['thresholds']
    result = mc.judge(case(config), run(summary(force={'left': t['force_n'] + .1})), QUIET, config)
    assert 'A6' in codes(result, mc.FAIL) and result['stop_group'] and not result['abort']
    checks = [
        ({'peak_acc_it': .95 * 937.5}, 'A7'), ({'return_err_deg': .05}, 'A8'),
        ({'other_joints': {'J2': .05}}, 'A9'), ({'gap_fb_ms': 60.}, 'A11'),
    ]
    for metrics, code in checks:
        result = mc.judge(case(config), run(summary(entry(**metrics))), QUIET, config)
        assert code in codes(result, mc.FAIL) and not result['abort'], code
    assert 'A11' in codes(mc.judge(case(config), run(summary(entry(gap_it_ms=25.))), QUIET, config), mc.WARN)
    idle = mc.judge(case(config), run(), QUIET | {'idle_motion_deg': {'right': .05}}, config)
    assert 'A10' in codes(idle, mc.FAIL)
    assert 'A5' in codes(mc.judge(case(config), run(), QUIET | {'rosout': ['x: rejected']}, config), mc.FAIL)


def test_other_joints_limit_grows_with_amplitude(config):
    """Left J2 5 deg steps on hardware dragged J3 by 0.058 deg and it came back."""
    step = case(config, 'step_5')
    coupled = {'J3': .058, 'J4': .001, 'J5': .001, 'J6': .001, 'J1': .001}
    back = {k: .001 for k in coupled}
    result = mc.judge(step, run(summary(entry(other_joints=coupled, other_joints_final=back))), QUIET, config)
    assert 'A9' not in codes(result, mc.FAIL)
    stays = dict(back, J3=.03)
    result = mc.judge(step, run(summary(entry(other_joints=coupled, other_joints_final=stays))), QUIET, config)
    assert 'A9' in codes(result, mc.FAIL)
    # A 1 deg case keeps the 0.03 deg floor.
    result = mc.judge(case(config, 'step_1'), run(summary(entry(other_joints=coupled, other_joints_final=back))),
                      QUIET, config)
    assert 'A9' in codes(result, mc.FAIL)


def test_steps(config):
    step = case(config, 'step_2')
    good = entry(sine_freq_hz=None, gain=None, delay_tg_fb_ms=None)
    good['steps'] = [{'overshoot_pct': .4, 'residual_p2p_deg': .005, 'delay_50_ms': 220., 'rise_10_90_ms': 130.}] * 4
    assert mc.judge(step, run(summary(good)), QUIET, config)['level'] == mc.PASS
    bad = copy.deepcopy(good)
    bad['steps'][1] = {'overshoot_pct': 6., 'residual_p2p_deg': .05, 'delay_50_ms': 220., 'rise_10_90_ms': 130.}
    assert {'A12', 'A13'} <= codes(mc.judge(step, run(summary(bad)), QUIET, config), mc.FAIL)   # 0.12 deg
    # Above 2 % but a small angle: 3 % of 2 deg, and 8.5 % of 0.5 deg (J6 on hardware) pass.
    small = copy.deepcopy(good)
    small['steps'][1] = dict(good['steps'][1], overshoot_pct=3.)
    assert 'A12' not in codes(mc.judge(step, run(summary(small)), QUIET, config), mc.FAIL)
    small['steps'][1] = dict(good['steps'][1], overshoot_pct=8.5)
    assert 'A12' not in codes(mc.judge(case(config, 'step_0.5'), run(summary(small)), QUIET, config), mc.FAIL)
    assert 'A12' in codes(mc.judge(step, run(summary(small)), QUIET, config), mc.FAIL)                # 0.17 deg
    none = copy.deepcopy(good)
    none['steps'] = []
    assert 'A12' in codes(mc.judge(step, run(summary(none)), QUIET, config), mc.FAIL)


def test_mock_skips_controller_checks(config):
    result = mc.judge(case(config), run(summary(force={})), QUIET | {'limiter_seen': False}, config, mock=True)
    assert {'A2', 'A3', 'A6'} <= codes(result, mc.SKIP) and result['level'] == mc.PASS
    real = mc.judge(case(config), run(), QUIET | {'limiter_seen': False}, config)
    assert 'A2' in codes(real, mc.FAIL) and real['abort']


def test_relative_criteria(config):
    c = case(config)
    stats = lambda v: {'median': v, 'min': v, 'max': v, 'n': 3}
    baseline = {'force': stats(3.), 'entries': {'left/J1': {
        'lag_ms': stats(92.), 'delay_tg_fb_ms': stats(111.), 'gain': stats(.999), 'err_rms': stats(.003),
        'err_max': stats(.01)}}}
    ok = mc.judge(c, run(), QUIET, config, baseline=baseline)
    assert ok['level'] == mc.PASS and {'R1', 'R2', 'R3', 'R4', 'R6'} <= codes(ok, mc.PASS)
    slow = mc.judge(c, run(summary(entry(lag_ms=110., delay_tg_fb_ms=135., gain=.95, err_rms=.03),
                                   force={'left': 7.})), QUIET, config, baseline=baseline)
    assert {'R1', 'R2', 'R3', 'R4', 'R6'} <= codes(slow, mc.FAIL) and not slow['abort']
    missing = mc.judge(c, run(), QUIET, config, baseline={'entries': {}})
    assert 'R1-R5' in codes(missing, mc.SKIP)


def test_dual_and_all_joint_criteria(config):
    dual = case(config, group='dual', arms=mc.SIDES)
    s = summary(entry('left'), entry('right', delay_tg_fb_ms=125.))
    result = mc.judge(dual, run(s), QUIET | {'idle_motion_deg': {}}, config,
                      single_lags={('default', 'left', 1): 90., ('default', 'right', 1): 70.})
    r7 = [c for c in result['checks'] if c['code'] == 'R7']
    assert r7 and r7[0]['level'] == mc.FAIL and r7[0]['value'] == pytest.approx(14.)
    r8 = {c['message'].split()[0]: c['level'] for c in result['checks'] if c['code'] == 'R8'}
    assert r8 == {'left/J1': mc.PASS, 'right/J1': mc.FAIL}
    assert 'A10' in codes(result, mc.SKIP)
    every = case(config, 'all_sine_1deg_4s', 'all', mc.SIDES, tuple(range(1, 7)))
    entries = [entry(a, j, other_joints={}) for a in mc.SIDES for j in range(1, 7)]
    assert 'A9' in codes(mc.judge(every, run(summary(*entries)), QUIET, config), mc.SKIP)


def test_per_arm_checks_name_and_blame_one_arm(config):
    """A dual case where only the left misses a limit: the right cell of the overview stays PASS."""
    dual = case(config, 'step_2', group='dual', arms=mc.SIDES, joints=(2,))
    steps = [{'overshoot_pct': .4, 'residual_p2p_deg': .005}] * 4
    left, right = entry('left', 2, return_err_deg=.05), entry('right', 2)
    left['steps'] = right['steps'] = steps
    result = mc.judge(dual, run(summary(left, right, force={'left': 15.7, 'right': 4.})),
                      QUIET | {'idle_motion_deg': {}}, config)
    a8 = {c['arm']: c for c in result['checks'] if c['code'] == 'A8'}
    assert a8['left']['level'] == mc.FAIL and a8['left']['message'].startswith('left: return to start')
    assert a8['right']['level'] == mc.PASS and a8['right']['message'].startswith('right: ')
    for code in ('A6', 'A7', 'A9', 'A11', 'A12', 'A13'):
        assert {c['arm'] for c in result['checks'] if c['code'] == code} == set(mc.SIDES), code
    assert all(c['arm'] is None for c in result['checks'] if c['code'] in ('A1', 'A2', 'A3', 'A4', 'A5'))
    r = {**dual.to_dict(), 'executed': True, 'level': result['level'], 'checks': result['checks']}
    assert mc.arm_level(r, 'left') == mc.FAIL and mc.arm_level(r, 'right') == mc.PASS
    assert mc.overview([r])['default']['arms'] == {'left': {2: mc.FAIL}, 'right': {2: mc.PASS}}
    # A check of the whole case counts against both arms.
    shared = mc.judge(dual, run(summary(left, right)), QUIET | {'idle_motion_deg': {}, 'rosout': ['x']}, config)
    r = {**dual.to_dict(), 'executed': True, 'level': shared['level'], 'checks': shared['checks']}
    assert mc.overview([r])['default']['arms'] == {'left': {2: mc.FAIL}, 'right': {2: mc.FAIL}}


def test_single_arm_lags_and_overview(config):
    results = [
        {'pose': 'default', 'group': 'single', 'arms': ('left',), 'joints': (1,), 'level': mc.PASS,
         'summary_arms': [entry(lag_ms=90.)]},
        {'pose': 'default', 'group': 'single', 'arms': ('left',), 'joints': (1,), 'level': mc.WARN,
         'summary_arms': [entry(lag_ms=94.)]},
        {'pose': 'default', 'group': 'dual', 'arms': mc.SIDES, 'joints': (2,), 'level': mc.FAIL, 'summary_arms': []},
        {'pose': 'default', 'group': 'all', 'arms': mc.SIDES, 'joints': tuple(range(1, 7)), 'level': mc.PASS},
    ]
    assert mc.single_arm_lags(results) == {('default', 'left', 1): 92.}
    grid = mc.overview(results)['default']
    assert grid['arms']['left'] == {1: mc.WARN, 2: mc.FAIL} and grid['arms']['right'] == {2: mc.FAIL}
    assert grid['all'] == mc.PASS


def test_suite_verdict():
    passed = [{'level': mc.PASS, 'executed': True}, {'level': mc.SKIP, 'executed': False}]
    v = mc.suite_verdict(passed, baseline_used=False, clearance_measured=False)
    assert v['level'] == mc.PASS and v['run'] == 1
    assert any('R1-R6' in n for n in v['notes']) and any('assumed' in n for n in v['notes'])
    assert any('1 case(s) skipped' in n for n in v['notes'])
    assert mc.suite_verdict(passed + [{'level': mc.WARN, 'executed': True}], baseline_used=True)['level'] == mc.WARN
    assert mc.suite_verdict(passed, aborted='Ctrl+C', baseline_used=True)['level'] == mc.FAIL
    assert mc.suite_verdict([{'level': mc.FAIL, 'executed': True}], baseline_used=True)['level'] == mc.FAIL


# ---------- baseline ----------

FINGERPRINT = {'method': 'ruckig', 'input_rate_hz': 100., 'acceleration_limit_fraction': 1., 'jerk_limit_fraction': .333,
               'ruckig_target_timeout': .03, 'out_cmd_interp_buff_target': 8, 'payload': {'left': {'mass_kg': 1.3}},
               'speed_clamp_limit': {'left': 1000, 'right': 1000}, 'git': {'commit': 'abc'}, 'host': 'pc'}


def suite_with(lags, fingerprint=FINGERPRINT, level=mc.PASS):
    results = [{'pose': 'default', 'group': 'single', 'name': 'sine_1deg_4s', 'arms': ['left'], 'joints': [1],
                'executed': True, 'level': level, 'max_force': 3. + lag / 100,
                'summary_arms': [entry(lag_ms=lag)]} for lag in lags]
    return {'fingerprint': dict(fingerprint), 'results': results, 'dir': 'runs/x'}


def test_baseline_roundtrip(config, tmp_path):
    baseline = mc.build_baseline([suite_with([90.]), suite_with([94.]), suite_with([92.]),
                                  suite_with([200.], level=mc.FAIL)])
    key = 'default/left/J1/sine_1deg_4s'
    assert baseline['cases'][key]['entries']['left/J1']['lag_ms'] == {'median': 92., 'min': 90., 'max': 94., 'n': 3}
    assert 'git' not in baseline['fingerprint'] and baseline['recorded']['git'] == {'commit': 'abc'}
    import yaml
    path = tmp_path / 'baseline.yaml'
    path.write_text(yaml.safe_dump(baseline))
    loaded = mc.load_baseline(path)
    cases, note = mc.baseline_for(loaded, dict(FINGERPRINT, git={'commit': 'other'}, host='other'))
    assert note is None and key in cases
    result = mc.judge(case(config), run(), QUIET, config, baseline=cases[key])
    assert 'R1' in codes(result, mc.PASS)
    cases, note = mc.baseline_for(loaded, dict(FINGERPRINT, jerk_limit_fraction=.45))
    assert cases is None and 'jerk_limit_fraction' in note
    assert mc.baseline_for(None, FINGERPRINT)[0] is None
    assert mc.load_baseline(tmp_path / 'missing.yaml') is None


def test_baseline_refuses_mixed_or_mock_runs():
    with pytest.raises(ValueError, match='input_rate_hz'):
        mc.build_baseline([suite_with([90.]), suite_with([91.], dict(FINGERPRINT, input_rate_hz=50.))])
    mock = suite_with([90.])
    mock['mock'] = True
    with pytest.raises(ValueError, match='mock'):
        mc.build_baseline([mock])
    with pytest.raises(ValueError):
        mc.build_baseline([])


def test_pose_degrees(config):
    assert mc.pose_degrees(config, 'bent') == {'left': [0., -30., -60., -90., -90., 0.],
                                               'right': [0., 30., 240., 90., 90., 0.]}
    assert mc.pose_degrees(config, 'default')['left'] == [0., -15., -15., -90., -90., 0.]
    with pytest.raises(ValueError):
        mc.pose_degrees(config, 'nowhere')
    # Both test poses are mirror images: right J2 = -left J2, right J3 = 180 - left J3.
    for name in ('default', 'bent'):
        p = mc.pose_degrees(config, name)
        assert p['right'][1] == -p['left'][1] and p['right'][2] == 180 - p['left'][2]
    assert not math.isclose(mc.pose_degrees(config, 'bent')['left'][1], -15.)
