"""Offline rules of the read-only hardware check; no ROS graph is needed."""
import json
import math

import pytest

from dual_crx_control.robot.hardware_check import (
    FAIL, INFO, OK, WARN, Options, evaluate, format_report, report_json, summary)

STATUS = dict(in_error=False, tp_enabled=False, e_stopped=False, motion_possible=False, contact_stop_mode=1)
EXT = dict(error_code='', in_motion=False, drives_powered=True, gen_override=100,
           speed_clamp_limit=1000., control_mode='AUTO')
NOW = 10.


def healthy_arm(side, hz=500., force=(1., 2., 2.)):
    times = [NOW - 1 + i / hz for i in range(int(hz))]
    q = {f'{side}_J{i}': .1 * i for i in range(1, 7)}
    return dict(connection={'is_connected': True}, status=dict(STATUS), status_ext=dict(EXT),
                joints=[(t, dict(q)) for t in times], wrench=[(t, force, (.1, 0., 0.)) for t in times])


def data(**overrides):
    result = {side: healthy_arm(side) for side in ('left', 'right')}
    result.update(limiter=None, interpolation=None)
    result.update(overrides)
    return result


def levels(checks, scope, name):
    return [c.level for c in checks if c.scope == scope and c.name == name]


def test_healthy_read_only_passes():
    checks = evaluate(data(), Options(), NOW)
    assert summary(checks)[0] == OK
    assert levels(checks, 'left', 'motion_possible') == [INFO]
    assert levels(checks, 'global', 'limiter') == [INFO]
    assert 'J1-J6 = 5.73' in next(c.message for c in checks if c.name == 'joints_deg')


@pytest.mark.parametrize('field', ['e_stopped', 'in_error', 'tp_enabled'])
def test_status_flags_fail(field):
    d = data()
    d['right']['status'][field] = True
    checks = evaluate(d, Options(), NOW)
    assert levels(checks, 'right', field) == [FAIL]
    assert levels(checks, 'left', field) == [OK]
    assert summary(checks)[0] == FAIL


def test_missing_driver_topics_fail_with_publisher_count():
    d = data()
    d['left'].update(connection=None, status=None, status_ext=None,
                     publishers={'connection_status': 0, 'robot_status': 0, 'robot_status_ext': 0})
    checks = evaluate(d, Options(), NOW)
    assert levels(checks, 'left', 'connection') == [FAIL]
    message = next(c.message for c in checks if c.scope == 'left' and c.name == 'robot_status')
    assert message == 'no robot_status received (0 publishers)'


def test_drives_off_fails_and_in_motion_warns():
    d = data()
    d['left']['status_ext'].update(drives_powered=False, in_motion=True)
    checks = evaluate(d, Options(), NOW)
    assert levels(checks, 'left', 'drives_powered') == [FAIL]
    assert levels(checks, 'left', 'in_motion') == [WARN]


def test_expect_motion_requires_motion_limiter_and_interpolator():
    checks = evaluate(data(), Options(expect_motion=True), NOW)
    assert levels(checks, 'left', 'motion_possible') == [FAIL]
    assert levels(checks, 'global', 'limiter') == [FAIL]
    d = data(limiter='ARMED', interpolation='ACTIVE')
    for side in ('left', 'right'):
        d[side]['status']['motion_possible'] = True
    checks = evaluate(d, Options(expect_motion=True), NOW)
    assert summary(checks)[0] == OK
    assert levels(checks, 'global', 'limiter') == levels(checks, 'global', 'interpolation') == [OK]
    d.update(limiter='WARMUP', interpolation='WAIT: collision limiter WARMUP')
    checks = evaluate(d, Options(expect_motion=True), NOW)
    assert levels(checks, 'global', 'limiter') == levels(checks, 'global', 'interpolation') == [WARN]


@pytest.mark.parametrize('key,state', [('limiter', 'TRIPPED'), ('limiter', 'STOP_FAILED'),
                                       ('interpolation', 'FAULT: tracking error')])
def test_blocking_global_states_fail(key, state):
    checks = evaluate(data(**{key: state}), Options(), NOW)
    assert levels(checks, 'global', key) == [FAIL]


def test_stale_slow_and_missing_streams():
    d = data()
    d['left']['joints'] = [(t - 2., q) for t, q in d['left']['joints']]
    d['right']['wrench'] = d['right']['wrench'][::50]
    checks = evaluate(d, Options(), NOW)
    assert levels(checks, 'left', 'joint_states') == [FAIL]
    assert levels(checks, 'right', 'wrench') == [WARN]
    d = data()
    d['left']['joints'] = []
    d['left']['wrench'] = []
    checks = evaluate(d, Options(), NOW)
    assert levels(checks, 'left', 'joint_states') == [FAIL]
    assert levels(checks, 'left', 'wrench') == [FAIL]


def test_bad_joint_values_fail():
    d = data()
    d['left']['joints'][-1][1].pop('left_J3')
    assert levels(evaluate(d, Options(), NOW), 'left', 'joint_states') == [FAIL]
    d = data()
    d['left']['joints'][5][1]['left_J2'] = math.nan
    assert levels(evaluate(d, Options(), NOW), 'left', 'joint_states') == [FAIL]


def test_motion_and_force_warnings():
    d = data()
    t, q = d['left']['joints'][-1]
    d['left']['joints'][-1] = (t, dict(q, left_J1=q['left_J1'] + math.radians(.5)))
    d['right'] = healthy_arm('right', force=(0., 0., 12.))
    checks = evaluate(d, Options(), NOW)
    assert levels(checks, 'left', 'still') == [WARN]
    assert levels(checks, 'right', 'force') == [WARN]
    assert summary(checks)[0] == WARN
    d = data(right=healthy_arm('right', force=(0., 0., 0.)))
    d['right']['wrench'] = [(t, f, (0., 0., 0.)) for t, f, _ in d['right']['wrench']]
    assert levels(evaluate(d, Options(), NOW), 'right', 'force') == [WARN]


def test_single_arm_ignores_other_side():
    d = data()
    del d['right']
    checks = evaluate(d, Options(arms=('left',)), NOW)
    assert summary(checks)[0] == OK
    assert {c.scope for c in checks} == {'left', 'global'}


def first_messages(options, seconds=.2, skip=()):
    from dual_crx_control.robot.hardware_check import expected_streams
    return {name: seconds for name in expected_streams(options) if name not in skip}


def test_first_message_is_reported_and_slow_discovery_warns():
    options = Options()
    checks = evaluate(data(first_message=first_messages(options)), options, NOW)
    assert levels(checks, 'global', 'first_message') == [OK]
    assert summary(checks)[0] == OK
    slow = first_messages(options)
    slow['left/joint_states'] = 2.09
    checks = evaluate(data(first_message=slow), options, NOW)
    message = next(c.message for c in checks if c.name == 'first_message')
    assert levels(checks, 'global', 'first_message') == [WARN]
    assert message.startswith('all streams within 2.09 s (last: left/joint_states)')
    assert levels(evaluate(data(), options, NOW), 'global', 'first_message') == []


def test_first_message_names_streams_that_never_arrived():
    options = Options(expect_motion=True)
    d = data(first_message=first_messages(options, skip=('left/wrench', 'limiter')))
    d['left']['wrench'] = []
    checks = evaluate(d, options, NOW)
    message = next(c.message for c in checks if c.name == 'first_message')
    assert levels(checks, 'global', 'first_message') == [INFO]
    assert message == 'waited 5 s; nothing from left/wrench, limiter'
    assert levels(checks, 'left', 'wrench') == [FAIL]
    read_only = first_messages(Options())
    assert 'limiter' not in read_only and len(read_only) == 10


def test_report_formats():
    checks = evaluate(data(), Options(), NOW)
    text = format_report(checks)
    assert text.splitlines()[-1].startswith('Result: OK (0 FAIL, 0 WARN')
    report = json.loads(report_json(checks, Options()))
    assert report['verdict'] == OK and report['options']['arms'] == ['left', 'right']


def test_cli_rejects_bad_arguments():
    from importlib.util import module_from_spec, spec_from_file_location
    from pathlib import Path

    path = Path(__file__).resolve().parents[1] / 'scripts/setup/check_hardware.py'
    spec = spec_from_file_location('check_hardware_cli', path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.parse_args([]).arms == ['left', 'right']
    assert module.parse_args(['--connect-timeout', '8']).connect_timeout == 8
    for argv in (['--duration', '0'], ['--duration', '60'], ['--arms', 'left', 'left'],
                 ['--connect-timeout', '0'], ['--connect-timeout', '60']):
        with pytest.raises(SystemExit):
            module.parse_args(argv)


def fastdds(version='2.14.7-1noble.20260911.035053+shmfix1', loaded='/opt/ros/jazzy/lib/libfastrtps.so.2.14.7',
            stale_pids=()):
    return dict(package='ros-jazzy-fastrtps', version=version, loaded=loaded, system_dir='/opt/ros/jazzy/lib/',
                stale_pids=list(stale_pids))


def test_fastdds_shm_fix():
    def check(**kwargs):
        checks = evaluate(data(fastdds=fastdds(**kwargs)), Options(), NOW)
        found = [c for c in checks if c.name == 'fastdds_shm_fix']
        assert len(found) == 1
        return found[0]

    assert check().level == OK
    assert check(loaded=None).level == OK                  # another RMW: the installed package still counts
    unpatched = check(version='2.14.6-1noble.20260303.233638')
    assert unpatched.level == WARN and '0.33 s' in unpatched.message and 'README' in unpatched.message
    assert check(version=None).level == WARN
    assert 'install/fastrtps' in check(loaded='/ws/install/fastrtps/lib/libfastrtps.so.2.14.7').message
    stale = check(stale_pids=range(100, 107))
    assert stale.level == WARN and 'pid 100, 101, 102, 103, 104, ...' in stale.message
    assert levels(evaluate(data(), Options(), NOW), 'global', 'fastdds_shm_fix') == []
