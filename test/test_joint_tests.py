"""joint_sine / joint_step: CLI validation and the target sequence the base tick() sends.

tick() runs on a node object built without ROS (no Node.__init__), with a fake
motion clock, so the whole run from hold to completion is checked offline.
"""
import math
from unittest.mock import Mock

import numpy as np
import pytest

from dual_crx_control.motion import joint_sine, joint_step

START = {'left': np.array([.1, .5, -.5, 0., 1., 0.]), 'right': np.array([-1.5, -.5, 3.6, 0., -1., 0.])}


def fake(cls, args, ready=True):
    node = cls.__new__(cls)          # skip Node.__init__: tick() needs no ROS graph
    node.args = args
    node.starts = {s: START[s].copy() for s in args.arms}
    node.started_at = 0.
    node.stop_at = None
    node.motion_started = node.motion_ended = node.done = node.failed = False
    node.outcome = 'running'
    node.timer = Mock()
    node.events = None
    node.client, node.recording, node.monitor = Mock(), Mock(), Mock()
    node.ready = lambda: ready
    node.get_logger = Mock
    node.clock = -args.initial_hold
    node.elapsed_motion = lambda: node.clock
    return node


def run(node, stop_at=None, limit=120.):
    """Tick at the target rate; return (motion time, {arm: commanded joints}) per tick."""
    sent = []
    node.client.publish.side_effect = lambda commands: sent.append(
        (node.clock, {s: q.copy() for s, q in commands.items()}))
    while not node.done and not node.failed and node.clock < limit:
        if stop_at is not None and node.stop_at is None and node.clock >= stop_at:
            node.request_stop()
            if node.done:
                break
        node.tick()
        node.clock += 1. / node.args.rate
    return sent


def offsets(sent, arm='left', joint=1):
    return np.array([c[arm][joint - 1] - START[arm][joint - 1] for _, c in sent])


def max_acceleration(amplitude, period, ramp):
    """Upper bound of |d2/dt2| for an enveloped sine (smootherstep: |s'| <= 1.875, |s''| <= 5.774)."""
    w = 2 * math.pi / period
    return amplitude * (w * w + 2 * w * 1.875 / ramp + 5.774 / ramp**2)


def assert_smooth(q, rate, a_max):
    """Velocity changes per tick stay within a_max/rate: no position or velocity jumps."""
    v = np.diff(q) * rate
    assert np.abs(np.diff(v)).max() <= a_max / rate * 1.01
    assert abs(v[0]) <= a_max / rate and abs(v[-1]) <= a_max / rate


def events(node):
    return [c.args[1] for c in node.monitor.event.call_args_list]


# ---------- CLI ----------

def test_sine_defaults():
    args = joint_sine.parse_args([])
    assert (args.arms, args.joint, args.amplitude_deg, args.period, args.duration, args.ramp_time) == (
        ['left', 'right'], 1, 20., 4., 10., 1.)
    assert (args.initial_hold, args.final_hold, args.rate, args.report) == (1., .5, 50., True)
    assert not hasattr(args, 'return_mode')


@pytest.mark.parametrize('argv', [
    ['--arms', 'left', 'left'], ['--duration', '1', '--continuous'], ['--rate', '501'], ['--rate', 'nan'],
    ['--amplitude-deg', '-1'], ['--ramp-time', '0'], ['--duration', '1.5'], ['--state-timeout', 'nan'],
    ['--final-hold', '-1'], ['--return-mode', 'direct'],
])
def test_invalid_sine_options(argv):
    with pytest.raises(SystemExit):
        joint_sine.parse_args(argv)


def test_step_options():
    args = joint_step.parse_args(['--step-deg', '-2'])
    assert (args.step_deg, args.hold, args.repeats) == (-2., 2., 3)
    assert joint_step.parse_args(['--step-deg', '8', '--allow-large-step']).step_deg == 8.


@pytest.mark.parametrize('argv', [
    [], ['--step-deg', '0'], ['--step-deg', 'nan'], ['--step-deg', '5.1'], ['--step-deg', '1', '--hold', '0'],
    ['--step-deg', '1', '--repeats', '0'],
])
def test_invalid_step_options(argv):
    with pytest.raises(SystemExit):
        joint_step.parse_args(argv)


# ---------- target sequence ----------

def test_finite_sine_ends_exactly_at_start():
    args = joint_sine.parse_args(['--arms', 'left', 'right', '--joint', '2', '--amplitude-deg', '5',
                                  '--period', '1.2', '--duration', '6', '--yes'])
    node = fake(joint_sine.JointSine, args)
    sent = run(node)
    assert node.done and node.outcome == 'completed'
    for arm in ('left', 'right'):
        q = offsets(sent, arm, joint=2)
        assert q[0] == 0. and q[-1] == 0.
        assert np.abs(q).max() == pytest.approx(math.radians(5), rel=.01)
        for _, c in sent:   # only the selected joint moves
            assert np.array_equal(np.delete(c[arm], 1), np.delete(START[arm], 1))
        assert np.array_equal(sent[-1][1][arm], START[arm])
    # Done after hold + duration + final hold, with velocity continuous at both ends.
    assert sent[-1][0] == pytest.approx(args.duration + args.final_hold, abs=.03)
    assert_smooth(offsets(sent, 'left', 2), args.rate, max_acceleration(math.radians(5), 1.2, 1.))
    assert events(node) == ['motion start', 'motion end', 'completed']


def test_first_ctrl_c_ramps_continuous_sine_down():
    args = joint_sine.parse_args(['--arms', 'left', '--amplitude-deg', '5', '--period', '1.2',
                                  '--continuous', '--ramp-time', '.8', '--yes'])
    node = fake(joint_sine.JointSine, args)
    sent = run(node, stop_at=3.3)
    assert node.done and node.outcome == 'stopped smoothly (Ctrl+C)'
    assert node.stop_at == pytest.approx(3.3, abs=.03)
    assert sent[-1][0] == pytest.approx(node.stop_at + .8 + args.final_hold, abs=.03)
    q = offsets(sent)
    assert q[-1] == 0. and np.array_equal(sent[-1][1]['left'], START['left'])
    # The stop ramp multiplies the ramped sine by a second smootherstep: at most double the bound.
    assert_smooth(q, args.rate, 2 * max_acceleration(math.radians(5), 1.2, .8))
    assert events(node)[-1] == 'stopped smoothly (Ctrl+C)'


def test_second_ctrl_c_stops_at_once():
    node = fake(joint_sine.JointSine, joint_sine.parse_args(['--arms', 'left', '--continuous', '--yes']))
    run(node, stop_at=2., limit=2.3)      # first Ctrl+C: smooth stop in progress
    assert node.stop_at is not None and not node.done
    node.abort('second Ctrl+C')           # what run() does on the second Ctrl+C
    assert node.done and node.outcome == 'interrupted (second Ctrl+C)'
    node.timer.cancel.assert_called()


def test_step_targets_and_ctrl_c():
    args = joint_step.parse_args(['--arms', 'right', '--step-deg', '2', '--hold', '.5', '--repeats', '2', '--yes'])
    node = fake(joint_step.JointStep, args)
    sent = run(node)
    q = offsets(sent, 'right')
    assert set(np.round(np.degrees(q), 9)) == {0., 2.}
    rises = np.flatnonzero(np.diff(q) > 0)
    assert len(rises) == 2 and q[-1] == 0. and node.outcome == 'completed'
    assert sent[-1][0] == pytest.approx(2 * 2 * .5 + args.final_hold, abs=.03)
    # No smooth stop for steps: the first Ctrl+C stops sending.
    node = fake(joint_step.JointStep, args)
    run(node, stop_at=1.2)
    assert node.done and node.outcome == 'interrupted (Ctrl+C)'


def test_stale_feedback_stops_sending():
    node = fake(joint_sine.JointSine, joint_sine.parse_args(['--arms', 'left', '--yes']), ready=False)
    assert run(node) == []
    assert node.failed and node.outcome.startswith('failed')


# ---------- target velocities and accelerations ----------

@pytest.mark.parametrize('derivatives', ['velocity', 'acceleration'])
def test_sine_sends_its_exact_derivatives_only_when_asked(derivatives):
    args = joint_sine.parse_args(['--arms', 'left', '--amplitude-deg', '5', '--period', '1.2', '--duration', '4',
                                  '--ramp-time', '1', '--rate', '100', '--send-derivatives', derivatives])
    node = fake(joint_sine.JointSine, args)
    calls = []
    node.client.publish.side_effect = lambda commands, *extra: calls.append(
        (node.clock, commands['left'][0] - START['left'][0], [x['left'].copy() for x in extra]))
    while not node.done and node.clock < 10.:
        node.tick()
        node.clock += .01
    order = 1 if derivatives == 'velocity' else 2
    assert all(len(c[2]) == order and not any(np.any(x[1:]) for x in c[2]) for c in calls)
    t = np.array([c[0] for c in calls]); q = np.array([c[1] for c in calls])
    inside = (t > .05) & (t < 3.95)
    expected = q
    for k in range(order):
        expected = np.gradient(expected, t)
        sent = np.array([c[2][k][0] for c in calls])
        np.testing.assert_allclose(sent[inside & (t > .05 * (k + 1)) & (t < 4 - .05 * (k + 1))],
                                   expected[inside & (t > .05 * (k + 1)) & (t < 4 - .05 * (k + 1))],
                                   atol=2e-3 if k == 0 else 3e-2)
        assert sent[t >= 4.].tolist() == [0.] * int((t >= 4.).sum())
    label = dict(node.settings())['随目标发送']
    assert ('加速度' in label) == (order == 2) and '速度' in label
    plain = fake(joint_sine.JointSine, joint_sine.parse_args(['--arms', 'left']))
    assert plain.sent_derivatives() == 0


def test_client_publishes_one_point_trajectories_with_optional_derivatives():
    from types import SimpleNamespace
    from dual_crx_control.interpolation.client import JointTargetClient
    from dual_crx_control.robot.joint_config import JOINT_NAMES
    sent = []
    client = JointTargetClient.__new__(JointTargetClient)
    client.arms = ('left',)
    client.publisher = SimpleNamespace(publish=sent.append)
    from rclpy.clock import Clock, ClockType
    client.clock = Clock(clock_type=ClockType.SYSTEM_TIME)
    q = np.zeros(6)
    client.publish({'left': q})
    client.publish({'left': q}, velocities={'left': np.arange(6.)})
    client.publish({'left': q}, {'left': np.arange(6.)}, {'left': -np.arange(6.)})
    assert all(list(m.joint_names) == JOINT_NAMES['left'] and len(m.points) == 1 for m in sent)
    assert all(m.header.stamp.sec > 0 for m in sent)              # send time, used for timing
    from builtin_interfaces.msg import Time
    client.publish({'left': q}, stamp=Time(sec=7, nanosec=5))
    stamp = sent.pop().header.stamp
    assert (stamp.sec, stamp.nanosec) == (7, 5)
    points = [m.points[0] for m in sent]
    assert [len(p.velocities) for p in points] == [0, 6, 6]
    assert [len(p.accelerations) for p in points] == [0, 0, 6]
    assert list(points[2].accelerations) == list(-np.arange(6.))
    for bad in ({'velocities': {'left': np.full(6, np.nan)}},
                {'accelerations': {'left': np.zeros(6)}}):       # accelerations need velocities
        with pytest.raises(ValueError):
            client.publish({'left': q}, **bad)


# ---------- several joints in phase (check_motion.py all-joint cases) ----------

def test_joints_option():
    args = joint_sine.parse_args(['--joints', '3', '1', '2'])
    assert args.joints == [1, 2, 3] and args.joint == 1
    assert joint_sine.parse_args(['--joint', '4']).joints == [4]
    assert joint_step.parse_args(['--step-deg', '1', '--joints', '5']).joints == [5]
    for argv in (['--joints', '1', '1'], ['--joints', '7'], ['--joints']):
        with pytest.raises(SystemExit):
            joint_sine.parse_args(argv)


def test_all_joints_move_in_phase_and_return():
    args = joint_sine.parse_args(['--arms', 'left', 'right', '--joints', '1', '2', '3', '4', '5', '6',
                                  '--amplitude-deg', '1', '--period', '2', '--duration', '4',
                                  '--send-derivatives', 'acceleration', '--yes'])
    node = fake(joint_sine.JointSine, args)
    calls = []
    node.client.publish.side_effect = lambda commands, *extra: calls.append(
        ({s: q.copy() for s, q in commands.items()}, [{s: x.copy() for s, x in d.items()} for d in extra]))
    while not node.done and node.clock < 10.:
        node.tick()
        node.clock += 1. / args.rate
    assert node.outcome == 'completed' and len(calls[0][1]) == 2
    for commands, derivatives in calls:
        for arm in ('left', 'right'):
            offset = commands[arm] - START[arm]
            assert np.allclose(offset, offset[0], atol=1e-15)          # all six joints together
            for d in derivatives:
                assert np.allclose(d[arm], d[arm][0])
    peak = max(abs(c['left'][0] - START['left'][0]) for c, _ in calls)
    assert peak == pytest.approx(math.radians(1), rel=.01)
    assert all(np.array_equal(calls[-1][0][a], START[a]) for a in ('left', 'right'))
    assert node.title().startswith('双臂 J1–J6 正弦')
    step = fake(joint_step.JointStep, joint_step.parse_args(['--arms', 'left', '--joints', '2', '3',
                                                              '--step-deg', '1', '--yes']))
    assert step.title().startswith('左臂 J2+J3 阶跃')
