"""Motion gate, tracking monitor and output guards of the interpolator (no launch, no hardware)."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
import rclpy.duration
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import xacro

from dual_crx_control.interpolation import gate as g
from dual_crx_control.interpolation import node as node_module
from dual_crx_control.interpolation.node import InterpolationNode
from dual_crx_control.interpolation.ruckig import MAX_ACCELERATION
from dual_crx_control.robot.joint_config import JOINT_NAMES

ROOT = Path(__file__).resolve().parents[1]
SIDE = 'left'
DOMAIN = 181  # Keep test commands off the single-arm launch domain.


@pytest.mark.parametrize('enabled,exit_code,error', [
    (False, 0, None), (True, 0, None), (True, 1, None),
    (True, 0, KeyboardInterrupt), (True, 0, node_module.ExternalShutdownException),
    (True, None, RuntimeError), (True, None, node_module.rclpy_implementation.RCLError),
    (True, 0, node_module.rclpy_implementation.RCLError),
])
def test_standalone_gc_lifetime(monkeypatch, enabled, exit_code, error):
    # Exercise the real ROS parameter and teardown without freezing pytest itself.
    calls = []
    monkeypatch.setattr(node_module, 'gc', SimpleNamespace(
        freeze=lambda: calls.append('freeze'), unfreeze=lambda: calls.append('unfreeze')))
    init, destroy = rclpy.init, InterpolationNode.destroy_node
    args = [] if enabled else ['--ros-args', '-p', 'gc_freeze:=false']
    monkeypatch.setattr(rclpy, 'init', lambda: init(args=args, domain_id=DOMAIN))

    def spin(node, executor, timeout_sec):
        assert isinstance(executor, node_module.SingleThreadedExecutor)
        assert node.describe_parameter('gc_freeze').read_only
        assert node.get_parameter('gc_freeze').value is enabled
        calls.append('spin')
        if error:
            if error is node_module.rclpy_implementation.RCLError and exit_code == 0:
                rclpy.shutdown()
            raise error()
        node.exit_code = exit_code

    def close(node):
        calls.append('destroy')
        return destroy(node)

    monkeypatch.setattr(rclpy, 'spin_once', spin)
    monkeypatch.setattr(InterpolationNode, 'destroy_node', close)
    with pytest.raises(error if exit_code is None else SystemExit) as result:
        node_module.main()
    if exit_code is not None:
        assert result.value.code == exit_code
    assert calls == (['freeze', 'spin', 'unfreeze', 'destroy'] if enabled else ['spin', 'destroy'])
    assert not rclpy.ok()


@pytest.fixture(scope='module')
def description():
    return xacro.process_file(str(ROOT / 'urdf/dual_crx.urdf.xacro')).toxml()


# ----- pure logic -----------------------------------------------------------

def ready_gate(**kw):
    gate = g.MotionGate(['left'], require_status=True, require_limiter=True, **kw)
    gate.limits['left'] = (np.full(6, -3.), np.full(6, 3.))
    gate.feedback('left', 10.)
    gate.robot_status('left', 10., motion_possible=True, in_error=False, e_stopped=False, tp_enabled=False)
    gate.limiter('ARMED')
    gate.command_controller('left', True)
    return gate


def test_gate_opens_only_when_everything_is_ready():
    assert ready_gate().evaluate(10.05) == (None, [])
    empty = g.MotionGate(['left'], require_status=True, require_limiter=True)
    kind, reasons = empty.evaluate(0.)
    assert kind == g.CONTROLLER and any('robot_status missing' in r for r in reasons)
    relaxed = g.MotionGate(['left'], require_status=False, require_limiter=False, require_controller=False)
    assert relaxed.evaluate(0.)[0] == g.SOFTWARE


def test_inactive_command_controller_closes_with_reason_b():
    gate = ready_gate()
    gate.command_controller('left', False)
    assert gate.evaluate(10.01) == (g.CONTROLLER, ['left forward_position_controller not active'])
    gate = g.MotionGate(['left'], require_status=False, require_limiter=False)
    assert 'left forward_position_controller not active' in gate.evaluate(0.)[1]


@pytest.mark.parametrize('field, text', [('motion_possible', 'motion_possible=false'),
                                         ('in_error', 'in_error'), ('e_stopped', 'e_stopped'),
                                         ('tp_enabled', 'tp_enabled')])
def test_controller_status_closes_with_reason_b(field, text):
    gate = ready_gate()
    status = dict(motion_possible=True, in_error=False, e_stopped=False, tp_enabled=False)
    status[field] = not status[field]
    gate.robot_status('left', 10., **status)
    assert gate.evaluate(10.01) == (g.CONTROLLER, [f'left {text}'])


def test_contact_stop_is_kind_c_and_escape_kind_b():
    gate = ready_gate()
    status = dict(motion_possible=True, in_error=False, e_stopped=False, tp_enabled=False)
    gate.robot_status('left', 10., **status, contact_stop_mode=2)
    assert gate.evaluate(10.01) == (g.CONTACT, ['left contact stop STOP'])
    gate.robot_status('left', 10., **status, contact_stop_mode=4)
    assert gate.evaluate(10.01) == (g.CONTROLLER, ['left contact stop ESCP (push to escape)'])
    # Once the controller drops motion_possible, kind B wins: stop publishing at once.
    gate.robot_status('left', 10., **dict(status, motion_possible=False), contact_stop_mode=2)
    assert gate.evaluate(10.01) == (g.CONTROLLER, ['left contact stop STOP', 'left motion_possible=false'])


@pytest.mark.parametrize('mode', [None, 0, 1, 3])
def test_other_contact_stop_modes_keep_the_gate_open(mode):
    gate = ready_gate()
    gate.robot_status('left', 10., motion_possible=True, in_error=False, e_stopped=False, tp_enabled=False,
                      contact_stop_mode=mode)
    assert gate.evaluate(10.01) == (None, [])


def test_stale_inputs():
    gate = ready_gate()
    kind, reasons = gate.evaluate(10. + g.FEEDBACK_TIMEOUT_SEC + .01)
    assert kind == g.SOFTWARE and reasons == ['left joint feedback stale']
    gate.feedback('left', 11.)
    assert gate.evaluate(11. + .01)[0] == g.CONTROLLER  # status now older than 0.5 s
    gate = ready_gate()
    gate.limiter('DEGRADED')
    assert gate.evaluate(10.01) == (g.SOFTWARE, ['collision limiter DEGRADED'])


def test_target_limits_margin():
    limits = {'left': (np.full(6, -1.), np.full(6, 1.))}
    g.check_target_limits({'left': np.full(6, .9)}, limits)
    with pytest.raises(ValueError, match='left_J3'):
        g.check_target_limits({'left': np.array([0, 0, 1 - g.LIMIT_MARGIN_RAD / 2, 0, 0, 0])}, limits)


def test_parse_joint_limits(description):
    lower, upper = g.parse_joint_limits(description, 'right')
    assert lower.shape == upper.shape == (6,) and np.all(upper > lower)
    with pytest.raises(ValueError):
        g.parse_joint_limits('<robot name="x"/>', 'left')


def test_clamp_step():
    q, clamped = g.clamp_step(np.zeros(6), np.array([1., -1, .001, 0, 0, 0]), np.full(6, .01))
    np.testing.assert_allclose(q, [.01, -.01, .001, 0, 0, 0])
    assert clamped
    assert g.clamp_step(None, np.ones(6), np.full(6, .01)) == (pytest.approx(np.ones(6)), False)


def test_tracking_monitor_tolerance_and_hold():
    m = g.TrackingMonitor(tolerance_rad=math.radians(2), lag_sec=.2)
    m.command('left', 0., np.zeros(6))
    assert m.measure('left', 0., np.full(6, math.radians(1.9))) is None
    off = np.zeros(6)
    off[1] = math.radians(3)
    assert m.measure('left', 0., off) is None          # starts the hold timer
    assert m.measure('left', .03, np.zeros(6)) is None  # transient: timer resets
    assert m.measure('left', .04, off) is None
    assert 'left_J2' in m.measure('left', .04 + g.DEVIATION_HOLD_SEC + 1e-6, off)
    # Moving commands widen the tolerance by lag * |v_cmd|.
    m = g.TrackingMonitor(tolerance_rad=math.radians(2), lag_sec=.2)
    for i in range(51):
        m.command('left', i * .002, np.full(6, i * .002 * 1.0))  # 1 rad/s
    lagging = np.full(6, .1 - .1 * .09)                      # ~90 ms behind
    assert m.measure('left', .1, lagging) is None
    assert m.measure('left', .2, lagging) is None


# ----- node state machine -------------------------------------------------------

class SimClock:
    """Replaces the node's time module so every tick advances exactly one 2 ms period."""
    def __init__(self):
        self.ns = 1_000 * 10**9

    def monotonic_ns(self):
        return self.ns

    def monotonic(self):
        return self.ns * 1e-9

    def advance(self):
        self.ns += 2_000_000


@pytest.fixture
def clock(monkeypatch):
    sim = SimClock()
    monkeypatch.setattr(node_module, 'time', sim)
    return sim


@pytest.fixture
def make_node(description, clock):
    rclpy.init(domain_id=DOMAIN)
    created = []

    def create(method='quintic', **params):
        overrides = dict(active_arms=[SIDE], method=method, input_rate_hz=50.,
                         require_robot_status=True, require_limiter=True, **params)
        node = InterpolationNode(parameter_overrides=[Parameter(k, value=v) for k, v in overrides.items()])
        node.timer.cancel()
        node.sent = []
        node.arm_publishers[SIDE].publish = lambda m: node.sent.append(np.array(m.data))
        node.description(String(data=description))
        node.clock_sim = clock
        created.append(node)
        return node
    yield create
    for node in created:
        node.destroy_node()
    rclpy.shutdown()


def feed(node, q, *, status=True, limiter='ARMED', controller=True, **flags):
    node.feedback(SIDE, JointState(name=JOINT_NAMES[SIDE], position=list(q), velocity=[0.] * 6))
    node.gate.command_controller(SIDE, controller)
    if status:
        fields = dict(motion_possible=True, in_error=False, e_stopped=False, tp_enabled=False)
        fields.update(flags)
        node.gate.robot_status(SIDE, node.clock_sim.monotonic(), **fields)
    node.gate.limiter(limiter)


def run(node, q_measured=None, ticks=1, **kw):
    """Tick with perfect tracking (measured = last command) unless q_measured is given."""
    for _ in range(ticks):
        q = q_measured if q_measured is not None else (node.sent[-1] if node.sent else HOME)
        node.clock_sim.advance()
        feed(node, q, **kw)
        node.tick()


def target(node, q, velocities=None, accelerations=None, stamp=None):
    point = JointTrajectoryPoint(positions=list(q))
    if velocities is not None:
        point.velocities = list(velocities)
    if accelerations is not None:
        point.accelerations = list(accelerations)
    message = JointTrajectory(joint_names=JOINT_NAMES[SIDE], points=[point])
    if stamp is not None:
        message.header.stamp = stamp
    node.target(message)


HOME = np.array([0., .5, -.5, 0., 1., 0.])


def test_wait_until_all_inputs_ready(make_node):
    node = make_node()
    node.tick()
    assert node.state == 'WAIT'
    assert 'joint feedback stale' in node.published_state
    run(node, HOME, limiter='WAITING')
    assert node.state == 'WAIT' and 'collision limiter WAITING' in node.reasons
    run(node, HOME, tp_enabled=True)
    assert node.state == 'WAIT' and node.reasons == [f'{SIDE} tp_enabled']
    target(node, HOME + .1)
    assert not node.publishing()
    run(node, HOME)
    assert node.state == 'ACTIVE' and node.published_state == 'ACTIVE'


def test_gate_opens_only_after_command_controller_is_active(make_node):
    """Regression: after auto recovery the gate must not open before the controller can take commands."""
    node = make_node()
    run(node, HOME, controller=False)
    assert node.state == 'WAIT' and node.reasons == [f'{SIDE} forward_position_controller not active']
    run(node, HOME)
    assert node.state == 'ACTIVE'
    target(node, HOME + .1)
    run(node, ticks=5)
    count = len(node.sent)
    run(node, ticks=1, controller=False)
    assert node.state == 'WAIT' and len(node.sent) == count


def test_reason_b_stops_publishing_immediately(make_node):
    node = make_node()
    run(node, HOME)
    target(node, HOME + .2)
    run(node, ticks=20)
    assert node.publishing() and len(node.sent) == 20
    run(node, ticks=1, e_stopped=True)
    assert node.state == 'WAIT' and node.reasons == [f'{SIDE} e_stopped']
    assert not node.publishing() and len(node.sent) == 20


@pytest.mark.parametrize('method', ['quintic', 'ruckig', 'linear'])
def test_contact_stop_brings_the_reference_back_to_the_measured_joints(make_node, method):
    """The reference leads the arm by the servo lag; on STOP it must rest where the arm is, not ahead of it."""
    node = make_node(method)
    run(node, HOME)
    target(node, HOME + .3)
    run(node, ticks=40)
    lead = node.sent[-1] - node.sent[-11]                 # where the command was ~20 ms ago
    measured = node.sent[-11].copy()                      # the arm lags the command
    assert np.max(np.abs(lead)) > 1e-3
    count = len(node.sent)
    run(node, measured, ticks=1, contact_stop_mode=2)     # motion_possible still true
    assert node.state == 'STOPPING' and node.reasons == [f'{SIDE} contact stop STOP']
    run(node, measured, ticks=600, contact_stop_mode=2)
    assert node.state == 'WAIT' and len(node.sent) > count
    np.testing.assert_allclose(node.sent[-1], measured, atol=1e-9)
    # The retreat stays within the per-tick output step guard (no jump).
    steps = np.abs(np.diff(np.array(node.sent[count - 1:]), axis=0))
    assert steps.max() <= node.max_step.max() + 1e-12


def test_contact_stop_then_motion_possible_false_stops_publishing_at_once(make_node):
    node = make_node('ruckig')
    run(node, HOME)
    target(node, HOME + .3)
    run(node, ticks=40)
    measured = node.sent[-11].copy()
    run(node, measured, ticks=3, contact_stop_mode=2)
    assert node.state == 'STOPPING'
    count = len(node.sent)
    run(node, measured, ticks=1, contact_stop_mode=2, motion_possible=False)
    assert node.state == 'WAIT' and len(node.sent) == count
    run(node, measured, ticks=5, contact_stop_mode=4, motion_possible=False)
    assert len(node.sent) == count
    run(node, measured, contact_stop_mode=1)             # SAFE: re-initializes from measured joints
    assert node.state == 'ACTIVE'


@pytest.mark.parametrize('method', ['quintic', 'ruckig'])
def test_reason_a_stops_smoothly_then_waits(make_node, method):
    node = make_node(method)
    run(node, HOME)
    target(node, HOME + .5)
    run(node, ticks=60)
    assert node.state == 'ACTIVE'
    moving = np.max(np.abs(node.sent[-1] - node.sent[-2])) * 500
    assert moving > .1
    run(node, ticks=1, limiter='DEGRADED')
    assert node.state == 'STOPPING'
    target(node, HOME)  # rejected while stopping
    for _ in range(3000):
        if node.state == 'WAIT':
            break
        run(node, ticks=1, limiter='DEGRADED')
    assert node.state == 'WAIT' and node.reasons == ['collision limiter DEGRADED']
    q = np.array(node.sent)
    assert np.all(np.abs(q[-1] - HOME) < .5 - 1e-3), 'must stop before the old target'
    v = np.diff(q, axis=0) * 500
    a = np.diff(v, axis=0) * 500
    assert np.all(np.max(np.abs(a), axis=0) < 1.5 * np.array(MAX_ACCELERATION)), 'velocity must stay continuous'
    assert np.max(np.abs(v[-1])) < 1e-2, 'must end at rest'
    count = len(node.sent)
    run(node, ticks=5, limiter='DEGRADED')
    assert len(node.sent) == count


def test_reason_a_without_motion_waits_at_once(make_node):
    node = make_node('linear')
    run(node, HOME)
    run(node, HOME, limiter='DEGRADED')
    assert node.state == 'WAIT' and not node.sent


@pytest.mark.parametrize('method', ['quintic', 'ruckig', 'linear', 'cubic'])
def test_resume_starts_from_measured_position(make_node, method):
    """Regression for P2: after WAIT the robot may have been moved; never jump back."""
    node = make_node(method)
    run(node, HOME)
    target(node, HOME + .05)
    run(node, ticks=200)
    run(node, ticks=1, e_stopped=True)
    assert node.state == 'WAIT'
    moved = HOME + np.array([.3, -.2, .1, 0, 0, 0])  # e.g. hand-guided during the stop
    run(node, moved)
    assert node.state == 'ACTIVE'
    count = len(node.sent)
    target(node, moved + .001)
    run(node, moved, ticks=1)
    first = node.sent[count]
    assert np.max(np.abs(first - moved)) < 2e-3
    assert np.max(np.abs(first - (HOME + .05))) > .05


def test_tracking_fault_exits(make_node):
    node = make_node()
    run(node, HOME)
    target(node, HOME + .3)
    for _ in range(2000):
        run(node, HOME)  # arm does not follow
        if node.state == 'FAULT':
            break
    assert node.state == 'FAULT' and node.exit_code == 1
    assert 'tracking error' in node.reasons[0]
    count = len(node.sent)
    run(node, HOME, ticks=5)
    assert len(node.sent) == count


def test_out_of_limit_target_rejected(make_node):
    node = make_node()
    run(node, HOME)
    lower, upper = node.gate.limits[SIDE]
    bad = HOME.copy()
    bad[0] = upper[0] - g.LIMIT_MARGIN_RAD / 2
    target(node, bad)
    assert not node.publishing()
    good = HOME.copy()
    good[0] = upper[0] - 2 * g.LIMIT_MARGIN_RAD
    target(node, good)
    assert node.publishing()


def test_target_in_motion_is_rejected_when_its_brake_would_cross_a_limit(make_node):
    node = make_node('ruckig')
    run(node, HOME)
    lower, upper = node.gate.limits[SIDE]
    near = HOME.copy()
    near[0] = upper[0] - 3 * g.LIMIT_MARGIN_RAD             # the position alone is allowed
    toward, away = np.zeros(6), np.zeros(6)
    toward[0], away[0] = 1., -1.                            # 1 rad/s brakes over ~0.1 rad
    target(node, near, toward)
    assert not node.publishing()
    target(node, near, away)
    assert node.publishing()


def test_target_in_motion_brakes_after_the_timeout(make_node):
    node = make_node('ruckig')
    run(node, HOME)
    speed, v = .2, np.zeros(6)
    v[0] = speed
    goal = HOME.copy()
    for k in range(25):                                     # 0.5 s ramp at 50 Hz, then the sender stops
        goal = HOME.copy()
        goal[0] += speed * k * .02
        target(node, goal, v, np.zeros(6))
        run(node, ticks=10)
    run(node, ticks=int(node.ruckig_target_timeout / .002) + 300)
    q = np.array(node.sent)
    stopped = q[-300 - int(node.ruckig_target_timeout / .002):, 0]
    assert q[-1][0] > goal[0]                               # passed the last target, did not come back
    assert np.all(np.diff(stopped) >= -1e-12)
    np.testing.assert_allclose(q[-1], q[-2], atol=1e-12)    # at rest
    assert node.state == 'ACTIVE'


def test_stamped_targets_are_timed_from_the_stamp_and_stale_ones_rejected(make_node):
    node = make_node('ruckig')
    run(node, HOME)
    goal = HOME.copy()
    goal[0] += 1e-6
    clock = node.get_clock()

    def stamp(age):
        return (clock.now() - rclpy.duration.Duration(nanoseconds=int(age * 1e9))).to_msg()
    target(node, goal, stamp=stamp(.5))                     # older than the timeout
    target(node, goal, stamp=stamp(-.2))                    # sender clock ahead
    assert not node.publishing()
    target(node, goal, stamp=stamp(0.))
    assert node.publishing()
    # Due at stamp + 1/input_rate + allowance = 24 ms; a tiny move would otherwise take ~2 ms.
    ticks = 0
    while not (node.planner.finished() and node.sent and np.allclose(node.sent[-1], goal, atol=1e-12)):
        run(node, ticks=1)
        ticks += 1
        assert ticks < 100
    assert ticks * .002 == pytest.approx(1 / 50 + node.ruckig_latency_allowance, abs=.0041)


def test_output_step_is_limited(make_node):
    node = make_node()
    run(node, HOME)
    target(node, HOME + .01)
    run(node, ticks=1)
    jump = node.sent[-1] + 1.0
    node.planner.step = lambda timestamp=None: {SIDE: jump.copy()}
    before = node.sent[-1].copy()
    run(node, before, ticks=1)
    np.testing.assert_allclose(np.abs(node.sent[-1] - before), node.max_step, rtol=1e-12)


def test_contact_retreat_from_a_slow_probe_finishes_before_the_controller_drops_motion(make_node):
    """Hardware case: 5 mm/s probe (~0.0083 rad/s at J2), command ~90 ms ahead of the arm; the controller
    drops motion_possible ~110 ms after STOP, so the retreat (default limits) must be done by then."""
    node = make_node('ruckig')
    run(node, HOME)
    speed = .0083
    q = HOME.copy()
    for k in range(100):                                  # 2 s of a slow waypoint stream at 50 Hz
        q = q + np.array([0., speed * .02, 0., 0., 0., 0.])
        target(node, q)
        run(node, ticks=10)
    measured = node.sent[-45].copy()                      # the arm 90 ms behind the command
    run(node, measured, ticks=1, contact_stop_mode=2)
    assert node.state == 'STOPPING'
    ticks = 1
    while node.state == 'STOPPING' and ticks < 200:
        run(node, measured, ticks=1, contact_stop_mode=2)
        ticks += 1
    assert node.state == 'WAIT' and ticks * .002 < .11
    np.testing.assert_allclose(node.sent[-1], measured, atol=1e-9)
