"""Resample joint targets at 500 Hz behind a motion gate.

States (published on /crx5ia/interpolation/state, transient local):

- WAIT: nothing is published and targets are rejected. Opens when every gate
  input is ready (see interpolation/gate.py).
- ACTIVE: targets are accepted. The first target after WAIT starts from the
  measured joint positions, so the robot never returns to an old target.
- STOPPING: a software input failed (reason A). The reference decelerates to
  rest at its current position, then the node returns to WAIT.
- FAULT: tracking error exceeded its tolerance. The process exits non-zero and
  the launch shuts down.

A controller-side failure (reason B: e-stop, alarm, pendant enabled, lost
motion control, forward_position_controller not active) drops to WAIT at once,
because the hardware no longer follows.
"""
from collections import deque
from functools import partial
import gc
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from lifecycle_msgs.msg import State
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory

from dual_crx_control.interpolation.gate import (
    ACTIVE, CONTACT, CONTROLLER, DEFAULT_TOLERANCE_DEG, DEFAULT_TOLERANCE_LAG_SEC, FAULT,
    STEP_FACTOR, STOPPING, WAIT, MotionGate, TrackingMonitor, check_stopping_limits,
    check_target_limits, clamp_step, parse_joint_limits)
from dual_crx_control.interpolation.trajectory import JointSegment, OUTPUT_RATE_HZ, validate_rate
from dual_crx_control.robot.joint_config import (
    INTERPOLATED_COMMANDS_TOPIC, INTERPOLATION_STATE_TOPIC, JOINT_NAMES, JOINT_TARGETS_TOPIC,
    LIMITER_STATE_TOPIC, ROBOT_DESCRIPTION_TOPIC, SIDES, arm_topic, declare_active_arms)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
DEFAULT_LATENCY_ALLOWANCE_SEC = .004
MAX_STAMP_AHEAD_SEC = .05
LATCHED_RELIABLE = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)


def joint_target_state(message):
    """Validate and order a one-point JointTrajectory target (limits are checked separately).

    Returns ({side: q}, {side: v} or None, {side: a} or None) for one complete arm or
    both arms. Velocities and accelerations are optional (empty arrays); accelerations
    require velocities. Effort is not supported. time_from_start is not used; the
    caller reads header.stamp (see InterpolationNode.target_due()).
    """
    names = list(message.joint_names)
    if len(message.points) != 1:
        raise ValueError(f'expected exactly one trajectory point, got {len(message.points)}')
    point = message.points[0]
    if len(names) not in (6, 12) or len(set(names)) != len(names):
        raise ValueError('expected 6 or 12 unique joint names')
    arms = tuple(s for s in SIDES if set(JOINT_NAMES[s]).issubset(names))
    if set(names) != {n for s in arms for n in JOINT_NAMES[s]}:
        raise ValueError('target must contain complete left and/or right J1..J6')
    if len(point.effort):
        raise ValueError('target effort is not supported')

    def ordered(values, label):
        if len(values) != len(names):
            raise ValueError(f'target {label} must match the joint names')
        values = np.asarray(values, dtype=float)
        if not np.isfinite(values).all():
            raise ValueError(f'target {label} must be finite')
        by_name = dict(zip(names, values))
        return {s: np.array([by_name[n] for n in JOINT_NAMES[s]]) for s in arms}

    positions = ordered(point.positions, 'positions')
    velocities = ordered(point.velocities, 'velocities') if len(point.velocities) else None
    accelerations = ordered(point.accelerations, 'accelerations') if len(point.accelerations) else None
    if accelerations is not None and velocities is None:
        raise ValueError('target accelerations require target velocities')
    return positions, velocities, accelerations


class InterpolationNode(Node):
    def __init__(self, **kwargs):
        super().__init__('joint_interpolation', **kwargs)
        read_only = ParameterDescriptor(read_only=True)
        self.active_arms = declare_active_arms(self)
        self.input_rate = validate_rate(self.declare_parameter('input_rate_hz', 50.0, read_only).value)
        self.method = self.declare_parameter('method', 'quintic', read_only).value
        if self.method not in ('linear', 'cubic', 'ruckig', 'quintic'):
            raise ValueError('method must be linear, cubic, ruckig or quintic')
        if self.method == 'ruckig':
            # A target in motion (velocity/acceleration given) without a successor
            # within this time brakes to rest. Three periods tolerate one lost target.
            self.ruckig_target_timeout = self.declare_parameter(
                'ruckig_target_timeout', 3.0 / self.input_rate, read_only).value
            if not math.isfinite(self.ruckig_target_timeout) or self.ruckig_target_timeout <= 0:
                raise ValueError('ruckig_target_timeout must be positive')
            # A stamped target is due at header.stamp + 1/input_rate_hz + this allowance
            # (transport latency plus up to one 2 ms output tick before it is planned).
            self.ruckig_latency_allowance = self.declare_parameter(
                'ruckig_latency_allowance', DEFAULT_LATENCY_ALLOWANCE_SEC, read_only).value
            if not math.isfinite(self.ruckig_latency_allowance) or self.ruckig_latency_allowance < 0:
                raise ValueError('ruckig_latency_allowance must be finite and non-negative')
        # Fail closed by default; the launch files pass explicit values.
        require_status = self.declare_parameter('require_robot_status', True, read_only).value
        require_limiter = self.declare_parameter('require_limiter', True, read_only).value
        require_controller = self.declare_parameter('require_controller', True, read_only).value
        tolerance = self.declare_parameter('tracking_tolerance_deg', DEFAULT_TOLERANCE_DEG, read_only).value
        from dual_crx_control.interpolation.ruckig import (
            DEFAULT_ACCELERATION_LIMIT_FRACTION, DEFAULT_JERK_LIMIT_FRACTION, planning_limits)
        self.acceleration_fraction = float(self.declare_parameter(
            'acceleration_limit_fraction', DEFAULT_ACCELERATION_LIMIT_FRACTION, read_only).value)
        self.jerk_fraction = float(self.declare_parameter(
            'jerk_limit_fraction', DEFAULT_JERK_LIMIT_FRACTION, read_only).value)
        self.limits = planning_limits(self.acceleration_fraction, self.jerk_fraction)
        fractions = (f'acceleration {self.acceleration_fraction:.3g}, jerk {self.jerk_fraction:.3g} '
                     'of controller J519 limits')
        lag = self.declare_parameter('tracking_lag_sec', DEFAULT_TOLERANCE_LAG_SEC, read_only).value

        max_velocity, max_acceleration, max_jerk = self.limits
        self.max_step = np.asarray(max_velocity) / OUTPUT_RATE_HZ * STEP_FACTOR
        self.gate = MotionGate(self.active_arms, require_status=require_status, require_limiter=require_limiter,
                               require_controller=require_controller)
        self.monitor = TrackingMonitor(tolerance_rad=math.radians(tolerance), lag_sec=lag)
        self.positions, self.velocities = {}, {}
        self.state, self.reasons, self.published_state = WAIT, ['starting'], None
        self.exit_code = None
        self.reset_motion()
        log = self.get_logger()
        if self.method == 'ruckig':
            log.info(f'Ruckig at {OUTPUT_RATE_HZ:g} Hz; each target state (q, optional v, a) is due '
                     f'at header.stamp + {1/self.input_rate + self.ruckig_latency_allowance:g} s '
                     f'(unstamped: {1/self.input_rate:g} s after it is received; a target in motion is '
                     f'joined on its trajectory); a target '
                     f'in motion brakes to rest after {self.ruckig_target_timeout:g} s without a successor; '
                     f'max velocity={max_velocity} rad/s; max acceleration={max_acceleration} rad/s²; '
                     f'max jerk={max_jerk} rad/s³ ({fractions})')
        elif self.method == 'quintic':
            log.info(f'Quintic at {OUTPUT_RATE_HZ:g} Hz; nominal horizon={1/self.input_rate:g} s; '
                     'zero terminal velocity/acceleration; horizon extends to satisfy '
                     f'max acceleration={max_acceleration} rad/s², max jerk={max_jerk} rad/s³ '
                     f'({fractions})')
        log.info(f'Motion gate: robot_status={"required" if require_status else "not required"}, '
                 f'collision limiter={"required" if require_limiter else "not required"}, '
                 f'forward_position_controller={"required" if require_controller else "not required"}; '
                 f'tracking fault above {tolerance:g} deg + {lag:g} s x |v_cmd| for '
                 f'{1000 * self.monitor.hold:.0f} ms')

        self.arm_publishers = {}
        for side in self.active_arms:
            self.arm_publishers[side] = self.create_publisher(
                Float64MultiArray, arm_topic(side, 'forward_position_controller/commands'), 1)
            self.create_subscription(JointState, arm_topic(side, 'joint_states'),
                                     partial(self.feedback, side), qos_profile_sensor_data)
            if require_controller:
                from controller_manager_msgs.msg import ControllerManagerActivity
                self.create_subscription(ControllerManagerActivity, arm_topic(side, 'controller_manager/activity'),
                                         partial(self.activity, side), LATCHED_RELIABLE)
            if require_status:
                from fanuc_msgs.msg import RobotStatus
                self.create_subscription(RobotStatus, arm_topic(side, 'fanuc_gpio_controller/robot_status'),
                                         partial(self.robot_status, side), 1)
        if require_limiter:
            self.create_subscription(String, LIMITER_STATE_TOPIC, lambda m: self.gate.limiter(m.data), LATCHED)
        self.create_subscription(String, ROBOT_DESCRIPTION_TOPIC, self.description, LATCHED)
        self.state_pub = self.create_publisher(String, INTERPOLATION_STATE_TOPIC, LATCHED)
        self.command_pub = self.create_publisher(JointState, INTERPOLATED_COMMANDS_TOPIC, 10)
        self.create_subscription(JointTrajectory, JOINT_TARGETS_TOPIC, self.target, 1)
        self.publish_state()
        self.timer = self.create_timer(1 / OUTPUT_RATE_HZ, self.tick,
                                      clock=Clock(clock_type=ClockType.STEADY_TIME))

    # ----- planner state -------------------------------------------------
    def make_planner(self):
        max_velocity, max_acceleration, max_jerk = self.limits
        if self.method == 'ruckig':
            from dual_crx_control.interpolation.ruckig import RuckigInterpolation
            return RuckigInterpolation(
                1 / OUTPUT_RATE_HZ, target_timeout=self.ruckig_target_timeout,
                minimum_duration=1 / self.input_rate, limits=self.limits)
        if self.method == 'quintic':
            from dual_crx_control.interpolation.quintic import QuinticInterpolation
            return QuinticInterpolation(
                1 / OUTPUT_RATE_HZ, input_period=1 / self.input_rate, max_velocity=max_velocity,
                max_acceleration=max_acceleration, max_jerk=max_jerk)
        return None

    def reset_motion(self):
        """Drop every reference state; the next target starts from measured positions."""
        self.planner = self.make_planner()
        self.segments, self.last_q, self.last_publish = {}, {}, {}
        self.history = {s: deque(maxlen=5) for s in self.active_arms}
        self.monitor.reset()
        self.retreating = False

    def publishing(self):
        return bool(self.segments) or (self.planner is not None and bool(self.planner.active))

    # ----- inputs --------------------------------------------------------
    def description(self, msg):
        try:
            limits = {side: parse_joint_limits(msg.data, side) for side in self.active_arms}
        except (ValueError, SyntaxError) as exc:
            self.gate.limits = {}
            self.get_logger().error(f'robot_description rejected: {exc}')
            return
        self.gate.limits = limits

    def activity(self, side, msg):
        self.gate.command_controller(side, any(
            c.name == 'forward_position_controller' and c.state.id == State.PRIMARY_STATE_ACTIVE
            for c in msg.controllers))

    def robot_status(self, side, msg):
        self.gate.robot_status(side, time.monotonic(), motion_possible=msg.motion_possible,
                               in_error=msg.in_error, e_stopped=msg.e_stopped, tp_enabled=msg.tp_enabled,
                               contact_stop_mode=msg.contact_stop_mode)

    def feedback(self, side, msg):
        if (len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name)
                or not set(JOINT_NAMES[side]).issubset(msg.name)):
            return
        values = dict(zip(msg.name, msg.position))
        q = np.array([values[n] for n in JOINT_NAMES[side]])
        if not np.isfinite(q).all():
            return
        now = time.monotonic()
        self.positions[side] = q
        velocity = dict(zip(msg.name, msg.velocity))
        if len(msg.velocity) == len(msg.name) and np.isfinite(msg.velocity).all():
            self.velocities[side] = np.array([velocity[n] for n in JOINT_NAMES[side]])
        else:
            self.velocities[side] = np.zeros(6)
        self.gate.feedback(side, now)
        if self.state == ACTIVE:
            fault = self.monitor.measure(side, now, q)
            if fault:
                self.fault(fault)

    def target(self, msg):
        try:
            if self.state != ACTIVE:
                raise ValueError(f'interpolator is {self.state} ({"; ".join(self.reasons)})')
            commands, velocities, accelerations = joint_target_state(msg)
            if not set(commands).issubset(self.active_arms):
                raise ValueError('target includes an inactive arm')
            check_target_limits(commands, self.gate.limits)
            self.accept(commands, velocities, accelerations, stamp=msg.header.stamp)
        except (ValueError, TypeError) as exc:
            self.get_logger().warning(f'Joint target rejected: {exc}', throttle_duration_sec=2.)

    def target_due(self, stamp, now):
        """Monotonic time at which a stamped Ruckig target is due; None when unstamped.

        Raises ValueError for a stamp older than the target timeout (stale) or more than
        MAX_STAMP_AHEAD_SEC in the future (sender clock differs from this machine's).
        """
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if stamp_ns == 0:
            return None
        age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        if not -MAX_STAMP_AHEAD_SEC <= age <= self.ruckig_target_timeout:
            raise ValueError(f'target header.stamp is {age * 1e3:+.0f} ms old; allowed '
                             f'{-MAX_STAMP_AHEAD_SEC * 1e3:.0f}..{self.ruckig_target_timeout * 1e3:.0f} ms '
                             '(stale target or sender clock differs from this machine)')
        return now - age + 1 / self.input_rate + self.ruckig_latency_allowance

    def accept(self, commands, target_velocities=None, target_accelerations=None, stamp=None):
        """Plan to the targets. Only Ruckig uses target velocities/accelerations and the stamp."""
        if self.method == 'ruckig':
            now = time.monotonic()
            due = None if stamp is None else self.target_due(stamp, now)
            prepared = self.planner.prepare(commands, target_velocities, target_accelerations)
            check_stopping_limits({side: self.planner.stopping_envelope(q, v, a)
                                   for side, (q, v, a, _) in prepared.items() if np.any(v) or np.any(a)},
                                  self.gate.limits)
            self.planner.target(commands, self.positions, self.velocities, timestamp=now,
                                target_velocities=target_velocities, target_accelerations=target_accelerations,
                                due=due)
            clipped = [f'{side}_J{j + 1} v {gv:.4g}->{v:.4g} a {ga:.4g}->{a:.4g}'
                       for side, (*_, notes) in prepared.items() for j, gv, v, ga, a in notes]
            if clipped:
                self.get_logger().warning(
                    'Target velocity/acceleration outside the limits, projected (rad/s, rad/s²): '
                    + '; '.join(clipped), throttle_duration_sec=2.)
            return
        if self.planner is not None:
            self.planner.target(commands, self.positions, self.velocities, timestamp=time.monotonic())
            return
        now = time.monotonic()
        segments = {}
        for side, q in commands.items():
            segments[side] = JointSegment(
                self.last_publish.get(side, now), now + 1/self.input_rate,
                self.last_q.get(side, self.positions[side]), q,
                method=self.method, history=list(self.history[side]))
        # Commit the complete pair together after validating both arrays.
        self.segments.update(segments)

    # ----- state machine -------------------------------------------------
    def set_state(self, state, reasons):
        self.state, self.reasons = state, list(reasons)
        self.publish_state()

    def publish_state(self):
        text = self.state + (f': {"; ".join(self.reasons)}' if self.reasons else '')
        if text == self.published_state:
            return
        self.published_state = text
        self.state_pub.publish(String(data=text))
        # rclpy forbids different severities from one call site, so keep three calls.
        if self.state == ACTIVE:
            self.get_logger().info(f'Interpolation {text}')
        elif self.state == FAULT:
            self.get_logger().error(f'Interpolation {text}')
        else:
            self.get_logger().warning(f'Interpolation {text}')

    def fault(self, text):
        self.reset_motion()
        self.set_state(FAULT, [text])
        self.exit_code = 1

    def begin_stop(self, reasons):
        try:
            if self.planner is not None:
                self.planner.stop()
            else:
                now = time.monotonic()
                self.segments = {s: JointSegment(now - 1e-3, now, q, q) for s, q in self.last_q.items()}
        except ValueError as exc:
            self.reset_motion()
            self.set_state(WAIT, reasons + [f'smooth stop failed: {exc}'])
            return
        self.set_state(STOPPING, reasons)

    def stop_finished(self, now):
        if self.planner is not None:
            return self.planner.finished()
        # Linear/cubic: a smooth stop holds at once; a contact retreat runs its segment out
        # (one extra output period so its end sample is published).
        return not self.retreating or all(now >= seg.end_time + 1 / OUTPUT_RATE_HZ
                                          for seg in self.segments.values())

    def begin_retreat(self, reasons):
        """Contact stop: bring the reference to rest at the measured joints instead of the last reference."""
        measured = {s: self.positions[s].copy() for s in self.active_arms if s in self.positions}
        try:
            if self.planner is not None:
                self.planner.hold_at(measured)
            else:
                now = time.monotonic()
                self.segments = {s: JointSegment(now - 1e-3, now + 1 / self.input_rate, q, measured.get(s, q))
                                 for s, q in self.last_q.items()}
        except ValueError as exc:
            self.reset_motion()
            self.set_state(WAIT, reasons + [f'contact retreat failed: {exc}'])
            return
        self.retreating = True
        self.set_state(STOPPING, reasons)

    def tick(self):
        if self.state == FAULT:
            return
        now_ns = time.monotonic_ns()
        now = now_ns * 1e-9
        kind, reasons = self.gate.evaluate(now)
        if self.state == WAIT:
            if kind is None:
                self.reset_motion()
                self.set_state(ACTIVE, [])
            else:
                self.set_state(WAIT, reasons)
            return
        if kind == CONTROLLER:
            # The hardware no longer follows commands: stop publishing immediately.
            self.reset_motion()
            self.set_state(WAIT, reasons)
            return
        if kind == CONTACT and not self.retreating and self.state in (ACTIVE, STOPPING):
            if not self.publishing():
                self.reset_motion()
                self.set_state(WAIT, reasons)
                return
            self.begin_retreat(reasons)
            if self.state != STOPPING:
                return
        elif self.state == ACTIVE and kind is not None:
            if not self.publishing():
                self.reset_motion()
                self.set_state(WAIT, reasons)
                return
            self.begin_stop(reasons)
            if self.state != STOPPING:
                return
        if self.state == STOPPING and self.stop_finished(now):
            self.reset_motion()
            self.set_state(WAIT, self.reasons)
            return
        self.publish_step(now, now_ns)

    def report_reference(self, now):
        """Warn when the Ruckig reference falls behind its clock or off the targets' trajectory."""
        from dual_crx_control.interpolation.ruckig import LATE_JOIN_WARN_SEC, MAX_CATCH_UP_SEC
        if self.planner.stall:
            self.get_logger().warning(
                f'Output tick {1e3 * (self.planner.stall + 1 / OUTPUT_RATE_HZ):.1f} ms after the previous '
                f'one (more than {1e3 * MAX_CATCH_UP_SEC:g} ms): the reference advanced one step and now '
                f'lags its targets by {1e3 * self.planner.stall:.1f} ms', throttle_duration_sec=2.)
        for side, seconds in self.planner.lagging(now).items():
            self.get_logger().warning(
                f'{side}: every q+v+a target for {seconds:.1f} s (> {LATE_JOIN_WARN_SEC:g} s) was joined late; '
                'the reference is off the targets\' trajectory. The targets need more than the jerk or '
                'acceleration limit, or the stream lost targets while using most of the jerk limit '
                '(issue #10). Lower the targets\' jerk or check the target stream.', throttle_duration_sec=2.)

    def publish_step(self, now, now_ns):
        if not self.publishing():
            return
        if self.planner is not None:
            try:
                commands = self.planner.step(timestamp=now)
            except RuntimeError as exc:
                self.get_logger().error(f'{exc}; holding last published positions.', throttle_duration_sec=2.)
                commands = {s: q.copy() for s, q in self.last_q.items()}
                if not commands:
                    return
        else:
            commands = {s: segment.sample(now) for s, segment in self.segments.items()}
        if any(not np.isfinite(q).all() for q in commands.values()):
            self.get_logger().warning('Nonfinite interpolation sample rejected.', throttle_duration_sec=2.)
            return
        if self.method == 'ruckig':
            self.report_reference(now)
        report = JointState()
        for side in self.active_arms:
            if side not in commands:
                continue
            q, clamped = clamp_step(self.last_q.get(side), commands[side], self.max_step)
            if clamped:
                self.get_logger().warning(
                    f'{side}: output step limited to {STEP_FACTOR:g} x max velocity x period '
                    '(timer delay?)', throttle_duration_sec=2.)
            self.arm_publishers[side].publish(Float64MultiArray(data=q.tolist()))
            self.last_q[side], self.last_publish[side] = q, now
            self.history[side].append((now, q.copy()))
            self.monitor.command(side, now, q)
            report.name.extend(JOINT_NAMES[side])
            report.position.extend(q.tolist())
        report.header.stamp.sec, report.header.stamp.nanosec = divmod(now_ns, 10**9)
        self.command_pub.publish(report)


def main():
    rclpy.init()
    node = None
    frozen = False
    code = 0
    try:
        node = InterpolationNode()
        # Freezing affects the whole interpreter. Only the standalone process owns it.
        if node.declare_parameter('gc_freeze', True, ParameterDescriptor(read_only=True)).value:
            gc.freeze()
            frozen = True
            node.get_logger().info('GC freeze enabled for existing objects')
        # A signal can invalidate the context before rclpy resets its global
        # executor, leaving the last pending task holding a reference to the node.
        with SingleThreadedExecutor() as executor:
            try:
                while rclpy.ok() and node.exit_code is None:
                    rclpy.spin_once(node, executor=executor, timeout_sec=0.1)
            except rclpy_implementation.RCLError:
                # SIGTERM can invalidate the context while spin builds its wait set.
                if rclpy.ok():
                    raise
        code = node.exit_code or 0
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if frozen:
            gc.unfreeze()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)
