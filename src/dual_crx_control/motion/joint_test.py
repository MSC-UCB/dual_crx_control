"""Shared base for joint test trajectories (joint_sine.py, joint_step.py).

A test starts from the measured joints of the selected arms, moves one joint by
a profile offset (see motion/profiles.py) and records everything needed to judge
the run into runs/<time>_<label>/:

    run.json      settings, start pose, interpolator limits, how the run ended
    joints.csv    target / interpolated / feedback joints (JointRecording)
    wrench.csv    force/torque of both arms (the force limiter stops both)
    events.csv    limiter and interpolator state changes, controller alarms, script events
    summary.json  metrics and verdict            (analysis/report.py)
    report.html   self-contained visual report  (analysis/report.py)

Ctrl+C: tests that support it ramp smoothly back to the start on the first Ctrl+C
and stop sending immediately on the second. Others stop sending at once; the
interpolator then holds its last target. A closed motion gate or stale feedback
always stops sending at once.
"""

import csv
from datetime import datetime
from functools import partial
import json
import math
import signal
import time

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from dual_crx_control.analysis.latency_recording import LatencyRecording
from dual_crx_control.analysis.motion_recording import JointRecording
from dual_crx_control.interpolation.client import JointTargetClient
from dual_crx_control.robot.joint_config import (
    INTERPOLATED_COMMANDS_TOPIC, INTERPOLATION_STATE_TOPIC, LIMITER_STATE_TOPIC, SIDES,
    TOPIC_NAMESPACE, arm_topic, ordered_feedback)

INTERPOLATION_NODE = f'{TOPIC_NAMESPACE}/joint_interpolation'
LIMITER_NODE = f'{TOPIC_NAMESPACE}/collision_force_limiter'
INTERPOLATION_PARAMETERS = ('method', 'input_rate_hz', 'ruckig_target_timeout',
                            'acceleration_limit_fraction', 'jerk_limit_fraction', 'gc_freeze')
ARM_NAMES = {'left': '左臂', 'right': '右臂'}


def add_common_arguments(parser):
    parser.add_argument('--arms', nargs='+', choices=SIDES, default=list(SIDES))
    parser.add_argument('--joint', type=int, choices=range(1, 7), default=1)
    parser.add_argument('--joints', type=int, nargs='+', choices=range(1, 7), default=None,
                        help='Move several joints in phase (overrides --joint), e.g. --joints 1 2 3 4 5 6')
    parser.add_argument('--rate', type=float, default=50., help='Target Hz; match launch input_rate_hz')
    parser.add_argument('--initial-hold', type=float, default=1., help='Hold current joints before motion [s]')
    parser.add_argument('--final-hold', type=float, default=.5, help='Hold the start pose after motion [s]')
    parser.add_argument('--state-timeout', type=float, default=1., help='Maximum feedback age [s]')
    parser.add_argument('--ready-timeout', type=float, default=10., help='Initial discovery timeout [s]')
    parser.add_argument('--output-dir', default=None,
                        help='Parent directory for the run folder (default: runs/ in the package)')
    parser.add_argument('--no-report', dest='report', action='store_false',
                        help='Skip summary.json / report.html')
    parser.add_argument('--yes', action='store_true', help='Skip the interactive start confirmation')


def check_common_arguments(parser, args):
    if len(set(args.arms)) != len(args.arms):
        parser.error('--arms must contain distinct arms')
    if args.joints is None:
        args.joints = [args.joint]
    elif len(set(args.joints)) != len(args.joints):
        parser.error('--joints must contain distinct joints')
    else:
        args.joints = sorted(args.joints)
        args.joint = args.joints[0]
    if not math.isfinite(args.rate) or not 0 < args.rate <= 500:
        parser.error('--rate must be finite and in (0, 500]')
    for name in ('state_timeout', 'ready_timeout'):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            parser.error(f'--{name.replace("_", "-")} must be finite and positive')
    for name in ('initial_hold', 'final_hold'):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) < 0:
            parser.error(f'--{name.replace("_", "-")} must be finite and nonnegative')


def arms_label(arms):
    return '双臂' if len(arms) == 2 else ARM_NAMES[arms[0]]


def joints_label(joints):
    joints = list(joints)
    if joints == list(range(1, 7)):
        return 'J1–J6'
    return '+'.join(f'J{j}' for j in joints)


def query_parameters(node, target, names, timeout=1.):
    """Read parameters of another node; None for each value that is unavailable."""
    from rcl_interfaces.srv import GetParameters
    client = node.create_client(GetParameters, f'{target}/get_parameters')
    values = dict.fromkeys(names)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            return values
        future = client.call_async(GetParameters.Request(names=list(names)))
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if future.done() and future.result() is not None:
            for name, value in zip(names, future.result().values):
                values[name] = {1: value.bool_value, 2: value.integer_value, 3: value.double_value,
                                4: value.string_value}.get(value.type)
    finally:
        node.destroy_client(client)
    return values


# fanuc_msgs/RobotStatus.contact_stop_mode (docs/hardware/fanuc_controller_status.md)
CONTACT_STOP_MODES = {0: 'NONE', 1: 'SAFE', 2: 'STOP', 3: 'DSBL', 4: 'ESCP'}


class RunMonitor:
    """Write wrench.csv and events.csv on the recording's clock (time_s since it started)."""

    def __init__(self, node, recording):
        self.t0 = recording.started_at
        self.wrench_stream = (recording.output / 'wrench.csv').open('w', newline='')
        self.events_stream = (recording.output / 'events.csv').open('w', newline='')
        self.wrench = csv.writer(self.wrench_stream)
        self.events = csv.writer(self.events_stream)
        self.wrench.writerow(['time_s', 'arm', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz'])
        self.events.writerow(['time_s', 'source', 'value'])
        self.last = {}
        from geometry_msgs.msg import WrenchStamped
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for side in SIDES:
            node.create_subscription(WrenchStamped, arm_topic(side, 'force_torque_sensor_broadcaster/wrench'),
                                     partial(self.on_wrench, side), qos_profile_sensor_data)
        try:
            from fanuc_msgs.msg import CollaborativeSpeedScaling, RobotStatus, RobotStatusExt
        except ImportError:
            CollaborativeSpeedScaling = RobotStatus = RobotStatusExt = None
        if RobotStatusExt is not None:
            for side in SIDES:
                node.create_subscription(RobotStatusExt, arm_topic(side, 'fanuc_gpio_controller/robot_status_ext'),
                                         partial(self.on_status_ext, side), qos_profile_sensor_data)
                node.create_subscription(RobotStatus, arm_topic(side, 'fanuc_gpio_controller/robot_status'),
                                         partial(self.on_status, side), qos_profile_sensor_data)
                # Stream Motion safety_scale: < 1 when the controller slows the robot
                # (collaborative speed limit while the contact stop is enabled).
                node.create_subscription(CollaborativeSpeedScaling,
                                         arm_topic(side, 'fanuc_gpio_controller/collaborative_speed_scaling'),
                                         partial(self.on_speed_scaling, side), qos_profile_sensor_data)
        node.create_subscription(String, LIMITER_STATE_TOPIC, partial(self.on_state, 'limiter'), latched)
        node.create_subscription(String, INTERPOLATION_STATE_TOPIC, partial(self.on_state, 'interpolation'), latched)

    def now(self):
        return time.monotonic() - self.t0

    def event(self, source, value):
        if not self.events_stream.closed:
            self.events.writerow([f'{self.now():.4f}', source, value])

    def changed(self, source, key, value):
        if self.last.get(source) != key:
            self.last[source] = key
            self.event(source, value)

    def on_wrench(self, side, message):
        f, t = message.wrench.force, message.wrench.torque
        values = (f.x, f.y, f.z, t.x, t.y, t.z)
        if not self.wrench_stream.closed and all(math.isfinite(v) for v in values):
            self.wrench.writerow([f'{self.now():.4f}', side, *(f'{v:.3f}' for v in values)])

    def on_status_ext(self, side, message):
        code = str(message.error_code).strip()
        self.changed(f'{side}/error_code', code, code)

    def on_status(self, side, message):
        mode = int(message.contact_stop_mode)
        self.changed(f'{side}/contact_stop', mode, CONTACT_STOP_MODES.get(mode, str(mode)))

    def on_speed_scaling(self, side, message):
        value = float(message.collaborative_speed_scaling)
        if math.isfinite(value):
            self.changed(f'{side}/speed_scaling', round(value, 2), f'{value:.2f}')

    def on_state(self, source, message):
        self.changed(source, message.data.split(':', 1)[0].strip(), message.data)

    def flush(self):
        for stream in (self.wrench_stream, self.events_stream):
            if not stream.closed:
                stream.flush()

    def close(self):
        for stream in (self.wrench_stream, self.events_stream):
            stream.close()


class JointTestNode(Node):
    """Subclasses set `label`, implement offset(t), motion_duration(), title() and settings()."""

    label = 'joint_test'
    supports_soft_stop = False
    soft_stop_time = 0.

    def __init__(self, args, **kwargs):
        super().__init__(self.label, **kwargs)
        self.args = args
        self.positions, self.received = {}, {}
        self.starts = None
        self.started_at = None
        self.stop_at = None
        self.motion_started = False
        self.motion_ended = False
        self.done = False
        self.failed = False
        self.outcome = 'not started'
        self.timer = None
        self.client = JointTargetClient(self, arms=args.arms)
        self.recording = JointRecording(args.output_dir, target_source='target', arms=args.arms, label=self.label)
        self.monitor = RunMonitor(self, self.recording)
        self.events = LatencyRecording() if getattr(args, 'latency_csv', None) else None
        self.interpolation = {}
        self.force_limit = None
        for side in args.arms:
            self.create_subscription(JointState, arm_topic(side, 'joint_states'),
                                     partial(self.feedback, side), qos_profile_sensor_data)
        self.create_subscription(JointState, INTERPOLATED_COMMANDS_TOPIC, self.command, 1000)
        self.create_timer(1., self.flush, clock=Clock(clock_type=ClockType.STEADY_TIME))

    # ----- subclass interface -----
    def offset(self, t):
        """Joint offset [rad] at t seconds after motion start."""
        raise NotImplementedError

    def motion_duration(self):
        """Seconds from motion start until the profile is back at 0 (inf: until stopped)."""
        raise NotImplementedError

    def commands_at(self, t, end):
        """Joint targets {arm: q} at motion time t; None after abort(). Default: start + offset on one joint."""
        offset = 0. if t >= end else self.offset(t)
        commands = {side: q.copy() for side, q in self.starts.items()}
        for q in commands.values():
            for joint in self.args.joints:
                q[joint - 1] += offset
        return commands

    def sent_derivatives(self):
        """Derivatives sent with each target: 0 positions only, 1 + velocity, 2 + acceleration."""
        return 0

    def offset_derivative(self, t, order):
        """Derivative `order` (1: rad/s, 2: rad/s²) of offset() at t; only used when sent."""
        raise NotImplementedError

    def title(self):
        return self.label

    def settings(self):
        """[(label, value)] shown in the report."""
        return []

    # ----- ROS I/O -----
    def flush(self):
        self.recording.flush()
        self.monitor.flush()

    def feedback(self, side, message):
        now = time.monotonic()
        try:
            joints = ordered_feedback(message, side)
            if not all(math.isfinite(q) for q in joints):
                raise ValueError('nonfinite feedback')
        except (KeyError, ValueError):
            self.received.pop(side, None)
            return
        self.positions[side], self.received[side] = joints, now
        self.recording.add(now, side, 'feedback', joints)
        if self.events:
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            self.events.add(side, 'feedback', joints, stamp=stamp, received_at=now)

    def command(self, message):
        now = time.monotonic()
        for side in self.args.arms:
            try:
                joints = ordered_feedback(message, side)
            except (KeyError, ValueError):
                continue
            if all(math.isfinite(q) for q in joints):
                self.recording.add(now, side, 'interpolated', joints)
                if self.events:
                    self.events.add(side, 'command', joints, received_at=now)

    def ready(self):
        now = time.monotonic()
        return self.client.available() and all(
            side in self.received and now - self.received[side] <= self.args.state_timeout
            for side in self.args.arms)

    def wait_ready(self):
        deadline = time.monotonic() + self.args.ready_timeout
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.05)
            if self.ready():
                return
            if time.monotonic() >= deadline:
                raise RuntimeError('Timed out waiting for fresh feedback and interpolation subscriber')
        raise RuntimeError('ROS shutdown while waiting for feedback')

    # ----- run -----
    def write_run_info(self):
        info = {
            'script': f'{self.label}.py', 'title': self.title(), 'arms': list(self.args.arms),
            'joint': self.args.joint, 'joints': list(self.args.joints), 'settings': self.settings(),
            'args': {k: v for k, v in vars(self.args).items() if isinstance(v, (int, float, str, bool, list, type(None)))},
            'started': datetime.now().isoformat(timespec='seconds'),
            'start_positions_rad': {s: list(q) for s, q in (self.starts or {}).items()},
            'interpolation': self.interpolation, 'force_limit_n': self.force_limit, 'outcome': self.outcome,
            'motion_start_s': None if self.started_at is None else
            self.started_at + self.args.initial_hold - self.recording.started_at,
        }
        (self.recording.output / 'run.json').write_text(json.dumps(info, ensure_ascii=False, indent=2) + '\n')

    def start(self):
        self.wait_ready()
        self.interpolation = query_parameters(self, INTERPOLATION_NODE, INTERPOLATION_PARAMETERS)
        self.force_limit = query_parameters(self, LIMITER_NODE, ('collision_force_threshold_n',))[
            'collision_force_threshold_n']
        self.get_logger().info(f'{self.title()} ({", ".join(f"{k} {v}" for k, v in self.settings())}); '
                               f'rate={self.args.rate:g} Hz; starts at measured joints.')
        if not self.args.yes:
            input(f'Press ENTER to start {self.label} on the selected arms...')
        self.received.clear()
        self.wait_ready()
        self.starts = {s: self.positions[s].copy() for s in self.args.arms}
        self.started_at = time.monotonic()
        self.outcome = 'running'
        self.write_run_info()
        self.monitor.event('script', 'started')
        self.timer = self.create_timer(1. / self.args.rate, self.tick,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))

    def elapsed_motion(self):
        return time.monotonic() - self.started_at - self.args.initial_hold

    def motion_end(self):
        end = self.motion_duration()
        if self.stop_at is not None:
            end = min(end, self.stop_at + self.soft_stop_time)
        return end

    def request_stop(self):
        """First Ctrl+C: ramp back to the start if supported, otherwise stop at once."""
        if not self.supports_soft_stop or self.started_at is None or self.done or self.failed:
            self.abort('Ctrl+C')
            return
        t = max(self.elapsed_motion(), 0.)
        self.stop_at = t
        self.monitor.event('script', f'stop requested (smooth stop over {self.soft_stop_time:g} s)')
        self.get_logger().info(f'Stopping smoothly over {self.soft_stop_time:g} s; Ctrl+C again stops at once.')

    def abort(self, reason):
        if self.timer is not None:
            self.timer.cancel()
        if not self.done and not self.failed:
            self.outcome = f'interrupted ({reason})'
            self.monitor.event('script', f'stopped sending: {reason}')
        self.done = True

    def tick(self):
        if not self.ready():
            self.failed = True
            self.timer.cancel()
            self.outcome = 'failed: stale feedback or motion gate closed'
            self.monitor.event('script', 'stopped sending: stale feedback or missing interpolation subscriber')
            self.get_logger().error('Stale feedback or missing interpolation subscriber; stopped sending targets.')
            return
        t = self.elapsed_motion()
        if t >= 0 and not self.motion_started:
            self.motion_started = True
            self.monitor.event('script', 'motion start')
        end = self.motion_end()
        if t >= end and not self.motion_ended:
            self.motion_ended = True
            self.monitor.event('script', 'motion end')
        complete = t >= end + self.args.final_hold
        commands = self.commands_at(t, end)
        if commands is None:
            return
        derivatives = []
        for order in range(1, self.sent_derivatives() + 1):
            value = self.offset_derivative(t, order) if t < end else 0.
            derivatives.append({side: np.zeros(6) for side in commands})
            for x in derivatives[-1].values():
                for joint in self.args.joints:
                    x[joint - 1] = value
        now = time.monotonic()
        if self.events:
            for side, q in commands.items():
                self.events.add(side, 'generated', q, received_at=now)
                self.events.add(side, 'target', q, received_at=now)
        self.client.publish(commands, *derivatives)
        returned_at = time.monotonic()
        for side, q in commands.items():
            self.recording.add(now, side, 'target', q)
            if self.events:
                self.events.add(side, 'target_publish_return', q, received_at=returned_at)
        if complete:
            self.done = True
            self.timer.cancel()
            self.outcome = 'completed' if self.stop_at is None else 'stopped smoothly (Ctrl+C)'
            self.monitor.event('script', self.outcome)
            self.get_logger().info('Motion complete; interpolation holds the start target.')


def run(node_class, parse_args, *, response_plot=True):
    """Entry point shared by the joint test scripts."""
    args = parse_args(remove_ros_args()[1:])
    # Without rclpy's handler the context stays alive, so the first Ctrl+C can still
    # drive a smooth stop. Before the start, SIGINT raises KeyboardInterrupt (it must
    # interrupt the Enter prompt and the wait for feedback).
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    previous_handler = None
    try:
        node = node_class(args)
        node.start()
        # While sending, SIGINT only records the request. A KeyboardInterrupt raised
        # inside rclpy's C++ take_message comes out as a pybind11 RuntimeError and would
        # end the script without the smooth stop.
        requests = []
        previous_handler = signal.signal(signal.SIGINT, lambda *_: requests.append(time.monotonic()))
        handled = 0
        while rclpy.ok() and not node.done and not node.failed:
            rclpy.spin_once(node, timeout_sec=.1)
            while handled < len(requests) and not node.done:
                handled += 1
                if node.stop_at is None:
                    node.request_stop()
                else:
                    node.abort('second Ctrl+C')
        # Keep recording feedback, wrench and events for a while after the end, e.g. to see
        # what the arm does after a contact stop (targets are no longer sent). Ctrl+C ends it.
        extra = getattr(args, 'post_record', 0.)
        end = time.monotonic() + extra
        handled = len(requests)
        while (extra > 0 and rclpy.ok() and node.started_at is not None and time.monotonic() < end
               and len(requests) == handled):
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        if node is not None:
            node.abort('Ctrl+C before start')
    finally:
        if previous_handler is not None:
            signal.signal(signal.SIGINT, previous_handler)
        if node is not None:
            if node.started_at is not None:
                node.write_run_info()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if node is not None:
            node.monitor.close()
            if node.events:
                node.events.save(args.latency_csv, command_time='interpolation report receipt',
                                 feedback_time='feedback receipt; header stamp stored separately')
            paths = node.recording.save(
                response_joint=args.joint if response_plot else None,
                plot_file=getattr(args, 'plot_file', None), show_plot=getattr(args, 'show_plot', False))
            for path in paths:
                print(f'Saved {path}', flush=True)
            if args.report and node.started_at is not None:
                try:
                    from dual_crx_control.analysis.report import write_run_report
                    for path in write_run_report(node.recording.output):
                        print(f'Saved {path}', flush=True)
                except Exception as error:  # a broken report must never hide the run result
                    print(f'Report not written: {error!r}', flush=True)
    if node is not None and node.failed:
        raise SystemExit(1)
