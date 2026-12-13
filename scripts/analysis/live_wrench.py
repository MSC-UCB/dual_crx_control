#!/usr/bin/env python3
"""Live window of the end-effector force estimate (driver wrench, flange frame).

Needs a running launch (read-only is enough; nothing here can move the robot):
    ros2 launch dual_crx_control single_arm.launch.py prefix:=left_ mock:=false read_only:=true rviz:=false
    ros2 run dual_crx_control live_wrench.py                       # left arm
    ros2 run dual_crx_control live_wrench.py --arms left right --window 20
    ros2 run dual_crx_control live_wrench.py --contact-stop-n 66   # reference line on |F|

Per arm: Fx, Fy, Fz and |F| over the last --window seconds, the current values,
the peak |F| since start (key r resets it), and the controller's contact stop
state and active alarm. Dashed lines: the ROS collision limiter threshold on each
axis (--threshold-n) and an optional |F| reference (--contact-stop-n, for example
the force measured with check_contact_stop.py). Key p pauses the plot.
Only subscribes; it never publishes, calls services or sets parameters.
"""
import argparse
from collections import deque
from functools import partial
import math
import sys
import threading
import time

ARM_NAMES = {'left': 'left arm', 'right': 'right arm'}
CONTACT_STOP_MODES = {0: 'NONE', 1: 'SAFE', 2: 'STOP', 3: 'DSBL', 4: 'ESCP'}


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--arms', nargs='+', choices=('left', 'right'), default=['left'])
    parser.add_argument('--window', type=float, default=10., help='Seconds shown [s]')
    parser.add_argument('--threshold-n', type=float, default=20.,
                        help='ROS collision limiter threshold per axis [N] (dashed lines; 0 hides them)')
    parser.add_argument('--contact-stop-n', type=float, default=0.,
                        help='Reference line on |F| [N], e.g. a measured contact stop force (0 hides it)')
    parser.add_argument('--lowpass-hz', type=float, default=0.,
                        help='First-order low-pass on the plotted force [Hz] (0: raw)')
    parser.add_argument('--fps', type=float, default=25., help='Redraw rate [Hz]')
    args = parser.parse_args(argv)
    if len(set(args.arms)) != len(args.arms):
        parser.error('--arms must be distinct')
    for name in ('window', 'fps'):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            parser.error(f'--{name} must be finite and positive')
    if args.window > 120:
        parser.error('--window is limited to 120 s')
    for name in ('threshold_n', 'contact_stop_n', 'lowpass_hz'):
        value = getattr(args, name)
        if not math.isfinite(value) or value < 0:
            parser.error(f'--{name.replace("_", "-")} must be finite and >= 0')
    args.arms = [arm for arm in ('left', 'right') if arm in args.arms]
    return args


class LowPass:
    """First-order low-pass on (fx, fy, fz) using the sample times; cutoff 0 passes through."""

    def __init__(self, cutoff_hz):
        self.cutoff = cutoff_hz
        self.state = None
        self.t = None

    def __call__(self, t, force):
        if self.cutoff <= 0:
            return force
        if self.state is None or t <= self.t:
            self.state, self.t = force, t
            return force
        alpha = 1. - math.exp(-2 * math.pi * self.cutoff * (t - self.t))
        self.state = tuple(s + alpha * (f - s) for s, f in zip(self.state, force))
        self.t = t
        return self.state


class Buffers:
    """Thread-safe per-arm history written by ROS callbacks and read by the plot."""

    def __init__(self, arms, window, lowpass_hz):
        self.lock = threading.Lock()
        self.window = window
        self.t0 = time.monotonic()
        self.data = {arm: deque() for arm in arms}
        self.filters = {arm: LowPass(lowpass_hz) for arm in arms}
        self.peak = {arm: 0. for arm in arms}
        self.mode = {arm: None for arm in arms}
        self.error = {arm: '' for arm in arms}
        self.last = {arm: None for arm in arms}

    def add(self, arm, force):
        t = time.monotonic() - self.t0
        if not all(math.isfinite(f) for f in force):
            return
        force = self.filters[arm](t, tuple(force))
        magnitude = math.sqrt(sum(f * f for f in force))
        with self.lock:
            self.data[arm].append((t, *force, magnitude))
            while self.data[arm] and self.data[arm][0][0] < t - self.window:
                self.data[arm].popleft()
            self.peak[arm] = max(self.peak[arm], magnitude)
            self.last[arm] = time.monotonic()

    def snapshot(self, arm):
        with self.lock:
            return list(self.data[arm]), self.peak[arm], self.mode[arm], self.error[arm], self.last[arm]

    def reset_peak(self):
        with self.lock:
            for arm in self.peak:
                self.peak[arm] = 0.


def ros_thread(args, buffers, stop):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import WrenchStamped

    from dual_crx_control.robot.joint_config import arm_topic

    node = Node('live_wrench')
    for arm in args.arms:
        node.create_subscription(
            WrenchStamped, arm_topic(arm, 'force_torque_sensor_broadcaster/wrench'),
            lambda m, arm=arm: buffers.add(arm, (m.wrench.force.x, m.wrench.force.y, m.wrench.force.z)),
            qos_profile_sensor_data)
    try:
        from fanuc_msgs.msg import RobotStatus, RobotStatusExt

        def status(arm, message):
            buffers.mode[arm] = int(message.contact_stop_mode)

        def status_ext(arm, message):
            code = str(message.error_code).strip()
            buffers.error[arm] = '' if code in ('', 'N/A', 'None', '0') else code

        for arm in args.arms:
            node.create_subscription(RobotStatus, arm_topic(arm, 'fanuc_gpio_controller/robot_status'),
                                     partial(status, arm), qos_profile_sensor_data)
            node.create_subscription(RobotStatusExt, arm_topic(arm, 'fanuc_gpio_controller/robot_status_ext'),
                                     partial(status_ext, arm), qos_profile_sensor_data)
    except ImportError:
        pass
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    while not stop.is_set() and rclpy.ok():
        executor.spin_once(timeout_sec=.05)
    node.destroy_node()


def main(argv=None):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.utilities import remove_ros_args

    args = parse_args(remove_ros_args(sys.argv if argv is None else argv)[1:])
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    buffers = Buffers(args.arms, args.window, args.lowpass_hz)
    stop = threading.Event()
    thread = threading.Thread(target=ros_thread, args=(args, buffers, stop), daemon=True)
    thread.start()

    fig, axes = plt.subplots(len(args.arms), 1, figsize=(10, 3.6 * len(args.arms)), squeeze=False, sharex=True)
    fig.canvas.manager.set_window_title('Live end-effector force')
    colors = {'Fx': 'tab:red', 'Fy': 'tab:green', 'Fz': 'tab:blue', '|F|': 'black'}
    lines, texts = {}, {}
    for ax, arm in zip(axes[:, 0], args.arms):
        lines[arm] = {name: ax.plot([], [], lw=2. if name == '|F|' else 1., color=color, label=name)[0]
                      for name, color in colors.items()}
        if args.threshold_n:
            for sign in (1, -1):
                ax.axhline(sign * args.threshold_n, color='gray', ls='--', lw=.8)
        if args.contact_stop_n:
            ax.axhline(args.contact_stop_n, color='crimson', ls=':', lw=1.2, label=f'ref {args.contact_stop_n:g} N')
        ax.set_ylabel(f'{ARM_NAMES[arm]} force [N]')
        ax.grid(alpha=.3)
        ax.legend(loc='upper left', fontsize=8, ncol=5)
        texts[arm] = ax.text(.99, .97, '', transform=ax.transAxes, ha='right', va='top', family='monospace',
                             fontsize=10, bbox=dict(boxstyle='round', facecolor='white', alpha=.85))
    axes[-1, 0].set_xlabel('time [s]')
    label = 'flange frame' + (f', low-pass {args.lowpass_hz:g} Hz' if args.lowpass_hz else ', raw')
    fig.suptitle(f'End-effector force estimate ({label})   keys: r reset peak, p pause', fontsize=10)
    paused = {'value': False}

    def on_key(event):
        if event.key == 'r':
            buffers.reset_peak()
        elif event.key == 'p':
            paused['value'] = not paused['value']

    fig.canvas.mpl_connect('key_press_event', on_key)

    def update(_):
        if paused['value']:
            return []
        now = time.monotonic() - buffers.t0
        for ax, arm in zip(axes[:, 0], args.arms):
            rows, peak, mode, error, last = buffers.snapshot(arm)
            if rows:
                columns = list(zip(*rows))
                for i, name in enumerate(colors, start=1):
                    lines[arm][name].set_data(columns[0], columns[i])
                values = rows[-1][1:]
                low = min(min(columns[1]), min(columns[2]), min(columns[3]), -args.threshold_n * 1.1)
                high = max(max(columns[4]), args.threshold_n * 1.1, args.contact_stop_n * 1.1, 5.)
                ax.set_ylim(low - 1., high + 1.)
            else:
                values = (math.nan,) * 4
            ax.set_xlim(max(0., now - args.window), max(args.window, now))
            stale = last is None or time.monotonic() - last > .5
            state = CONTACT_STOP_MODES.get(mode, '?') if mode is not None else '?'
            texts[arm].set_text(
                ('NO DATA (launch running?)\n' if stale else '')
                + f'Fx {values[0]:+7.1f}  Fy {values[1]:+7.1f}  Fz {values[2]:+7.1f} N\n'
                + f'|F| {values[3]:6.1f} N   peak {peak:6.1f} N\n'
                + f'contact stop {state}' + (f'   alarm {error}' if error else ''))
            texts[arm].set_color('crimson' if stale or mode == 2 or error else 'black')
        return []

    animation = FuncAnimation(fig, update, interval=1000. / args.fps, cache_frame_data=False)  # noqa: F841
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        thread.join(timeout=2.)
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
