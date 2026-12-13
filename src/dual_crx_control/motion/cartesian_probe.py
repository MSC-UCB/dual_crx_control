"""Straight vertical (world Z) probe of one arm's TCP or flange, for contact tests.

The tip moves down (or up) along world Z at a constant speed with smooth speed
ramps, keeping its orientation, for at most --distance-mm; it holds there for
--hold, then returns to the start (unless --no-return). The first Ctrl+C returns
to the start at the probe speed; a second Ctrl+C stops sending at once. If the
controller stops the arm (contact stop, alarm, gate closed), the script stops
sending targets and reports the force and depth at the stop.

Joint targets come from damped least-squares IK on the launch's robot_description,
seeded with the previous solution. Besides the joint test files (joints.csv,
wrench.csv, events.csv, run.json) the run folder gets probe.csv (commanded and
measured tip height) and probe_summary.txt.
"""

import argparse
import csv
import math

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from dual_crx_control.motion.joint_test import (
    JointTestNode, add_common_arguments, check_common_arguments, run)
from dual_crx_control.robot.joint_config import ROBOT_DESCRIPTION_TOPIC

MAX_DISTANCE_MM = 400.
MAX_SPEED_MM_S = 20.
CONTACT_ONSET_N = 3.


def travel_profile(distance, speed, ramp):
    """(duration, s(t)) for a rest-to-rest move of `distance` with peak `speed` and smootherstep speed ramps."""
    ramp = min(ramp, distance / speed)          # short moves never reach full speed
    duration = distance / speed + ramp          # each ramp covers speed*ramp/2
    def position(t):
        t = min(max(t, 0.), duration)
        def ramp_distance(x):                   # integral of smootherstep(u) du from 0 to x (x in [0, 1])
            return x ** 4 * (x * x - 3 * x + 2.5)
        if t < ramp:
            return speed * ramp * ramp_distance(t / ramp)
        if t > duration - ramp:
            return distance - speed * ramp * ramp_distance((duration - t) / ramp)
        return speed * ramp * .5 + speed * (t - ramp)
    return duration, position


class CartesianProbe(JointTestNode):
    label = 'cartesian_probe'
    supports_soft_stop = True

    def __init__(self, args, **kwargs):
        super().__init__(args, **kwargs)
        self.description = None
        self.kinematics = self.ik = None
        self.start_pose = None
        self.seed = None
        self.log = []            # (monotonic, source, z)
        self.depth_now = 0.
        self.stop_depth = None
        distance = args.distance_mm / 1e3
        self.speed = args.speed_mm_s / 1e3
        self.sign = -1. if args.direction == 'down' else 1.
        self.travel_time, self.travel = travel_profile(distance, self.speed, args.ramp_time)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, ROBOT_DESCRIPTION_TOPIC, self.on_description, latched)

    # ----- model -----
    def on_description(self, message):
        if self.description is None:
            self.description = message.data

    def start(self):
        import time
        import rclpy
        from dual_crx_control.robot.ik_solver import DampedLeastSquaresIK
        from dual_crx_control.robot.kinematics import CRXKinematics
        deadline = time.monotonic() + self.args.ready_timeout
        while self.description is None:
            rclpy.spin_once(self, timeout_sec=.05)
            if time.monotonic() > deadline:
                raise RuntimeError(f'No robot_description on {ROBOT_DESCRIPTION_TOPIC}')
        arm = self.args.arms[0]
        tip = f'{arm}_tcp' if self.args.tip == 'tcp' else f'{arm}_fanuc_flange'
        self.kinematics = CRXKinematics(self.description, tip, root='world')
        self.ik = DampedLeastSquaresIK(self.kinematics)
        super().start()

    def feedback(self, side, message):
        super().feedback(side, message)
        if self.kinematics is not None and side in self.positions and self.started_at is not None:
            self.log.append((self.received[side], 'feedback', self.kinematics.fk(self.positions[side])[2, 3]))

    # ----- profile -----
    @property
    def soft_stop_time(self):
        depth = self.depth_now if self.stop_depth is None else self.stop_depth
        return depth / self.speed + self.args.ramp_time

    def motion_duration(self):
        if self.args.no_return:
            return self.travel_time
        return 2 * self.travel_time + self.args.hold

    def depth(self, t):
        """Distance travelled from the start pose at motion time t (>= 0)."""
        if self.stop_at is not None:
            # Ctrl+C: back to the start from where the request found us.
            if self.stop_depth is None:
                self.stop_depth = self.depth_now
            if self.stop_depth <= 0:
                return 0.
            duration, back = travel_profile(self.stop_depth, self.speed, self.args.ramp_time)
            return self.stop_depth - back(t - self.stop_at)
        if t < 0:
            return 0.
        if t <= self.travel_time or self.args.no_return:
            return self.travel(t)
        if t <= self.travel_time + self.args.hold:
            return self.travel(self.travel_time)
        return self.travel(self.travel_time) - self.travel(t - self.travel_time - self.args.hold)

    def commands_at(self, t, end):
        import time
        arm = self.args.arms[0]
        if self.start_pose is None:
            self.start_pose = self.kinematics.fk(self.starts[arm])
            self.seed = self.starts[arm].copy()
            if self.args.until_stop:
                room = self.start_pose[2, 3] - self.args.floor_mm / 1e3
                distance = min(self.args.distance_mm / 1e3, room)
                if distance <= 0:
                    self.abort('tip already at or below the floor height')
                    return None
                self.travel_time, self.travel = travel_profile(distance, self.speed, self.args.ramp_time)
                self.get_logger().info(f'Going down until stopped, at most {distance * 1e3:.0f} mm '
                                       f'(tip floor {self.args.floor_mm:g} mm above world z=0).')
        if t >= end and not self.args.no_return:
            self.depth_now = 0.
            return {arm: self.starts[arm].copy()}
        self.depth_now = self.depth(min(t, end))
        target = self.start_pose.copy()
        target[2, 3] += self.sign * self.depth_now
        result = self.ik.solve(target, self.seed)
        if not result.success:
            self.get_logger().error(f'IK failed at depth {self.depth_now * 1e3:.1f} mm: {result.reason}')
            self.abort(f'IK failed: {result.reason}')
            return None
        self.seed = result.q
        self.log.append((time.monotonic(), 'target', target[2, 3]))
        return {arm: result.q.copy()}

    def title(self):
        a = self.args
        tip = 'TCP' if a.tip == 'tcp' else '法兰'
        return f'{"左臂" if a.arms[0] == "left" else "右臂"} {tip}竖直{"向下" if a.direction == "down" else "向上"}探测'

    def settings(self):
        a = self.args
        return [('方向', '世界 −Z（向下）' if a.direction == 'down' else '世界 +Z（向上）'),
                ('最大行程', f'{a.distance_mm:g} mm'), ('速度', f'{a.speed_mm_s:g} mm/s'),
                ('到底保持', f'{a.hold:g} s'), ('返回起点', '否' if a.no_return else '是'),
                ('目标频率', f'{a.rate:g} Hz')]

    def write_run_info(self):
        super().write_run_info()
        t0 = self.recording.started_at
        with (self.recording.output / 'probe.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_s', 'source', 'z_m'])
            writer.writerows([f'{t - t0:.4f}', source, f'{z:.6f}'] for t, source, z in self.log)


def summarize(folder):
    """Contact onset, stop and force from a probe run folder; returns text."""
    def rows(name):
        path = folder / name
        return list(csv.DictReader(path.open())) if path.is_file() else []
    probe = rows('probe.csv')
    if not probe:
        return 'No probe data.'
    target = np.array([[float(r['time_s']), float(r['z_m'])] for r in probe if r['source'] == 'target'])
    fb = np.array([[float(r['time_s']), float(r['z_m'])] for r in probe if r['source'] == 'feedback'])
    wrench = np.array([[float(r['time_s']), float(r['fx']), float(r['fy']), float(r['fz'])]
                       for r in rows('wrench.csv')]) if rows('wrench.csv') else np.zeros((0, 4))
    events = [(float(r['time_s']), r['source'], r['value']) for r in rows('events.csv')]
    if len(target) == 0 or len(fb) == 0:
        return 'No probe data.'
    z0 = target[0, 1]
    mag = np.linalg.norm(wrench[:, 1:], axis=1) if len(wrench) else np.zeros(0)
    lines = []
    stops = [t for t, s, v in events if s.endswith('/contact_stop') and v == 'STOP']
    # Contact onset: the last time |F| rose above CONTACT_ONSET_N before the stop (or the force
    # peak) and stayed above it; brief excursions of the free-motion noise do not count.
    onset = []
    if len(mag):
        moving = wrench[:, 0] >= target[0, 0]
        end = (np.searchsorted(wrench[:, 0], stops[0]) if stops
               else int(np.argmax(np.where(moving, mag, 0))) + 1)
        above = moving[:end] & (mag[:end] > CONTACT_ONSET_N)
        if end and above[-1]:
            below = np.flatnonzero(~above)
            onset = [below[-1] + 1 if len(below) else 0]
    if len(onset):
        t = wrench[onset[0], 0]
        lines.append(f'接触开始（|F| > {CONTACT_ONSET_N:g} N）: t={t:.2f} s，指令下降 '
                     f'{(z0 - np.interp(t, *target.T)) * 1e3:.1f} mm，实测下降 {(z0 - np.interp(t, *fb.T)) * 1e3:.1f} mm')
    else:
        lines.append('没有检测到接触（|F| 一直不超过 %g N）' % CONTACT_ONSET_N)
    alarms = [(t, v) for t, s, v in events if s.endswith('/error_code') and v not in ('', 'N/A', 'None', '0')]
    if stops:
        t = stops[0]
        i = np.searchsorted(wrench[:, 0], t) - 1 if len(wrench) else -1
        f = wrench[max(i, 0), 1:] if len(wrench) else np.full(3, np.nan)
        lines.append(f'控制柜接触停止: t={t:.2f} s，此时 |F| = {np.linalg.norm(f):.1f} N '
                     f'(Fx {f[0]:+.1f}, Fy {f[1]:+.1f}, Fz {f[2]:+.1f})，指令下降 '
                     f'{(z0 - np.interp(t, *target.T)) * 1e3:.1f} mm，实测下降 {(z0 - np.interp(t, *fb.T)) * 1e3:.1f} mm')
        if len(onset):
            lines.append(f'从接触开始到接触停止: {(t - wrench[onset[0], 0]) * 1e3:.0f} ms')
    else:
        lines.append('没有发生控制柜接触停止')
    if alarms:
        lines.append('控制柜报警: ' + ', '.join(f'{v} (t={t:.2f} s)' for t, v in alarms))
    if len(mag):
        k = int(np.argmax(mag))
        lines.append(f'力峰值 |F| = {mag[k]:.1f} N (t={wrench[k, 0]:.2f} s, Fz {wrench[k, 3]:+.1f} N)')
    lines.append(f'最大实测下降 {(z0 - fb[:, 1].min()) * 1e3:.1f} mm；最后实测高度相对起点 {(fb[-1, 1] - z0) * 1e3:+.1f} mm')
    return '\n'.join(lines)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    add_common_arguments(parser)
    parser.set_defaults(report=False, rate=100.)
    parser.add_argument('--arm', choices=('left', 'right'), default='left')
    parser.add_argument('--direction', choices=('down', 'up'), default='down')
    parser.add_argument('--distance-mm', type=float, default=None,
                        help=f'Maximum travel along world Z [mm] (<= {MAX_DISTANCE_MM:g}); with --until-stop it '
                             'defaults to going down until the tip is --floor-mm above world z=0')
    parser.add_argument('--until-stop', action='store_true',
                        help='Keep moving (no hold, no return) until the controller or Ctrl+C stops the arm')
    parser.add_argument('--floor-mm', type=float, default=10.,
                        help='With --until-stop: never command the tip below this height above world z=0 [mm]')
    parser.add_argument('--speed-mm-s', type=float, default=5., help=f'Probe speed [mm/s] (<= {MAX_SPEED_MM_S:g})')
    parser.add_argument('--ramp-time', type=float, default=.5, help='Speed ramp at each end [s]')
    parser.add_argument('--hold', type=float, default=1., help='Hold at the end of travel before returning [s]')
    parser.add_argument('--no-return', action='store_true', help='Stay at the end of travel')
    parser.add_argument('--tip', choices=('tcp', 'flange'), default='tcp')
    parser.add_argument('--post-record', type=float, default=1.5,
                        help='Keep recording after the probe ends or the controller stops the arm [s]')
    args = parser.parse_args(argv)
    args.arms = [args.arm]
    check_common_arguments(parser, args)
    if args.until_stop:
        args.no_return, args.hold = True, 0.
        if args.direction != 'down':
            parser.error('--until-stop only goes down')
        if not math.isfinite(args.floor_mm) or args.floor_mm < 0:
            parser.error('--floor-mm must be finite and >= 0')
        if args.distance_mm is None:
            args.distance_mm = MAX_DISTANCE_MM      # clipped to the floor once the start pose is known
    elif args.distance_mm is None:
        parser.error('--distance-mm is required unless --until-stop is given')
    if not math.isfinite(args.distance_mm) or not 0 < args.distance_mm <= MAX_DISTANCE_MM:
        parser.error(f'--distance-mm must be in (0, {MAX_DISTANCE_MM:g}]')
    if not math.isfinite(args.speed_mm_s) or not 0 < args.speed_mm_s <= MAX_SPEED_MM_S:
        parser.error(f'--speed-mm-s must be in (0, {MAX_SPEED_MM_S:g}]')
    for name in ('ramp_time', 'hold', 'post_record'):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) < 0:
            parser.error(f'--{name.replace("_", "-")} must be finite and nonnegative')
    if args.ramp_time == 0:
        parser.error('--ramp-time must be positive')
    return args


def main():
    from pathlib import Path
    from dual_crx_control.runs import runs_root
    args = parse_args(__import__('rclpy').utilities.remove_ros_args()[1:])
    parent = Path(args.output_dir).expanduser() if args.output_dir else runs_root()
    before = set(parent.glob('*_cartesian_probe')) if parent.is_dir() else set()
    try:
        run(CartesianProbe, parse_args, response_plot=False)
    finally:
        new = sorted(set(parent.glob('*_cartesian_probe')) - before) if parent.is_dir() else []
        if new:
            text = summarize(new[-1])
            (new[-1] / 'probe_summary.txt').write_text(text + '\n')
            print(text, flush=True)
