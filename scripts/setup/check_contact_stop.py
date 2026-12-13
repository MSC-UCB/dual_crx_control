#!/usr/bin/env python3
"""Measure the force at which the FANUC DCS contact stop triggers, pushing a still arm by hand.

Terminal 1, stack without motion control (recommended; nothing can move the arm):
    ros2 launch dual_crx_control dual_arm.launch.py mock:=false read_only:=true rviz:=false
Terminal 2:
    ros2 run dual_crx_control check_contact_stop.py --arms left --limit-n 50
    ros2 run dual_crx_control check_contact_stop.py --trials 5        # stop after 5 triggers
    ros2 run dual_crx_control check_contact_stop.py --replay runs/<time>_check_contact_stop   # re-evaluate

Only subscribes (wrench, robot_status, robot_status_ext); it never publishes,
calls services or sets parameters, so it cannot move the robot.

1. Keep the arms untouched for the baseline (1 s by default).
2. Push the arm by hand, slowly increasing the force, until the contact stop
   triggers (contact_stop_mode SAFE -> STOP). Release, wait for SAFE, repeat.
   For comparable numbers push at the same point (e.g. the flange) in the same
   direction each time: FANUC computes the external force from the joint torques,
   so the contact point changes the result.
3. Ctrl+C ends the session (or --trials / --max-duration).

The terminal shows |F| live and one block per trigger: the force estimate (the
driver's wrench, flange frame) just before the STOP status, the peak before it,
and 8 Hz / 4 Hz low-pass values. Everything is saved to
runs/<time>_check_contact_stop/: wrench.csv, events.csv, summary.json,
summary.txt and force.png. Exit code 0 when at least one trigger was recorded,
1 when none, 2 when the contact stop is not enabled or data is missing.
"""
import argparse
import csv
from functools import partial
import json
import math
from pathlib import Path
import sys
import time

from dual_crx_control.robot.contact_stop_check import (
    ARM_NAMES, STOP, ContactStopDetector, analyze, format_trial, replay, summary_dict)
from dual_crx_control.robot.hardware_check import CONTACT_STOP_MODES
from dual_crx_control.runs import new_run_dir

ENABLED_MODES = (1, 2, 4)      # SAFE, STOP, ESCP: the contact stop is active


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--arms', nargs='+', choices=('left', 'right'), default=['left', 'right'])
    parser.add_argument('--trials', type=int, default=0, help='Stop after this many triggers (0: until Ctrl+C)')
    parser.add_argument('--max-duration', type=float, default=600., help='Session length limit [s]')
    parser.add_argument('--baseline', type=float, default=1., help='Untouched window at the start [s]')
    parser.add_argument('--window', type=float, default=2., help='Window before a trigger for the peak [s]')
    parser.add_argument('--limit-n', type=float, default=None,
                        help='Active external force limit set on the pendant [N], for the summary and plot')
    parser.add_argument('--ready-timeout', type=float, default=5., help='Wait for status and wrench [s]')
    parser.add_argument('--no-save', action='store_true', help='Do not write a run folder')
    parser.add_argument('--replay', metavar='RUN_DIR', default=None,
                        help='Re-evaluate a saved session (rewrites its summary.json / summary.txt); no ROS')
    args = parser.parse_args(argv)
    if len(set(args.arms)) != len(args.arms):
        parser.error('--arms must be distinct')
    if args.trials < 0:
        parser.error('--trials must be >= 0')
    for name in ('max_duration', 'window', 'ready_timeout'):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            parser.error(f'--{name.replace("_", "-")} must be finite and positive')
    if not math.isfinite(args.baseline) or args.baseline < 0:
        parser.error('--baseline must be finite and >= 0')
    if args.limit_n is not None and not (0 < args.limit_n <= 150):
        parser.error('--limit-n must be in (0, 150] N (the pendant range)')
    return args


class Session:
    """ROS side: subscriptions, raw logs, live display."""

    def __init__(self, node, args):
        from fanuc_msgs.msg import RobotStatus, RobotStatusExt
        from geometry_msgs.msg import WrenchStamped
        from rclpy.qos import qos_profile_sensor_data

        from dual_crx_control.robot.joint_config import arm_topic

        self.args = args
        self.t0 = time.monotonic()
        self.detector = ContactStopDetector(args.arms, window_s=args.window)
        self.wrench_rows = []      # (t, arm, fx, fy, fz, tx, ty, tz)
        self.events = []           # (t, arm, source, value)
        self.new_trials = []
        self.error_code = {arm: None for arm in args.arms}
        self.in_error = {arm: None for arm in args.arms}
        for arm in args.arms:
            node.create_subscription(WrenchStamped, arm_topic(arm, 'force_torque_sensor_broadcaster/wrench'),
                                     partial(self.on_wrench, arm), qos_profile_sensor_data)
            node.create_subscription(RobotStatus, arm_topic(arm, 'fanuc_gpio_controller/robot_status'),
                                     partial(self.on_status, arm), qos_profile_sensor_data)
            node.create_subscription(RobotStatusExt, arm_topic(arm, 'fanuc_gpio_controller/robot_status_ext'),
                                     partial(self.on_status_ext, arm), qos_profile_sensor_data)

    def now(self):
        return time.monotonic() - self.t0

    def on_wrench(self, arm, message):
        f, m = message.wrench.force, message.wrench.torque
        t = self.now()
        self.wrench_rows.append((t, arm, f.x, f.y, f.z, m.x, m.y, m.z))
        self.detector.on_wrench(t, arm, (f.x, f.y, f.z))

    def on_status(self, arm, message):
        t, mode = self.now(), int(message.contact_stop_mode)
        if mode != self.detector.mode[arm]:
            self.events.append((t, arm, 'contact_stop', CONTACT_STOP_MODES.get(mode, str(mode))))
        if bool(message.in_error) != self.in_error[arm]:
            self.in_error[arm] = bool(message.in_error)
            self.events.append((t, arm, 'in_error', str(self.in_error[arm])))
        trial = self.detector.on_status(t, arm, mode)
        if trial is not None:
            self.new_trials.append(trial)

    def on_status_ext(self, arm, message):
        code = str(message.error_code).strip()
        if code != self.error_code[arm]:
            self.error_code[arm] = code
            self.events.append((self.now(), arm, 'error_code', code))
            if code not in ('', 'N/A', 'None', '0'):
                self.detector.on_error(arm, code)

    def ready(self):
        return all(self.detector.mode[arm] is not None and self.detector.latest(arm) is not None
                   for arm in self.args.arms)

    def live_line(self):
        parts = []
        for arm in self.args.arms:
            latest = self.detector.latest(arm)
            mode = CONTACT_STOP_MODES.get(self.detector.mode[arm], '?')
            value = latest[2] if latest else math.nan
            parts.append(f'{ARM_NAMES[arm]} {mode:4s} |F| {value:5.1f} N  峰值 {self.detector.session_peak[arm]:5.1f} N')
        return '   '.join(parts)

    def baseline(self, start, end):
        out = {}
        for arm in self.args.arms:
            rows = [r[2:5] for r in self.wrench_rows if r[1] == arm and start <= r[0] <= end]
            if rows:
                mean = [sum(axis) / len(rows) for axis in zip(*rows)]
                out[arm] = {'mean_force': mean, 'mean_magnitude': math.sqrt(sum(v * v for v in mean)),
                            'max_magnitude': max(math.sqrt(sum(v * v for v in r)) for r in rows)}
        return out


def save(folder, session, summary, text, limit_n):
    with (folder / 'wrench.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s', 'arm', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz'])
        writer.writerows([f'{r[0]:.4f}', r[1], *(f'{v:.3f}' for v in r[2:])] for r in session.wrench_rows)
    with (folder / 'events.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s', 'arm', 'source', 'value'])
        writer.writerows([f'{e[0]:.4f}', *e[1:]] for e in session.events)
    (folder / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    (folder / 'summary.txt').write_text(text + '\n')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    arms = session.args.arms
    fig, axes = plt.subplots(len(arms), 1, figsize=(11, 3.2 * len(arms)), sharex=True, squeeze=False)
    for ax, arm in zip(axes[:, 0], arms):
        rows = [r for r in session.wrench_rows if r[1] == arm]
        if rows:
            t = [r[0] for r in rows]
            ax.plot(t, [math.sqrt(r[2] ** 2 + r[3] ** 2 + r[4] ** 2) for r in rows], lw=.8, label='|F|')
            for k, name in ((2, 'Fx'), (3, 'Fy'), (4, 'Fz')):
                ax.plot(t, [r[k] for r in rows], lw=.5, alpha=.6, label=name)
        for trial in session.detector.trials:
            if trial.arm == arm:
                ax.axvline(trial.t_trigger, color='crimson', lw=1)
                ax.annotate(f'STOP {trial.magnitude_at_trigger:.1f} N', (trial.t_trigger, trial.magnitude_at_trigger),
                            xytext=(4, 4), textcoords='offset points', fontsize=8, color='crimson')
        if limit_n:
            ax.axhline(limit_n, color='gray', ls='--', lw=.8, label=f'pendant limit {limit_n:g} N')
        ax.set_ylabel(f'{arm} force [N]')
        ax.grid(alpha=.3)
        ax.legend(loc='upper left', fontsize=8, ncol=5)
    axes[-1, 0].set_xlabel('time [s]')
    fig.tight_layout()
    fig.savefig(folder / 'force.png', dpi=120)
    plt.close(fig)


def evaluate_session(trials, wrench, baseline, args, reason):
    analyze(trials, wrench, window_s=args.window)
    summary = summary_dict(trials, baseline, {k: v for k, v in vars(args).items() if k != 'replay'})
    lines = [f'结束（{reason}），共 {len(trials)} 次触发。']
    lines += [format_trial(trial) for trial in trials]
    for arm, values in summary['per_arm'].items():
        line = (f'{ARM_NAMES[arm]}：{values["trials"]} 次，触发时 |F| 最小 {values["min"]:.1f} N，'
                f'平均 {values["mean"]:.1f} N，最大 {values["max"]:.1f} N')
        if args.limit_n:
            line += f'（示教器阈值 {args.limit_n:g} N，平均为其 {values["mean"] / args.limit_n:.0%}）'
        lines.append(line)
    return summary, '\n'.join(lines)


def replay_session(args):
    folder = Path(args.replay)
    with (folder / 'wrench.csv').open() as stream:
        rows = [(float(r[0]), r[1], *map(float, r[2:])) for r in list(csv.reader(stream))[1:]]
    with (folder / 'events.csv').open() as stream:
        events = list(csv.reader(stream))[1:]
    old = json.loads((folder / 'summary.json').read_text()) if (folder / 'summary.json').is_file() else {}
    saved = old.get('options') or {}
    args.window = saved.get('window', args.window)      # same window as the live session
    if args.limit_n is None:
        args.limit_n = saved.get('limit_n')
    arms = sorted({r[1] for r in rows})
    args.arms = arms
    trials = replay(rows, events, arms, window_s=args.window)
    wrench = {arm: [(r[0], r[2], r[3], r[4]) for r in rows if r[1] == arm] for arm in arms}
    summary, text = evaluate_session(trials, wrench, old.get('baseline_force', {}), args, f'replay of {folder.name}')
    (folder / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    (folder / 'summary.txt').write_text(text + '\n')
    print(text, flush=True)
    print(f'Rewrote {folder}/summary.json and summary.txt', flush=True)
    return 0 if trials else 1


def main(argv=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.utilities import remove_ros_args

    args = parse_args(remove_ros_args(sys.argv if argv is None else argv)[1:])
    if args.replay:
        return replay_session(args)
    args.arms = [arm for arm in ('left', 'right') if arm in args.arms]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('contact_stop_check')
    session = Session(node, args)
    tty = sys.stdout.isatty()
    reason, baseline = 'Ctrl+C', {}
    try:
        deadline = time.monotonic() + args.ready_timeout
        while not session.ready():
            if time.monotonic() > deadline:
                missing = [arm for arm in args.arms if session.detector.mode[arm] is None
                           or session.detector.latest(arm) is None]
                print(f'No robot_status / wrench from {", ".join(missing)} within {args.ready_timeout:g} s. '
                      'Is the hardware launch (mock:=false) running?', flush=True)
                return 2
            rclpy.spin_once(node, timeout_sec=.05)
        disabled = [arm for arm in args.arms if session.detector.mode[arm] not in ENABLED_MODES]
        if disabled:
            print('Contact stop is not enabled on ' + ', '.join(
                f'{arm} ({CONTACT_STOP_MODES.get(session.detector.mode[arm], "?")})' for arm in disabled)
                + '. Enable it on the pendant (DCS > Collaborative robot) first.', flush=True)
            return 2
        for arm in args.arms:
            if session.detector.mode[arm] == STOP:
                print(f'{ARM_NAMES[arm]}当前已是 STOP：先松手，等它回到 SAFE 再推。', flush=True)

        print(f'基线 {args.baseline:g} s：请不要触碰机械臂……', flush=True)
        start = session.now()
        while session.now() < start + args.baseline:
            rclpy.spin_once(node, timeout_sec=.05)
        baseline = session.baseline(start, session.now())
        for arm, values in baseline.items():
            print(f'  {ARM_NAMES[arm]}基线 |F| 平均 {values["mean_magnitude"]:.2f} N，最大 {values["max_magnitude"]:.2f} N')
        print('开始：用手慢慢加力推机械臂，直到触发接触停止；松手等回到 SAFE 后可重复。Ctrl+C 结束。', flush=True)

        end = time.monotonic() + args.max_duration
        next_print = 0.
        while True:
            rclpy.spin_once(node, timeout_sec=.02)
            for trial in session.new_trials:
                print(('\n' if tty else '') + format_trial(trial), flush=True)
            session.new_trials.clear()
            trials = session.detector.trials
            if args.trials and len(trials) >= args.trials and all(t.t_release is not None or
                                                                 session.now() > t.t_trigger + 2. for t in trials):
                reason = f'{args.trials} triggers recorded'
                break
            if time.monotonic() > end:
                reason = f'--max-duration {args.max_duration:g} s reached'
                break
            if time.monotonic() >= next_print:
                line = session.live_line()
                print('\r' + line + '   ' if tty else line, end='' if tty else '\n', flush=True)
                next_print = time.monotonic() + (.1 if tty else 1.)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if tty:
        print()
    trials = session.detector.trials
    wrench = {arm: [(r[0], r[2], r[3], r[4]) for r in session.wrench_rows if r[1] == arm] for arm in args.arms}
    summary, text = evaluate_session(trials, wrench, baseline, args, reason)
    print(text, flush=True)
    if not args.no_save:
        folder = new_run_dir('check_contact_stop')
        save(folder, session, summary, text, args.limit_n)
        print(f'Saved {folder}', flush=True)
    return 0 if trials else 1


if __name__ == '__main__':
    sys.exit(main())
