#!/usr/bin/env python3
"""Read-only health check of the physical CRX arms (step 1 of docs/hardware/real_robot_checklist.md).

Terminal 1, stack without motion control:
    ros2 launch dual_crx_control dual_arm.launch.py mock:=false read_only:=true rviz:=false
Terminal 2:
    ros2 run dual_crx_control check_hardware.py                  # both arms, 3 s window
    ros2 run dual_crx_control check_hardware.py --arms left
    ros2 run dual_crx_control check_hardware.py --expect-motion  # against a motion launch

Only subscribes; it never publishes, calls services or sets parameters, so it
cannot move the robot. Checks connection, E-stop, alarms, teach pendant, servo
power, joint_states and wrench rates, force at rest and whether the arms stay
still; with --expect-motion also motion_possible, the collision limiter and the
interpolator. Prints one line per check, saves report.txt and report.json to
runs/<time>_check_hardware/, and exits 1 on any FAIL (0 otherwise).
Keep the arms still and untouched during the window.
"""
import argparse
import math
import sys

from dual_crx_control.robot.hardware_check import (
    FAIL, Options, collect, evaluate, format_report, report_json, summary)
from dual_crx_control.runs import new_run_dir


def parse_args(argv=None):
    defaults = Options()
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--arms', nargs='+', choices=('left', 'right'), default=list(defaults.arms))
    parser.add_argument('--duration', type=float, default=defaults.duration, help='Listening window [s]')
    parser.add_argument('--expect-motion', action='store_true',
                        help='Require motion_possible, the collision limiter and the interpolator')
    parser.add_argument('--min-rate-hz', type=float, default=defaults.min_rate_hz)
    parser.add_argument('--force-warn-n', type=float, default=defaults.force_warn_n)
    parser.add_argument('--no-save', action='store_true', help='Do not write a run folder')
    args = parser.parse_args(argv)
    if len(set(args.arms)) != len(args.arms):
        parser.error('--arms must be distinct')
    for name in ('duration', 'min_rate_hz', 'force_warn_n'):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            parser.error(f'--{name.replace("_", "-")} must be finite and positive')
    if args.duration > 30:
        parser.error('--duration is limited to 30 s')
    return args


def main(argv=None):
    import rclpy
    from rclpy.utilities import remove_ros_args

    args = parse_args(remove_ros_args(sys.argv if argv is None else argv)[1:])
    options = Options(arms=tuple(s for s in ('left', 'right') if s in args.arms), duration=args.duration,
                      expect_motion=args.expect_motion, min_rate_hz=args.min_rate_hz,
                      force_warn_n=args.force_warn_n)
    print(f'Listening {options.duration:g} s on {", ".join(options.arms)} '
          f'({"motion" if options.expect_motion else "read-only"} expectations)...', flush=True)
    rclpy.init()
    try:
        data, now = collect(options)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    checks = evaluate(data, options, now)
    text = format_report(checks)
    print(text, flush=True)
    if not args.no_save:
        folder = new_run_dir('check_hardware')
        (folder / 'report.txt').write_text(text + '\n')
        (folder / 'report.json').write_text(report_json(checks, options))
        print(f'Saved {folder}', flush=True)
    return 1 if summary(checks)[0] == FAIL else 0


if __name__ == '__main__':
    sys.exit(main())
