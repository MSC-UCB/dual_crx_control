#!/usr/bin/env python3
"""Read-only payload diagnosis: list controller payload schedules and compare with config.

Uses only RMI FRC_Connect_STMO / FRC_ReadVariable / FRC_Disconnect; it cannot move
the robot or change settings. RMI accepts one client, so stop any ROS launch first.

    ros2 run dual_crx_control check_payload.py  # Reads CRX_LEFT_ROBOT_IP and CRX_RIGHT_ROBOT_IP
    ros2 run dual_crx_control check_payload.py --arms left --left-ip "$CRX_LEFT_ROBOT_IP"
"""
import argparse
import os
import sys

from dual_crx_control.robot.payload import (
    RMIReader, SCAN_SCHEDULES, load_payload_config, matches, payload_config_path, require_controller_address)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--arms', nargs='+', choices=('left', 'right'), default=['left', 'right'])
    parser.add_argument('--left-ip', default=os.environ.get('CRX_LEFT_ROBOT_IP', ''))
    parser.add_argument('--right-ip', default=os.environ.get('CRX_RIGHT_ROBOT_IP', ''))
    args = parser.parse_args(argv)
    try:
        robot_ips = {side: require_controller_address(side, getattr(args, f'{side}_ip')) for side in args.arms}
    except ValueError as exc:
        parser.error(str(exc))
    config = load_payload_config()
    print(f'config: {payload_config_path()}')
    ok = True
    for side in args.arms:
        expected, ip = config[side], robot_ips[side]
        print(f'== {side} ({ip}): expected schedule {expected["schedule"]}: '
              f'{expected["mass_kg"]:.3f} kg, CG {expected["cg_cm"]} cm')
        with RMIReader(ip) as reader:
            for number in SCAN_SCHEDULES:
                p = reader.read_schedule(number)
                hit = matches(p, expected, config['tolerance'])
                mark = ('  <- configured, OK' if hit else '  <- configured, MISMATCH') \
                    if number == expected['schedule'] else ('  <- matches expected' if hit else '')
                ok &= hit or number != expected['schedule']
                print(f'  {number:2d}: {p["mass_kg"]:.3f} kg, CG ({", ".join(f"{v:.3f}" for v in p["cg_cm"])}) cm{mark}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
