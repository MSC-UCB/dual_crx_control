#!/usr/bin/env python3
"""Read-only payload diagnosis: list controller payload schedules and compare with config.

Uses only RMI FRC_Connect_STMO / FRC_ReadVariable / FRC_Disconnect; it cannot move
the robot or change settings. RMI accepts one client, so stop any ROS launch first.

    ros2 run dual_crx_control check_payload.py            # both arms, default IPs
    ros2 run dual_crx_control check_payload.py --arms left --left-ip 192.168.2.100
"""
import argparse
import sys

from dual_crx_control.robot.payload import (
    RMIReader, SCAN_SCHEDULES, load_payload_config, matches, payload_config_path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--arms', nargs='+', choices=('left', 'right'), default=['left', 'right'])
    parser.add_argument('--left-ip', default='192.168.2.100')
    parser.add_argument('--right-ip', default='192.168.1.100')
    args = parser.parse_args(argv)
    config = load_payload_config()
    print(f'config: {payload_config_path()}')
    ok = True
    for side in args.arms:
        expected, ip = config[side], getattr(args, f'{side}_ip')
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
