#!/usr/bin/env python3
"""Acceptance check of both arms on the running launch (docs/hardware/real_robot_checklist.md, step 4).

Terminal 1, motion launch (wait for limiter ARMED and interpolation ACTIVE):
    ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false
Terminal 2, both arms at the default pose (move_to_default_pose.py --execute):
    ros2 run dual_crx_control check_motion.py --dry-run          # plan and clearance only
    ros2 run dual_crx_control check_motion.py                    # quick: about 2.5 min
    ros2 run dual_crx_control check_motion.py --tier standard    # two poses, about 47 min
    ros2 run dual_crx_control check_motion.py --tier standard --poses l_shape --arms left --joints 2
    ros2 run dual_crx_control check_motion.py --save-baseline runs/<A> runs/<B> runs/<C>

Runs the existing joint_sine.py / joint_step.py once per case from
config/check_motion.yaml (every joint of each arm, both arms together, all twelve
joints in phase), judges every run, and moves between poses with
move_to_default_pose.py. Cases are capped at 5 deg, 30 deg/s and 4 Hz. Before any
motion it checks the stack, the pose and the clearance to the table and between the
arms. Writes runs/<time>_check_motion/ (suite.json, report.html, cases/). Exit code
0 pass, 1 a case failed or the run was aborted, 2 preflight failed (nothing moved).

The E-stop must be at hand: Ctrl+C is not an emergency stop. The first Ctrl+C is
passed on to the running script (a sine ramps back to its start, a step stops
sending) and ends the check; the arms stay where they are.
"""
import sys

from dual_crx_control.motion.motion_check_runner import main

if __name__ == '__main__':
    sys.exit(main())
