#!/usr/bin/env python3
"""Vertical contact probe of one arm (world Z, constant speed, orientation kept).

Terminal 1 (hardware, ROS collision limiter off so the controller's contact stop acts):
    ros2 launch dual_crx_control single_arm.launch.py prefix:=left_ mock:=false rviz:=false collision_force_limit:=false
Terminal 2:
    ros2 run dual_crx_control cartesian_probe.py --arm left --distance-mm 60 --speed-mm-s 5
    ros2 run dual_crx_control cartesian_probe.py --arm left --direction up --distance-mm 20 --no-return  # retract

Moves the TCP (or --tip flange) down at --speed-mm-s for at most --distance-mm, holds
--hold s, then returns. Stops sending when the controller stops the arm. Prints the
contact onset, the force and depth at the contact stop, and writes probe.csv and
probe_summary.txt next to joints.csv / wrench.csv / events.csv.
Ctrl+C returns to the start at the probe speed; Ctrl+C again stops at once.
Keep the E-stop at hand: a contact stop is the intended end of a probe into a surface.
"""
from dual_crx_control.motion.cartesian_probe import main

if __name__ == '__main__':
    main()
