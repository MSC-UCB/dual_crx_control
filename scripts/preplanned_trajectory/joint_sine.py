#!/usr/bin/env python3
"""Smooth same-phase joint sine from the measured joints of one or both arms.
Source ROS and the workspace in each terminal first.
Terminal 1 (mock):
    ros2 launch dual_crx_control dual_arm.launch.py mock:=true rviz:=false input_rate_hz:=50.0
Terminal 2 (both arms):
    ros2 run dual_crx_control joint_sine.py --arms left right --joint 1 --amplitude-deg 1 --period 4 --duration 20 --rate 50
Single arm / continuous:
    ros2 run dual_crx_control joint_sine.py --arms left --joint 1 --amplitude-deg 1 --duration 20 --rate 50
    ros2 run dual_crx_control joint_sine.py --arms left right --amplitude-deg 1 --continuous --rate 50
Defaults: both arms, J1, 20 deg amplitude, 4 s period, 10 s duration including a
1 s amplitude ramp at each end, 1 s initial hold, 0.5 s final hold, 50 Hz.
Position, velocity and acceleration start and end at zero; the run ends exactly at
the start pose. Match --rate to launch input_rate_hz. No automatic move to the home pose.
Ctrl+C once ramps down over --ramp-time back to the start; Ctrl+C again stops sending
at once (the interpolator holds its last target). Press ENTER to start, or pass --yes.
Each run saves to runs/<time>_joint_sine/ (or under --output-dir): joints.csv,
wrench.csv, events.csv, run.json, six-joint PNGs, summary.json and report.html.
Use joint_step.py to test sudden starts and stops. Use --help for all options.
"""
from dual_crx_control.motion.joint_sine import main
if __name__ == '__main__':
    main()
