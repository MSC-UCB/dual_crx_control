#!/usr/bin/env python3
"""Joint step test from the measured joints of one or both arms.
Source ROS and the workspace in each terminal first.
Terminal 1 (mock):
    ros2 launch dual_crx_control dual_arm.launch.py mock:=true rviz:=false input_rate_hz:=50.0
Terminal 2:
    ros2 run dual_crx_control joint_step.py --arms left --joint 1 --step-deg 1 --hold 2 --repeats 3 --rate 50
Steps one joint by --step-deg and back, --repeats times, holding each level for --hold
seconds, then ends at the start pose. The steps are deliberately sudden: they test the
interpolator's response to abrupt starts and stops and whether the inertial force trips
the force limiter. |--step-deg| above 5 deg needs --allow-large-step.
Ctrl+C stops sending at once; the interpolator holds its last target. No automatic move
to the home pose. Press ENTER to start, or pass --yes.
Each run saves to runs/<time>_joint_step/ (or under --output-dir): joints.csv,
wrench.csv, events.csv, run.json, six-joint PNGs, summary.json and report.html.
"""
from dual_crx_control.motion.joint_step import main
if __name__ == '__main__':
    main()
