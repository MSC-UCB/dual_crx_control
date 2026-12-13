#!/usr/bin/env python3
"""Keyboard Cartesian Control (hold-to-move, Linux X11 desktop terminal).

Setup (in both terminals, from your ROS workspace):
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
Requires python-xlib (sudo apt install python3-xlib) and an X11 session:
not over SSH without X forwarding, not on Wayland.

Usage:
    # Terminal 1: software/mock bringup (method:=ruckig is the launch default)
    ros2 launch dual_crx_control dual_arm.launch.py mock:=true collision_force_limit:=false
    # Terminal 2: keyboard input; keys act only while THIS terminal window has focus
    ros2 run dual_crx_control keyboard_control.py
    # Optional slower speed:
    ros2 run dual_crx_control keyboard_control.py --ros-args -p speed_m_s:=0.01

Keys:
    1 / 2     Select left / right arm; always disarms.
    e         Enable selected arm at its CURRENT measured TCP pose
              (ignored while a movement key is held).
    w / s     Hold: world X + / -
    a / d     Hold: world Y + / -
    r / f     Hold: world Z + / -   (two axes together move diagonally at the same speed)
    Space     Disarm.
    q, Ctrl+C Exit and restore terminal settings.

Example: press 1, e, then hold w to move the left TCP along +X; release to stop.
The physical key state is polled from X11 at 50 Hz: motion starts on press and stops
on release, with no OS auto-repeat delay. Each 50 Hz cycle with a key held sends one
target speed_m_s / 50 ahead, carrying joint positions only (no target velocity or
acceleration); Ruckig (method=ruckig required) blends consecutive targets into a
continuous motion and comes to rest at the last one, about 60 ms after release.
Keys held when the program starts or when focus returns do not count as presses.
Focus loss disarms. No automatic initial-pose move. Targets keep the orientation
captured at enable. Control points are left_tcp / right_tcp, NOT the flanges.

Parameters (ROS --ros-args -p name:=value):
    speed_m_s=0.033             Held-key TCP speed; maximum 0.1 m/s.
    state_timeout=0.25          Feedback age limit, seconds.
    max_joint_step=0.03         Maximum per-target joint change, radians.
    max_joint_velocity=0.5      Target increment / 0.02 s limit, rad/s.
    tracking_tolerance=0.1      Maximum target-to-feedback joint error, radians.
    robot_description=''       Otherwise read transient-local /crx5ia/robot_description.

Safety:
    Focus is tracked per X11 top-level window: other tabs of the same terminal
    window count as focused. Use a dedicated terminal window.
    No Cartesian displacement radius is enforced around the enable position.
    Use ONE command source only; stop other teleop/motion publishers first.
    Start in mock. No collision checking or certified safety stop is provided.
    Space, switching arms and exit do NOT cancel an accepted Ruckig trajectory:
    it can finish the last target before holding. Use the hardware emergency stop
    when needed. The unselected arm receives no new targets from this program.
    Joint-space interpolation does not guarantee a straight TCP path or constant
    orientation between endpoints. Invalid/stale feedback disarms; press e again
    after resolving the cause. Limits are experimental, not safety certification.
"""

from dual_crx_control.teleop.keyboard import main


if __name__ == '__main__':
    main()
