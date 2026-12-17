# ROS topics and data flow

All topics live under the `/crx5ia` namespace. Joint names are fixed:
`left_J1`…`left_J6` and `right_J1`…`right_J6`, in radians.

## Command path

```text
motion script / teleoperation
   │  /crx5ia/joint_targets                 (JointTrajectory, one point, any rate)
   ▼
interpolation_node                          (500 Hz, motion gate)
   │  /crx5ia/left|right/forward_position_controller/commands
   ▼
FANUC driver (Stream Motion)
   │  /crx5ia/left|right/joint_states
   ▼
/crx5ia/joint_states                        (both arms merged)
```

## Motion

| Topic | Type | Content |
| --- | --- | --- |
| `/crx5ia/joint_targets` | `trajectory_msgs/JointTrajectory` | Input: one point (positions, optional velocities and accelerations), one complete arm or both arms |
| `/crx5ia/interpolated_joint_commands` | `sensor_msgs/JointState` | 500 Hz interpolated commands |
| `/crx5ia/left/forward_position_controller/commands` (and `right`) | `std_msgs/Float64MultiArray` | Command to the driver |
| `/crx5ia/joint_states` | `sensor_msgs/JointState` | Measured joints, both arms |
| `/crx5ia/left/joint_states` (and `right`) | `sensor_msgs/JointState` | Measured joints, one arm |
| `/crx5ia/robot_description` | `std_msgs/String` | URDF (latched); source of joint limits |

## State and safety

| Topic | Type | Content |
| --- | --- | --- |
| `/crx5ia/interpolation/state` | `std_msgs/String` | Motion gate: `ACTIVE`, `WAIT: <reasons>`, … ([motion_gate.md](../safety/motion_gate.md)) |
| `/crx5ia/collision_force_limiter/state` | `std_msgs/String` | `ARMED`, `TRIPPED`, … ([ros_collision_limiter.md](../safety/ros_collision_limiter.md)) |
| `/crx5ia/left/force_torque_sensor_broadcaster/wrench` (and `right`) | `geometry_msgs/WrenchStamped` | Force (N) and torque (N·m) estimate at the flange |
| `/crx5ia/left/fanuc_gpio_controller/robot_status` (and `right`) | `fanuc_msgs/RobotStatus` | Real arms only ([fanuc_controller_status.md](../hardware/fanuc_controller_status.md)) |
| `/crx5ia/left/fanuc_gpio_controller/robot_status_ext` (and `right`) | `fanuc_msgs/RobotStatusExt` | Real arms only: alarm code, override, … |

## Inspecting

```bash
ros2 topic list
ros2 topic echo /crx5ia/joint_states --once
ros2 topic hz /crx5ia/interpolated_joint_commands
ros2 control list_controllers -c /crx5ia/left/controller_manager
```
