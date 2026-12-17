# Troubleshooting

First look at the motion gate; it usually says what is wrong:

```bash
ros2 topic echo /crx5ia/interpolation/state
```

## Build and environment

| Symptom | Fix |
| --- | --- |
| `Package 'dual_crx_control' not found` | Build succeeded? Source `install/setup.bash` in this terminal |
| Missing FANUC package or Xacro | Build and source `fanuc_driver` and `fanuc_description` (mock needs them too) |
| Missing or unloadable `_ruckig` | The native extension did not build, or the ROS/Python environment differs from the build |
| RViz does not open | No display: use `rviz:=false` |
| Recording folder not writable | Set `DUAL_CRX_RUNS_DIR` or `--output-dir` |

## Startup

| Symptom | Fix |
| --- | --- |
| Launch refuses: stack already running | Another launch on the same `ROS_DOMAIN_ID`. Stop it (`pgrep -a ros2_control_no`), or use another domain for mock |
| All nodes hang silently, spawners print `Failed to acquire lock`, `ros2 node list` hangs | Stale Fast DDS shared-memory file. Find it with `find /dev/shm -maxdepth 1 -user $USER -name 'fastrtps_port*' -size 0 ! -name '*_el'`, check `fuser -v <file>`, stop the holders (often a stuck `ros2 daemon`), then delete it and its `sem.fastrtps_port<N>_mutex`. No reboot needed |
| `Payload check failed; the driver was not started` | Controller schedule differs from `config/payload.yaml` ([details](hardware/fanuc_controller_status.md#payload-schedule-check)) |
| `Cannot Execute TP program` | Pendant not in AUTO, alarm active, pendant ON, or a TP program running ([details](hardware/fanuc_controller_status.md#launch-fails-or-motion_possible-stays-false)) |
| A newly started script gets its first data 1–3 s late; `check_hardware.py` warns `slow discovery` | UDP receive buffer not set on this PC ([setup](setup/pc_setup.md#udp-receive-buffer)) |
| Feedback of both arms stops for 0.33 s when a node starts: `joint feedback stale` on both arms, limiter `DEGRADED`, then `ACTIVE` again; `check_hardware.py` warns `fastdds_shm_fix` | Fast DDS without the shared-memory fix, or a process started before it was installed ([setup](setup/pc_setup.md#fast-dds-shared-memory-fix)) |
| `kill -INT` does not stop a launch started from a script | Background `&` without job control ignores SIGINT; use `set -m` ([details](usage/launch_files.md#starting-a-launch-from-a-script-or-agent)) |

## No motion

| Gate reason / symptom | Fix |
| --- | --- |
| `collision limiter WAITING` in mock | Mock has no force data: launch with `collision_force_limit:=false` |
| `collision limiter WARMUP` | Wait about 3 s |
| `collision limiter TRIPPED` | Force exceeded 20 N. Clear the contact, stop senders, restart the launch ([details](safety/ros_collision_limiter.md)) |
| `joint feedback stale` | Driver or `joint_state_broadcaster` down; check controllers (below) |
| `motion_possible=false`, `e_stopped`, `tp_enabled`, `in_error` | Fix on the pendant, reset, then restart the launch (or `auto_recover:=true`) ([details](safety/safety_overview.md#after-a-stop)) |
| `contact stop STOP` / `ESCP` | The controller's contact stop fired. Free the arm, reset ([details](safety/fanuc_dcs_contact_stop.md)) |
| Script waits for joint states | Launch running? Same `ROS_DOMAIN_ID` in both terminals? |
| Keyboard does not enable | Launch with `method:=ruckig` (default); keep the keyboard terminal window focused; release movement keys before `e` |
| Keyboard exits with `No module named 'Xlib'` / `DISPLAY is not set` | `sudo apt install python3-xlib`; run it in a terminal on the X11 desktop, not over SSH |
| Stream ended with `MOTN-606` | Override was changed on the pendant during streaming. Restart the launch |
| `FAULT`, launch shut down | Arm lagged far behind the command (tracking monitor). Check for collision, payload, or too aggressive motion |
| Interpolator log: `every q+v+a target for … s was joined late` | The command is off the targets' trajectory (overshoot or lag; the motion gate stays `ACTIVE`). The targets need more than the jerk or acceleration limit, or the stream lost targets while using most of the jerk limit ([#10](https://github.com/MSC-UCB/dual_crx_control/issues/10)). Lower the targets' jerk (amplitude × (2π/period)³ for a sine), or check the target stream for gaps |
| Interpolator log: `Output tick … ms after the previous one` | The interpolation node (a normal-priority Python process) stalled for more than 20 ms; the command lags its targets by that much until they are joined again. Check CPU load |

## Missing force data

The launch starts `force_torque_sensor_broadcaster` for each arm. Check
`/crx5ia/{left,right}/force_torque_sensor_broadcaster/wrench`. Real force data needs
`mock:=false`. All-zero force on a real arm is suspicious: check the payload schedule.

## Useful commands

```bash
ros2 control list_controllers -c /crx5ia/left/controller_manager
ros2 control list_controllers -c /crx5ia/right/controller_manager
ros2 topic echo /crx5ia/left/joint_states --once
ros2 topic echo /crx5ia/collision_force_limiter/state --once
ros2 topic echo /crx5ia/left/fanuc_gpio_controller/robot_status_ext --once   # alarm code
pgrep -a ros2_control_no                                                      # leftover drivers
```
