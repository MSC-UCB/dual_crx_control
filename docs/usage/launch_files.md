# Launch files and options

| Launch file | Use |
| --- | --- |
| `dual_arm.launch.py` | Main entry point, both arms |
| `single_arm.launch.py` | One arm only (`prefix:=left_` or `right_`) |
| `dual_arm_readonly.launch.py` | Legacy read-only launch. Prefer `dual_arm.launch.py read_only:=true` |

A launch starts the drivers, the force/torque and joint-state broadcasters, the
position controllers, the 500 Hz interpolator, the collision limiter and RViz. On
physical arms it also starts the controller status reader
([fanuc_controller_status.md](../hardware/fanuc_controller_status.md)). **It sends no motion by
itself**; run a motion script or teleoperation in another terminal.

## Mock vs. physical

| | `mock:=true` (default) | `mock:=false` |
| --- | --- | --- |
| Robot | Simulated, starts at [config/initial_pose.yaml](../../config/initial_pose.yaml) | Real, starts where it is |
| Force data | None, so pass `collision_force_limit:=false` | Real controller estimate |
| Status reader, payload check | Not started | Started |

## Main options

| Option | Default | Meaning |
| --- | --- | --- |
| `mock` | `true` | Simulated or real arms |
| `read_only` | `false` | Connect without motion control: no interpolator, no limiter. Safe for status checks |
| `rviz` | `true` | Open RViz |
| `left_robot_ip`, `right_robot_ip` | `CRX_LEFT_ROBOT_IP`, `CRX_RIGHT_ROBOT_IP` environment variables | Set for each selected real controller |
| `method` | `ruckig` | Interpolation: `ruckig`, `quintic`, `cubic`, `linear` ([interpolation_methods.md](../reference/interpolation_methods.md)) |
| `input_rate_hz` | `100.0` | Rate your motion sender publishes at. Match it to the script's `--rate` |
| `gc_freeze` | `true` | Experimental. Freeze existing Python objects in the standalone interpolator at startup |
| `ruckig_target_timeout` | 3 input periods | Ruckig: seconds without a new target before a target in motion brakes to rest |
| `acceleration_limit_fraction`, `jerk_limit_fraction` | `1.0`, `0.333` | Fraction of the controller's limit table |
| `collision_force_limit` | `true` | ROS force limiter ([ros_collision_limiter.md](../safety/ros_collision_limiter.md)) |
| `collision_force_threshold_n` | `20.0` | Limiter threshold per force axis, N |
| `collision_force_lowpass_hz` | `100.0` | Limiter low-pass filter; 100 is practically unfiltered, 0 off |
| `auto_recover` | `false` | Restart Stream Motion automatically after a controller reset ([details](../safety/safety_overview.md#after-a-stop)) |
| `payload_schedule`, `payload_check` | from `config/payload.yaml`, `true` | Payload schedule check ([details](../hardware/fanuc_controller_status.md#payload-schedule-check)) |
| `out_cmd_interp_buff_target` | `8` | Driver command buffer; each entry adds about 2 ms delay |

Explicit launch arguments override the environment. Mock runs need no addresses.
MSC Lab addresses and cabling are in [lab-infra](https://github.com/MSC-UCB/lab-infra/blob/main/docs/fanuc-crx5ia-sharpa-workspace/network.md#addresses-and-routes) **(Private doc · MSC-UCB GitHub organization membership required)**.

Full list: `ros2 launch dual_crx_control dual_arm.launch.py --show-args`.

## Experimental garbage collection option

Both launches and the standalone interpolator enable `gc_freeze` by default.
Pass `gc_freeze:=false` at launch to opt out. The interpolator calls `gc.freeze()`
once before spinning and `gc.unfreeze()` before destroying the node. Automatic
collection stays on for new objects. Cycles involving frozen objects can remain
live until shutdown. Three [dual-arm J3 hardware trials](https://github.com/MSC-UCB/dual_crx_control/issues/16#issuecomment-7827506277)
passed with this setting. These short runs do not establish long-term memory
stability or guarantee a 2 ms deadline.

Exiting the interpolator process releases its memory. Both launches shut down
the entire stack if the interpolator exits. To start with fresh process memory,
stop motion safely, stop the launch, then start it again. The new process
freezes its own startup objects unless you opt out. No robot controller or PC
reboot is needed.

With either setting, the process owns a single-threaded ROS executor and
shuts it down before destroying the node. This releases pending callbacks
when a shutdown signal invalidates the ROS context.

Joint test runs record `interpolation.gc_freeze` in `run.json`. Motion checks
record the flag in the suite fingerprint without changing baseline matching.

## Rules

- One stack per ROS domain. Both launch files refuse to start if a
  `controller_manager` or `joint_interpolation` node already exists, in mock too
  (a mock and a real stack on the same domain would share every `/crx5ia` topic).
  For a parallel mock, use another `ROS_DOMAIN_ID`.
- If `ros2_control_node` or `interpolation_node` exits, the whole launch shuts down.
- To change launch options, stop the launch and start it again.

## Single arm

```bash
ros2 launch dual_crx_control single_arm.launch.py prefix:=left_ mock:=true rviz:=false collision_force_limit:=false
```

- Only the selected arm exists: driver, controllers, URDF/TF, RViz and feedback.
  Nothing is faked for the other arm.
- `/crx5ia/joint_targets` accepts that arm's six joints. A target that includes the
  other arm is rejected.
- The collision limiter stops the selected arm.
- `control:=` can start a sender with the launch:

  | `control` | Starts |
  | --- | --- |
  | `none` (default) | Nothing; run a sender yourself |
  | `cartesian` | Cartesian sine from the measured pose (`move_to_initial:=true` approaches the initial pose first) |
  | `admittance` | Hand-guiding GUI. Needs the limiter `ARMED`, so it does not enable in plain mock |

- Senders started by hand default to both arms. Tell them which arm is active:

  ```bash
  ros2 run dual_crx_control cartesian_sine.py --rate 100 --no-move-to-initial --ros-args -p 'active_arms:=[left]'
  ros2 run dual_crx_control cartesian_circle.py --rate 100 --no-move-to-initial --ros-args -p 'active_arms:=[left]'
  ros2 run dual_crx_control admittance_hand_guiding.py --ros-args -p 'active_arms:=[left]'
  ```

  `joint_sine.py` / `joint_step.py` take `--arms left`. `keyboard_control.py` selects
  its arm with keys `1`/`2`. `facing_circle.py` needs both arms.

## Starting a launch from a script or agent

`Ctrl+C` in an interactive terminal always works. A launch started in the
background (`&`) **from a script, `bash -c`, a subshell or an automation tool**
ignores SIGINT, so `kill -INT` does nothing and the drivers keep the robot
connection. `kill` (SIGTERM) stops `ros2 launch` but can leave the
`ros2_control_node`s running.

Enable job control before `&`, then stop with SIGINT:

```bash
set -m                                    # makes '&' keep SIGINT
ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false > launch.log 2>&1 &
LAUNCH_PID=$!
# ...
kill -INT "$LAUNCH_PID"                   # same as Ctrl+C
```

Where `set -m` is not possible, use a wrapper that restores SIGINT:

```bash
python3 -c "import os,signal,sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])" \
  ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false > launch.log 2>&1 &
```

- Check a running launch: `grep SigIgn /proc/<pid>/status`. SIGINT is ignored if
  the last hex digit is 2, 3, 6, 7, a, b, e or f.
- Find leftovers with `pgrep -a ros2_control_no` (process names are cut to 15
  characters). `pgrep -f <pattern>` also matches your own shell.

## Robot model

Arm base placements and TCP offsets are in
[urdf/dual_crx.urdf.xacro](../../urdf/dual_crx.urdf.xacro). Each TCP is 0.035 m
along its `ee_mount` X axis. Check that they match the real installation before
Cartesian motion. `scripts/setup/calibrate_arm_bases.py` estimates the right base
relative to the left from paired TCP measurements (replace its example points; it
only prints the result).
