# Dual CRX Control

ROS 2 tools for controlling two FANUC CRX-5iA arms: joint and Cartesian trajectories, keyboard control, external teleoperation, and motion recording. Start with mock hardware and RViz before configuring a connection to physical robots.

For a first run, follow **Setup and build** and **Quick start** below. All commands use a **Linux or WSL Bash terminal**, not Windows Command Prompt or PowerShell.

## Setup and build

The project targets ROS 2 Jazzy. Install ROS 2, `colcon`, `rosdep`, and Git LFS first.

Download the official [FANUC ROS 2 driver](https://github.com/FANUC-CORPORATION/fanuc_driver) and robot descriptions into the same workspace:

```bash
sudo apt install git-lfs
git lfs install
cd <workspace>/src
git clone https://github.com/FANUC-CORPORATION/fanuc_description.git
git clone --recurse-submodules https://github.com/FANUC-CORPORATION/fanuc_driver.git
```

The official driver's `main` branch targets ROS 2 Jazzy. See [package.xml](package.xml) for the remaining dependencies.

Place this package in the `src` directory of a ROS workspace, for example:

```text
~/ros2_ws/
└── src/
    ├── dual_crx_control/
    └── ... FANUC driver and description packages, unless already installed
```

The commands below assume that the package is located at `<workspace>/src/dual_crx_control`. Replace `<workspace>` with the root directory of your ROS workspace.

Run these commands from the workspace root:

```bash
cd <workspace>
source /opt/ros/jazzy/setup.bash
# If FANUC packages are built in another workspace, source its install/setup.bash here.
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to dual_crx_control
source install/setup.bash
ros2 pkg executables dual_crx_control
```

The last command should list executables such as `joint_sine.py`, `keyboard_control.py`, and `interpolation_node`. If the FANUC dependencies cannot be resolved, obtain and build the corresponding driver and description packages first; they are not included in this repository.

**In every new terminal, prepare the environment before running commands:**

```bash
cd <workspace>
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## Dual-arm bringup

[`dual_arm.launch.py`](launch/dual_arm.launch.py) is the main entry point for controlling both CRX arms. It starts both robot drivers, joint-state and force/torque broadcasters, position controllers, the shared 500 Hz joint interpolator, the collision force limiter, and RViz. By default, it uses **mock hardware** and **Ruckig waypoint interpolation**. Starting this launch does not send motion targets; run a motion program separately to publish targets to `/crx5ia/joint_targets`. For physical robots, set `mock:=false` and configure `left_robot_ip` and `right_robot_ip`.

In mock mode, pass `collision_force_limit:=false`: the mock wrench cannot arm the
collision limiter, so the [motion gate](#motion-gate) would stay in `WAIT`.

```bash
ros2 launch dual_crx_control dual_arm.launch.py mock:=true rviz:=true collision_force_limit:=false
```

List all available options:

```bash
ros2 launch dual_crx_control dual_arm.launch.py --show-args
```

## Single-arm bringup

Select the only active arm with `prefix:=left_` or `prefix:=right_`:

```bash
# Left arm only
ros2 launch dual_crx_control single_arm.launch.py prefix:=left_ mock:=true rviz:=false collision_force_limit:=false

# Right arm only
ros2 launch dual_crx_control single_arm.launch.py prefix:=right_ mock:=true rviz:=false collision_force_limit:=false
```

The default `control:=none` starts the control stack without sending motion targets.
Only the selected arm's driver, controllers, feedback subscriptions and command
publishers are created. The shared `/crx5ia/joint_targets` interface accepts that
arm's six joints; targets containing the inactive arm are rejected as a whole.
All four interpolation methods (`linear`, `cubic`, `ruckig`, `quintic`) support this
mode. Public joint feedback contains only the selected six joints.

The world URDF and TF contain only the selected arm, with its original base
calibration and TCP offset. RViz shows that arm and the table; use `rviz:=true`
to open it. No model or feedback is fabricated for the inactive arm. The default
dual-arm launch still includes both arms. Global ROS topics such as `/tf`,
`/rosout`, and `/parameter_events` are expected.

Choose one optional control program when starting the launch:

```bash
# Two-panel admittance GUI; the inactive panel is disabled. Click Enable to guide.
# Admittance requires the collision limiter, so in mock the interpolator stays in
# WAIT unless a synthetic wrench is published (as test/test_single_arm_launch.py does).
ros2 launch dual_crx_control single_arm.launch.py prefix:=right_ mock:=true rviz:=false control:=admittance

# Automatically start a Cartesian sine motion from the measured pose.
ros2 launch dual_crx_control single_arm.launch.py prefix:=left_ mock:=true rviz:=false collision_force_limit:=false control:=cartesian
```

The launch passes `active_arms` to every selected control node. Cartesian input
rate follows `input_rate_hz`; admittance runs at 100 Hz, so use `input_rate_hz:=100.0`
(the default) with admittance. `move_to_initial:=true` enables an initial approach
to `config/initial_pose.yaml` before the launch's Cartesian sine motion; its default
is `false`. Admittance retains the force limiter and waits for `ARMED`.
The single-arm software mock initializes its wrench sensor to zero; physical
sensor readings are never overridden.

For custom trajectories, start with `control:=none`, then run **one** sender in
another sourced terminal. Explicitly select the same arm; independently started
nodes otherwise retain their dual-arm defaults:

```bash
ros2 run dual_crx_control cartesian_sine.py --rate 100 --no-move-to-initial --ros-args -p 'active_arms:=[left]'
ros2 run dual_crx_control cartesian_circle.py --rate 100 --no-move-to-initial --ros-args -p 'active_arms:=[left]'
ros2 run dual_crx_control admittance_hand_guiding.py --ros-args -p 'active_arms:=[left]'
```

`facing_circle` / `face_each_other` requires both arms and rejects single-arm
configuration. Other motion entry points retain their existing selection behavior;
this launch's `active_arms` support applies to the Cartesian sine/circle and
admittance programs above.

### Keyboard jogging with a single arm

Start the single-arm stack with `method:=quintic` and `control:=none`, then run the
keyboard program separately in an interactive terminal. Source the workspace in
both terminals. The keyboard program uses the same quintic method as the launch
default.

```bash
# Terminal 1: right-arm software mock, without an automatic motion sender
ros2 launch dual_crx_control single_arm.launch.py \
  prefix:=right_ mock:=true rviz:=false collision_force_limit:=false \
  method:=quintic input_rate_hz:=100.0 control:=none

# Terminal 2: keep this terminal focused for keyboard input
ros2 run dual_crx_control keyboard_control.py
```

Press `2`, then `e`, then `w` separately to select the right arm, enable jogging
at its measured pose, and request one positive world-X step. For the left arm,
use `prefix:=left_` and press `1` before `e`. Keys `w/s`, `a/d`, and `r/f` jog
world X, Y, and Z; Space disarms and `q` exits. Disarming does not cancel a target
already accepted by the interpolator. Run only one motion sender at a time.

The keyboard program defaults to the left arm and does not use `active_arms`.
It loads the arms present in the URDF and checks feedback only for the selected
arm, so the other arm being offline
does not prevent jogging. Selecting the inactive arm and pressing `e` reports
`stale/missing feedback` and leaves control disarmed. It still subscribes to both
arms' `joint_states`, so the inactive arm's topic can appear with a subscriber
and no publisher; this does not start that arm's driver or generate feedback.


## Dual Arm Quick start: a small joint motion in mock mode

Mock startup uses [config/initial_pose.yaml](config/initial_pose.yaml):

| Arm | J1–J6, ROS / URDF degrees |
| --- | --- |
| Left | `0, 30, -30, 0, 60, 0` |
| Right | `-90, -30, 210, 0, -60, 0` |

`mock:=false` uses measured hardware state and does not apply this initial pose.
Starting a motion script separately can command an initial approach.

![Dual CRX control system overview](docs/images/robot_overview.png)

### Terminal 1: start the control system

```bash
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=true rviz:=true method:=quintic input_rate_hz:=50.0 collision_force_limit:=false
```

This starts both simulated arms, their controllers, the interpolation node, and RViz. Wait for the controllers to finish starting before sending motion commands. Use `rviz:=false` if a graphical display is unavailable.

![Dual CRX rviz overview](docs/images/robot_in_riviz.png)

### Terminal 2: send a trajectory

After sourcing the environment as shown above, run:

```bash
ros2 run dual_crx_control joint_sine.py \
  --arms left right --joint 1 --amplitude-deg 1 \
  --period 4 --duration 10 --rate 50
```

Press **Enter** when prompted. Both arms move J1 around their current measured positions with a 1-degree sine amplitude and a 4-second period. The amplitude ramps up over the first second and back down over the last second of `--duration 10`, so the motion starts and ends at rest and finishes exactly at the start pose; the initial and final holds add to the total runtime.

When the motion finishes, the script saves its recordings and an HTML report (see [Recording and analysis](#recording-and-analysis)). The control system in terminal 1 stays running.

To interrupt the motion, press `Ctrl+C` in terminal 2: the sine ramps down to the start pose over `--ramp-time`. A second `Ctrl+C` stops sending targets at once and the interpolator holds its last target. To end the mock session, then press `Ctrl+C` in terminal 1.

Run only one control launch and one motion-command source for the same pair of arms. Both launch files refuse to start when a `controller_manager` for the same arm or the `joint_interpolation` node is already running on the ROS domain, for mock as well as physical launches; use a different `ROS_DOMAIN_ID` for a parallel mock. Stop the current command source before trying another mode below. If changing launch files or launch settings, stop the previous launch first.

## Collision force stop

`dual_arm.launch.py` enables `collision_force_limiter` by default. If either arm's
`|Fx|`, `|Fy|`, or `|Fz|` exceeds **20 N**, it requests a stop of **both CRX arms**,
deactivates their hardware to close Stream Motion, and stays latched until launch
is restarted. It does not stop Sharpa finger motion. Only two options are exposed:

```bash
ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false \
  collision_force_limit:=true collision_force_threshold_n:=20.0
```

Both feedback streams, controllers, hardware and stop services must be ready,
followed by a 3-second warmup. **Wait for `ARMED` before starting motion.** This
warmup ignores force thresholds, not an entire scripted move to an initial pose.
The interpolator rejects targets until the limiter is `ARMED` (see
[motion gate](#motion-gate)). Missing/invalid force data or a
0.2-second feedback dropout only emits a warning; it does not stop either arm.
After arming, this sets `DEGRADED`: valid incoming samples still trigger the force
threshold stop, and fresh valid data on both sides restores `ARMED` without warmup.
Unavailable samples cannot be checked for force overload. Startup waits without
a shutdown deadline. Read-only mode does not start the limiter. Timing values are internal constants.

Inspect `/crx5ia/collision_force_limiter/state` (`std_msgs/msg/String`): `WAITING`,
`WARMUP`, `ARMED`, `DEGRADED`, `TRIPPED`, or `STOP_FAILED`. Stop failures or unexpected limiter
exit shut down the enclosing launch. Normal successful trips leave it running;
clear the contact and stop external command publishers before restarting.

For ordinary mock demonstrations without synthetic force feedback, use
`collision_force_limit:=false`: mock wrench may be NaN and cannot arm the limiter.
Do not infer sensor validity from an all-zero real-hardware wrench either; verify
the FANUC force sensor/protocol and payload configuration. This software stop is
not a hardware emergency stop, and real stopping latency has not been measured.
The controller's force estimate also changes during free motion: a J1 sine of
±5° at a 1.2 s period read up to 10–11 N with no contact (±10° at 1.8 s: 6 N;
J4 ±10° at 1.2 s: 3–5 N), against ±0.1 N at rest. Faster J1 motion can therefore
trip the 20 N limit (measured 2026-12-11).
See [design and validation](docs/collision_force_limiter.md).

## Motion gate

The 500 Hz interpolator publishes commands only while every input is ready. Its
state is latched on `/crx5ia/interpolation/state` (`std_msgs/msg/String`), for
example `ACTIVE` or `WAIT: left e_stopped`:

| State | Meaning |
|---|---|
| `WAIT` | Nothing is published and targets are rejected. Reasons follow the colon. |
| `ACTIVE` | Targets are accepted. The first target starts from the measured joints. |
| `STOPPING` | A software input failed; the reference decelerates to rest, then `WAIT`. |
| `FAULT` | Tracking error too large; the node exits and the launch shuts down. |

The gate requires fresh joint feedback (0.1 s), joint limits from
`/crx5ia/robot_description`, the collision limiter in `ARMED` (unless
`collision_force_limit:=false`), an active `forward_position_controller`, and on physical arms a fresh
`robot_status` (0.5 s) with `motion_possible` and no error, e-stop or enabled
teach pendant. A controller-side failure drops to `WAIT` at once; after it clears,
the gate reopens from the measured position, so the arm never jumps back to an
old target. Targets within 1° of a URDF joint limit are rejected, and every output
step is limited to 1.5 × max velocity × 2 ms. Motion scripts wait for `ACTIVE`;
`ros2 topic echo /crx5ia/interpolation/state` shows why the gate is closed.

If the launch's `ros2_control_node` or `interpolation_node` exits, the whole launch
shuts down. See [docs/motion_gate.md](docs/motion_gate.md).

After the teach pendant is enabled or an e-stop is pressed, the controller ends
Stream Motion; after RESET the gate stays in `WAIT` until the launch is restarted.
With `auto_recover:=true` (off by default), the stream restarts automatically
2 s after the controller is reset, unless the collision limiter has tripped.
Starting Stream Motion sets the override back to 100 %, so it need not be
adjusted by hand after using the pendant; changing it while ROS controls the arm
raises MOTN-606 and ends the stream. Any motion sender still publishing then moves the arm
again.

## Admittance hand guiding GUI

Start your existing `dual_arm.launch.py` or `bimanual_system.launch.py` with motion
control enabled (`read_only:=false`) and the collision limiter enabled. Then,
after sourcing ROS and this workspace in another terminal:

```bash
ros2 run dual_crx_control admittance_hand_guiding.py
```

The single script opens independent left/right panels. Both start **Disabled**.
Stop other arm command scripts, wait for fresh feedback and collision limiter
`ARMED`, then Enable either arm. Use **Apply M / D** to update that arm's six gains;
values must be finite and positive and pass the integration stability check.
Gain changes are smoothed. Disable clears virtual velocity and stops new targets;
the underlying interpolator may finish its last accepted segment before holding.
Re-enable initializes from the current measured pose. Closing the window disables
both arms and shuts down only this GUI node, leaving the control launch running.

Edits in the input fields are submitted only when **Apply M / D** is clicked for
the corresponding arm. **Accepted M/D** shows the target parameters accepted by
the controller; **In use M/D** shows the parameters currently used in calculations.
While enabled, parameters update smoothly with a 0.3 s time constant, reaching
about 95% of the change in 0.9 s. While disabled, applied parameters take effect
immediately. Input errors are displayed separately, and successful applications
also print the accepted M and D for that arm in the terminal. Parameters persist
only for the current GUI process.

The admittance model is `M * dv/dt + D * v = F_effective` (K=0). M primarily
affects acceleration and deceleration; D primarily affects steady-state velocity
under a constant external force, with `v = F_effective / D` when unsaturated.
The default translational force deadband is 1.5 N, the velocity limit is 0.10 m/s,
and the acceleration limit is 0.25 m/s². Once these limits are reached, further
reductions in M or D may not noticeably change the response.
M and D must both be positive, and D/M must not exceed 100 s⁻¹ on any axis.
Changing parameters does not automatically clear a Fault or enable the arm.

**Individual axis selection:** Use each axis's **Enable axis** checkbox; do not
disable an axis by setting M or D to zero. To guide along x only, select x and
deselect y, z, rx, ry, and rz. All input fields must still contain valid positive
M and D values. Axis selections are submitted immediately, disabling that arm
and clearing its virtual velocity. Wait for the robot to stop before clicking
Enable for the arm again; the downstream interpolator may still finish targets
it has already accepted. The other arm's selection and state are unaffected.
The GUI displays the `Selected flange axes` actually accepted by the controller.
Enable is unavailable when all axes are deselected.

These selections refer to the flange's local Cartesian axes, not world axes or
the J1–J6 joints. With only x selected and all three rotational axes disabled,
the target orientation stays fixed and the end effector moves along the flange
x direction captured when the arm was enabled. This direction may have world
x/y/z components and typically requires multiple robot joints to move together.
If rotational axes are also enabled, the translation directions rotate with the
target flange orientation. Axis selection constrains the end-effector targets
generated by admittance; actual motion remains subject to IK, interpolation,
and robot tracking errors. Selections persist only for the current GUI process.

The Fault checks for target-to-measured position errors above 2 cm and orientation
errors above 5° have been removed. Neither translational nor rotational tracking
errors trigger disabling anymore. The torque deadband is 0.06 N·m for each of
the three rotational axes.

The operation point is **`left_fanuc_flange` / `right_fanuc_flange`**, matching the
current wrench labels. FK and IK use that same link; no wrench transform or tare
is applied. Verify the actual force axes and torque origin match these labels
before hardware use. Rotation is about the flange origin, so an offset TCP moves
with it. This controls CRX arms only, not Sharpa fingers.

The existing inputs are each arm's `force_torque_sensor_broadcaster/wrench`
(`WrenchStamped`), `joint_states` (`JointState`), and the shared
`/crx5ia/robot_description` (`String`). Cartesian poses stay inside the script;
validated IK targets go to **`/crx5ia/joint_targets` (`JointState`)** and the existing
interpolator. No Cartesian pose topics or new controller are required.

All starting values are at the top of
[admittance_hand_guiding.py](scripts/teleop/admittance_hand_guiding.py):

- M = `[20,20,20,1,1,1]`, D = `[100,100,100,10,10,10]`, K = 0.
  Axis order is x/y/z/rx/ry/rz; M uses kg and kg·m², D uses N·s/m and Nm·s/rad.
- Per-axis 8 Hz low-pass and continuous deadband of 1.5 N / 0.06 Nm.
- Per-axis velocity limits 0.10 m/s / 0.5 rad/s, also capped by linear/angular
  norms; acceleration limits 0.25 m/s² / 1.0 rad/s² per axis.
- Joint-target limits: 0.06 rad per update and 1.0 rad/s per joint,
  with the velocity capped further by each joint's URDF limit.
- 100 Hz control with measured dt and SE(3) integration; 20 Hz GUI; 0.5 s enable
  ramp. Keep launch `input_rate_hz:=100.0` in sync if changing the script rate.
- 0.10 s feedback timeouts; joint limits,
  bounded IK, and dt guards. A local fault stops that arm's targets. The existing
  20 N collision limiter can still stop **both** arms.

The deadband makes a raw 10 N input correspond to about 0.085 m/s in the ideal
unsaturated model. Tune limits, gains, frame names and timing in the settings
section; no additional launch options are needed. Tkinter requires `python3-tk`
and a working graphical display. Mock wrench may be NaN, so plain mock bringup
cannot Enable hand guiding without a synthetic force source. The isolated mock
test supplies one; do not publish synthetic wrench into a physical robot domain.

Mock/GUI tests (no physical driver; run from this package directory):

```bash
ADMITTANCE_ROS_MOCK=1 ADMITTANCE_GUI_TEST=1 \
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 \
  python3 -m pytest -q test/test_admittance_hand_guiding.py
```

Omit `ADMITTANCE_GUI_TEST=1` when no display is available. See
[implementation notes](docs/admittance_hand_guiding_plan.md) for the remaining
physical validation limits. The GUI has not been tested with enabled hardware.

## Read force/torque (wrench)

With `dual_arm.launch.py mock:=false` running, source ROS and the workspace in
another terminal. The wrench broadcasters start automatically. Run either command
below to read an arm (Ctrl+C stops the display):

```bash
# Left arm
ros2 topic echo /crx5ia/left/force_torque_sensor_broadcaster/wrench geometry_msgs/msg/WrenchStamped
# Right arm
ros2 topic echo /crx5ia/right/force_torque_sensor_broadcaster/wrench geometry_msgs/msg/WrenchStamped
```

`wrench.force` is in N; `wrench.torque` is in N·m. These commands only subscribe
to feedback and do not send motion commands.

## Read FANUC controller status

With `mock:=false` (including `read_only:=true`), `dual_arm.launch.py` and
`single_arm.launch.py` also start the FANUC driver's `fanuc_gpio_controller` for
each physical arm. It is configured by
[config/robot_status_gpio.yaml](config/robot_status_gpio.yaml) without IO or
register topics, so it claims no command interfaces and only reports status.
It is not started in mock mode.

```bash
# Left arm (replace left with right for the other arm)
ros2 topic echo /crx5ia/left/fanuc_gpio_controller/robot_status --once
ros2 topic echo /crx5ia/left/fanuc_gpio_controller/connection_status --once
ros2 topic echo /crx5ia/left/fanuc_gpio_controller/robot_status_ext --once
```

| Field | Expected before streaming motion |
| --- | --- |
| `tp_enabled` | `false`: teach pendant switch is OFF |
| `in_error` | `false`: no active alarm |
| `e_stopped` | `false` |
| `motion_possible` | `true`: the ROS driver has motion control |

If the driver cannot start with motion control (for example `Cannot Execute TP
program`), start with `read_only:=true` to read this status without motion
control. Check the teach pendant: AUTO mode, alarms reset, pendant OFF, and no
running or paused TP program.

The controller also exposes the FANUC driver's services, such as
`~/switch_control_state`, `~/set_bool_io` and `~/set_payload_value`. Launching
it calls none of them; call them only deliberately. See
[docs/controller_status.md](docs/controller_status.md) for all fields, alarm
codes, the pre-motion checklist and implementation notes.

### Payload schedule check

The FANUC driver selects a payload schedule on every connect (also with
`read_only:=true`), overriding the pendant. Physical launches therefore first read
the schedule from each controller and compare it with
[config/payload.yaml](config/payload.yaml) (default: Sharpa hand, schedule 2, 1.30 kg).
On a mismatch the launch exits before the driver starts and lists schedules 1-10.
`payload_schedule:=N` selects another schedule (still checked);
`payload_check:=false` skips the check with a warning. To inspect schedules
with ROS stopped, run `ros2 run dual_crx_control check_payload.py`. See
[docs/controller_status.md](docs/controller_status.md#payload-schedule-check).

## Choose a control mode

| Task | Launch | Command source |
| --- | --- | --- |
| Run predefined trajectories | `dual_arm.launch.py` | One of the trajectory scripts below |
| Move a TCP with the keyboard | `dual_arm.launch.py method:=quintic` | `keyboard_control.py` |
| Connect an external teleoperation program | `dual_arm.launch.py` | Publish `JointState` to `/crx5ia/joint_targets` |

### Return both arms to the default position

The target positions come from [config/initial_pose.yaml](config/initial_pose.yaml),
using the same left/right joint angles shown in the quick start. In terminal 1,
start the control system with quintic interpolation and a 100 Hz input rate
(the launch defaults):

```bash
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=true rviz:=true collision_force_limit:=false method:=quintic input_rate_hz:=100.0
```

For physical arms, use `mock:=false` with the configured robot IP addresses.
Stop any other motion-command source, then run this in terminal 2 after sourcing
the workspace environment. The script is run directly from the source tree:

```bash
cd <workspace>
# Preview the target joint angles without sending motion commands.
python3 src/dual_crx_control/scripts/setup/move_to_default_pose.py

# Move both arms to the default position at a 100 Hz target publishing rate.
python3 src/dual_crx_control/scripts/setup/move_to_default_pose.py --execute --rate 100
```

With `--execute`, motion starts when feedback and the interpolator are ready.
The planned move takes at least 5 seconds, with default speed and acceleration
limits of 10 deg/s and 20 deg/s². The script exits after both arms settle at the
target. It uses joint interpolation without collision planning; check the path
before execution. `Ctrl+C` stops publishing, while the downstream interpolator
retains its last target.

### Predefined trajectories

Use these examples with the **50 Hz** launch from the quick start. Run one at a time.

```bash
# Left-arm J1 smooth sine motion; press Enter when prompted.
ros2 run dual_crx_control joint_sine.py --arms left --joint 1 --amplitude-deg 1 --period 4 --duration 10 --rate 50

# Left-arm J1 step test: +1 degree and back, 3 times, holding each level for 2 seconds.
ros2 run dual_crx_control joint_step.py --arms left --joint 1 --step-deg 1 --hold 2 --repeats 3 --rate 50

# Both TCPs oscillate along world X with 0.02 m amplitude for 2 cycles.
ros2 run dual_crx_control cartesian_sine.py --axis x --amplitude-m 0.02 --period 4 --cycles 2 --rate 50

# Both TCPs trace a circle in the XY plane with a 0.02 m radius.
ros2 run dual_crx_control cartesian_circle.py --plane xy --radius-m 0.02 --direction ccw --period 8 --cycles 1 --rate 50

# Facing TCPs trace circles; inspect the pose and placement in mock mode first.
ros2 run dual_crx_control facing_circle.py --plane xz --radius-m 0.1 --direction cw --period 3 --cycles 10 --rate 50
```

The Cartesian scripts **start automatically when ready**. By default, they first approach the shared [config/initial_pose.yaml](config/initial_pose.yaml) positions:

| Arm | J1–J6, ROS / URDF degrees |
| --- | --- |
| Left | `0, 30, -30, 0, 60, 0` |
| Right | `-90, -30, 210, 0, -60, 0` |

A small trajectory amplitude therefore does not imply a small total move from the current pose. `joint_sine.py` and `joint_step.py` instead start from the current measured joints, without this initial-pose move (use `move_to_default_pose.py` first if needed). The `joint_sine.py` default amplitude is 20 degrees; explicitly set a small amplitude for initial trials, as in the examples. `joint_sine.py` is smooth at both ends; sudden starts and stops are tested separately with `joint_step.py`, whose step size is limited to 5 degrees unless `--allow-large-step` is given.

Use `--help` when you need the full argument list. The most common options are the motion amplitude or radius, period, duration/cycle count, selected arm, publishing rate, and output directory. Cartesian scripts also accept ROS parameters through `--ros-args -p` and parameter files. Explicit CLI options take precedence for the same parameter.

```bash
ros2 run dual_crx_control joint_sine.py --help
ros2 run dual_crx_control cartesian_circle.py --help
```

The bundled [facing_circle_mock.yaml](config/facing_circle_mock.yaml) targets the `cartesian_circle` node. Load it with:

```bash
ros2 run dual_crx_control cartesian_circle.py --ros-args \
  --params-file "$(ros2 pkg prefix --share dual_crx_control)/config/facing_circle_mock.yaml"
```

This configuration uses a 0.2 m TCP gap, unlike the 0.02 m default of `facing_circle.py`. For detailed motion behavior, recording formats, and migration from older executable names, see [docs/motion_scripts.md](docs/motion_scripts.md).

### Keyboard TCP control

In terminal 1, launch with quintic interpolation (the launch default is Ruckig, so pass `method:=quintic`):

```bash
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=true rviz:=true collision_force_limit:=false method:=quintic input_rate_hz:=100.0
```

Quintic interpolation uses a fifth-degree polynomial with zero terminal velocity
and acceleration. The nominal input period is a minimum transition time; the
planner extends it when needed to respect velocity, acceleration, and jerk
limits. New targets preserve the current planned position, velocity, and
acceleration. Repeated identical targets do not restart the trajectory.
Keyboard input is checked at 50 Hz and sends a target only when a movement key is
accepted; interpolation continues at 500 Hz and holds the final target.
Ruckig mode/timeout arguments do not apply to quintic. See
[quintic interpolation and evaluation](docs/quintic_interpolation.md).

In terminal 2, start keyboard input and keep that terminal focused:

```bash
ros2 run dual_crx_control keyboard_control.py
```

| Key | Action |
| --- | --- |
| `1` / `2` | Select the left / right arm; selection disarms control |
| `e` | Enable control at the selected arm's current measured TCP pose |
| `w` / `s` | World X positive / negative |
| `a` / `d` | World Y positive / negative |
| `r` / `f` | World Z positive / negative |
| Space | Disarm and discard pending keyboard input |
| `q` / `Ctrl+C` | Exit |

For example, press `1`, then `e`, then `w` separately to move the left TCP one step along world +X. The default step is **1 mm**. There is no automatic move to an initial pose. Targets preserve the orientation captured when enabling control; holding a direction key uses the operating system's key repeat.

For a 0.5 mm step:

```bash
ros2 run dual_crx_control keyboard_control.py --ros-args -p step_m:=0.0005
```

The maximum step is 0.005 m. This mode requires `method:=quintic` and an interactive Linux/WSL terminal. Space, arm switching, and exit do not cancel the last target already accepted by the interpolator.

The keyboard program does not record automatically. To record a session, run the standalone recorder shown under **Recording and analysis** in another terminal.

### External teleoperation

External teleoperation publishes a generic, named `sensor_msgs/msg/JointState`
target stream. This package owns one fixed CRX5IA topic tree; use mock hardware
for headless testing.

```bash
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=true rviz:=false collision_force_limit:=false method:=quintic input_rate_hz:=100.0
```

The retargeting script connects to the same fixed `/crx5ia` topic tree:

```bash
.venv/bin/python scripts/run_crx_joint_teleop.py \
  --command-hz 20 --publish-hz 100 \
  --output-interpolation cubic --interpolation-horizon-ms 50
```

The target message contains `left_J1`–`left_J6` and `right_J1`–`right_J6` in
radians. The merged measured feedback is read from `/crx5ia/joint_states`. The core
interpolator publishes the accepted command stream at 500 Hz and holds the last
accepted target until a fresh target arrives. The legacy
`dual_arm_teleop.launch.py`, `teleop_bridge`, and `/teleop/*` topics
have been removed. External publishers must use the fixed `/crx5ia` interface.

| Fixed topic | Message type | Content |
| --- | --- | --- |
| `/crx5ia/joint_targets` | `sensor_msgs/msg/JointState` | One complete arm or both arms, by fixed joint name |
| `/crx5ia/joint_states` | `sensor_msgs/msg/JointState` | Merged measured feedback for both arms |
| `/crx5ia/interpolated_joint_commands` | `sensor_msgs/msg/JointState` | Core interpolated command stream |
| `/crx5ia/left/joint_states`, `/crx5ia/right/joint_states` | `sensor_msgs/msg/JointState` | Individual arm feedback |

Inspect the fixed stream with:

```bash
ros2 topic echo /crx5ia/joint_states --once
ros2 topic hz /crx5ia/joint_targets
ros2 topic hz /crx5ia/interpolated_joint_commands
```

## ROS topics

The canonical launch uses a namespace (default `crx5ia`). The paths below show
the default fully qualified names; remove the `/crx5ia` prefix when referring to
relative names inside a namespaced node.

| Topic | Type | Direction and purpose |
| --- | --- | --- |
| `/crx5ia/left/joint_states` | `sensor_msgs/msg/JointState` | Left driver feedback |
| `/crx5ia/right/joint_states` | `sensor_msgs/msg/JointState` | Right driver feedback |
| `/crx5ia/joint_states` | `sensor_msgs/msg/JointState` | Merged measured feedback |
| `/crx5ia/joint_targets` | `sensor_msgs/msg/JointState` | External or motion target input; one arm or both |
| `/crx5ia/interpolated_joint_commands` | `sensor_msgs/msg/JointState` | 500 Hz interpolated command stream |
| `/crx5ia/left/forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | Left controller command |
| `/crx5ia/right/forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | Right controller command |

Joint names are fixed as `left_J1`–`left_J6` and `right_J1`–`right_J6`. A normal
command follows:

```text
external publisher / motion script
        -> /crx5ia/joint_targets
        -> interpolation_node
        -> /crx5ia/left|right/forward_position_controller/commands
        -> arm driver
        -> /crx5ia/left|right/joint_states
        -> /crx5ia/joint_states
```

The interpolator publishes at 500 Hz. For linear/cubic modes, `input_rate_hz`
sets the expected input rate and interpolation horizon; it does not throttle the
target publisher. The launch default is `method:=ruckig` with
`ruckig_target_mode:=waypoint`. In both Ruckig modes a new target arrives no
earlier than `1/input_rate_hz` after it is planned (later when the limits require
it), so each target means "reach this one input period from now". Waypoint mode
plans each target to rest; it tolerates noisy or stepwise targets and does not
pass the last target when the stream stops. Stream mode passes through targets
with a velocity equal to the step divided by a whole number of input periods, so
set `input_rate_hz` to the publisher's rate; it lags less on clean streams but
amplifies target noise and overshoots when the stream stops. A target may also
carry the trajectory's own velocities in `JointState.velocity` (same joint order as
`position`); stream mode then uses them instead of the estimate, and the other modes
ignore them. `joint_sine.py --send-velocity` sends the sine's exact velocity. On
hardware this removed the jitter of the estimate at jerk 1.0 (where estimated
velocities made the arm track badly and once tripped the tracking fault), but at the
default jerk 0.333 it gave no gain: Ruckig is still asked for zero acceleration at
every target, which then dominates the lag. For quintic,
`input_rate_hz` sets the nominal minimum transition time; derivative limits
can extend that time. The Ruckig and quintic limits are one fixed set taken from
the controller's J519 Stream Motion table (full payload, most conservative bin).
`acceleration_limit_fraction` scales only the acceleration limit and
`jerk_limit_fraction` only the jerk limit; they default to 1.0 and 0.333 and accept
0 < f <= 1. The table is the Stream Motion alarm threshold, so 1.0 plans right up
to it. Tracking latency depends mostly on the jerk limit. On hardware (left J1,
2026-12-12) jerk 0.45 and above excited a ~10-14 Hz arm vibration: steps overshot,
the force estimate spiked to 40-65 N and the DCS contact stop (150 N limit) tripped;
0.35 and 0.4 were clean, so the default 0.333 keeps a margin. It costs about 40 ms
of extra latency on continuous waypoint streams compared with 1.0. Use `ros2 topic list`, `ros2 topic info <topic>`, and
`ros2 topic echo <topic> --once` to inspect a running system.

## Recording and analysis

Every run that saves something (recordings, plots, reports, smoke-test logs) creates its own folder `runs/<YYYYmmdd_HHMMSS>_<script>/` in this package, for example `runs/20261211_150312_joint_sine/`; names sort by start time. `runs/` is git-ignored. `--output-dir` (or the `output_dir` parameter) chooses another parent directory, and the environment variable `DUAL_CRX_RUNS_DIR` moves the default root. Trajectory runs contain, on normal completion or `Ctrl+C`:

- `joints.csv`: targets, interpolated commands, and feedback for each selected arm, with joint angles in radians.
- `left_joints.png` and `right_joints.png`: six-joint plots for the selected arms.
- Additional `axis_*` or `circle_*` CSV, PNG, and JSON files for Cartesian motion.

`joint_sine.py` and `joint_step.py` also write:

- `run.json`: settings, start pose, the interpolator's method and limit fractions, the force limiter threshold, and how the run ended.
- `wrench.csv`: force/torque of both arms (the force limiter stops both).
- `events.csv`: force limiter and interpolator state changes, controller alarms (`error_code`), and script events.
- `summary.json` and `report.html`: the verdict (pass / near a limit / stopped), maximum force, tracking lag and residual, peak velocity and acceleration against the controller table, and a step-response table for step tests. Open `report.html` in a browser; it is self-contained and works offline.

To regenerate a report, or to compare several runs on one page:

```bash
ros2 run dual_crx_control make_report.py runs/<time>_joint_step                   # rewrite in place
ros2 run dual_crx_control make_report.py runs/<A> runs/<B> runs/<C> -o compare.html
```

For keyboard control or another command source, start the standalone recorder and press `Ctrl+C` when finished to save its plots:

```bash
ros2 run dual_crx_control record_joint_streams.py   # -> runs/<time>_record_joint_streams/
```

The canonical `dual_arm.launch.py` does not start a recorder automatically. All recorders label sources as `target`, `interpolated`, and `feedback`.

To estimate the delay between interpolated commands and feedback, replace the CSV path with an actual recording:

```bash
ros2 run dual_crx_control analyze_latency.py \
  runs/<time>_joint_sine/joints.csv   # report: runs/<time>_analyze_latency/latency.json
```

CSV timestamps represent local publication or receipt times. The estimated delay includes feedback transport; it is not the robot's execution timestamp or a packet round-trip measurement. TCP traces are forward-kinematics estimates from joint feedback, not external tracking measurements.

## Physical robots

To check that both arms work before an experiment, follow the step-by-step
[real-robot checklist](docs/hardware_checklist.md): read-only status first
(`check_hardware.py`), then small recorded motions.

First prepare the FANUC driver configuration, network connections, and controller-side motion access. Then set `mock:=false` and specify the actual robot IP addresses:

```bash
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=false rviz:=false method:=quintic input_rate_hz:=50.0 \
  left_robot_ip:=192.168.2.100 right_robot_ip:=192.168.1.100
```

This starts drivers with motion control enabled and activates position controllers. Before sending trajectories, confirm that the modeled base placements and TCP offsets match the installation.

These settings are in [dual_crx.urdf.xacro](urdf/dual_crx.urdf.xacro). Each TCP currently has a 0.035 m offset along its `ee_mount` X axis. The relative arm placement reflects an existing installation and is not calibrated automatically.

The package does not provide complete link/tool collision checking. Successful mock execution or IK checks do not establish that a physical path is collision-free. `Ctrl+C` and keyboard Space stop new input; they are not hardware emergency stops. Use the installation's hardware emergency stop when an immediate stop is required.

There is also a `dual_arm_readonly.launch.py` using the driver's `motion_control=0` and `initial_controller=none` settings. It currently hard-codes the IP addresses above, physical hardware, and RViz. It does not expose the main launch's `mock` and related arguments; check its settings and driver support before use.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| `Package 'dual_crx_control' not found` | Confirm the build succeeded and source the workspace's `install/setup.bash` in the current terminal |
| Missing FANUC package or Xacro | Install/build and source both the driver and description packages; mock mode needs them too |
| Waiting for joint states or interpolation | Check that the launch is running, both controllers are active, and terminals use the same `ROS_DOMAIN_ID` |
| Keyboard control will not enable | Use `method:=quintic`, check for fresh feedback, and press the arm-selection key and `e` separately in an interactive terminal |
| RViz cannot open | Check the graphical display environment, or run mock mode with `rviz:=false` |
| Missing or unloadable `_ruckig` | Check that the native extension built successfully and that the active ROS/Python environment matches the build |
| Recording directory is not writable | Set `DUAL_CRX_RUNS_DIR`, `--output-dir`, or the recorder's `output_dir` to a writable location |
| `kill -INT` does not stop a launch started in the background from a script | A background `&` without job control ignores SIGINT; run `set -m` first. See [starting a launch from a script](docs/hardware_checklist.md#starting-a-launch-from-a-script-or-agent) |
| Missing wrench data | `dual_arm.launch.py` automatically activates `force_torque_sensor_broadcaster` for each arm; check `/crx5ia/{left,right}/force_torque_sensor_broadcaster/wrench` and controller status. Real force data requires `mock:=false`; no `wrench` launch option is needed |

Useful checks:

```bash
ros2 control list_controllers -c /crx5ia/left/controller_manager
ros2 control list_controllers -c /crx5ia/right/controller_manager
ros2 topic echo /crx5ia/left/joint_states --once
ros2 topic echo /crx5ia/right/joint_states --once
```

## Development and advanced tools

The main directories are `launch/` for startup configuration, `config/` for controller and trajectory parameters, `scripts/` for executable entry points (installed for `ros2 run`, except `scripts/dev/`, which holds source-only offline and mock development utilities), `src/dual_crx_control/` for reusable implementations, and `test/` for automated tests. Tests are offline or software-mock only and never connect to a robot; launch-level mock tests are opt-in through environment variables.

After building, run package tests from the workspace root:

```bash
colcon test --packages-select dual_crx_control
colcon test-result --verbose
```

All tests live in `test/` and are tracked in git. Until 2026-12-12, `CMakeLists.txt` also registered tests from a git-ignored local `tests/` directory (only when `tests/test_cartesian.py` existed); that block and the `tests/` ignore rule were removed. If you still have a local `tests/` directory, move any test you want to keep into `test/` and register it in `CMakeLists.txt`; otherwise it no longer runs, and git now shows it as untracked.

Run the following tools from the **package root**, after sourcing ROS and the built workspace:

```bash
# Software-only integration scenarios; no FANUC hardware driver is started.
ROS_DOMAIN_ID=177 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 scripts/dev/smoke_motion.py

# Show options for offline facing-circle placement search; no motion is published.
python3 scripts/dev/search_facing_circle.py --help
```

[scripts/setup/calibrate_arm_bases.py](scripts/setup/calibrate_arm_bases.py) estimates the right base placement relative to the left from paired TCP measurements. Replace its example measurement points before use. It prints the transform and fit errors without modifying the model.
