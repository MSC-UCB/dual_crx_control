# Dual CRX Control

ROS 2 Jazzy control for two FANUC CRX-5iA arms: a 500 Hz joint interpolator and the
protection around it (motion gate, collision force limiter, joint and derivative
limits). Its only motion input is `/crx5ia/joint_targets`.

**This is the lowest layer: control and safety only.** Application-level control
(admittance, teleoperation retargeting, task logic, learning) belongs in separate
packages that send targets here; do not add it to this one
([scope](docs/reference/code_layout_and_tests.md#scope)). Test trajectories,
keyboard jogging and recordings with HTML reports are included for bring-up.

Order: [one-time PC setup](#one-time-pc-setup) → [install](#install-and-build) →
[mock](#quick-start-mock-no-robot) → [real robots](#real-robots). All commands are
for a Linux or WSL Bash terminal.

![Dual CRX control system overview](docs/images/robot_overview.png)

## Safety

Read this before moving a real robot.

- **`Ctrl+C` is not an emergency stop.** It only stops sending new targets.
  Whenever the robot may move, someone must stand at the hardware E-stop and the
  workspace must be clear.
- **There is no collision checking.** A clean mock run or IK check does not mean
  the real path is free (other arm, table, hand). Check the path yourself and start
  small (1° joint amplitude, 1–2 cm Cartesian).
- **One control launch and one motion sender at a time.** Stop teleoperation and
  other scripts before starting another.
- **Wait for `ACTIVE` before sending motion:**
  `ros2 topic echo /crx5ia/interpolation/state` shows `ACTIVE`, or `WAIT: <reason>`.
- **After an E-stop, alarm or pendant use**, stop every motion sender, then restart
  the launch ([details](docs/safety/safety_overview.md#after-a-stop)). A sender
  still publishing moves the arm again as soon as the stream is back.
- **Do not change the general override** on the pendant while ROS controls the arm
  (MOTN-606 ends the stream).

Protection layers: hardware E-stop, FANUC DCS contact stop, ROS collision limiter
(20 N), motion gate ([how they work together](docs/safety/safety_overview.md)).

## One-time PC setup

Do these once per PC, before installing. What each does, checks and undo:
[docs/setup/pc_setup.md](docs/setup/pc_setup.md).

At MSC Lab, check the [workstation setup record](https://github.com/MSC-UCB/lab-infra/blob/main/docs/fanuc-crx5ia-sharpa-workspace/network.md#workstation-setup) **(Private doc · MSC-UCB GitHub organization membership required)**
before repeating system-wide setup.

**1. Realtime scheduling** for the 500 Hz loop. Then **log out and back in**
(`ulimit -r` prints `99`).

```bash
sudo groupadd realtime
sudo usermod -aG realtime $USER
printf '%s\n' \
  '@realtime soft rtprio 99' '@realtime soft priority 99' '@realtime soft memlock unlimited' \
  '@realtime hard rtprio 99' '@realtime hard priority 99' '@realtime hard memlock unlimited' \
  | sudo tee /etc/security/limits.d/99-realtime.conf
```

**2. UDP receive buffer**, so newly started nodes get data at once.

```bash
echo 'net.core.rmem_default=4194304' | sudo tee /etc/sysctl.d/60-ros2-udp-receive-buffer.conf
sudo sysctl --system
```

**3. Fast DDS shared-memory fix**, against 0.33 s feedback stalls of both arms.
Affects all users of the PC: stop every ROS process first (ask other users).

```bash
wget https://github.com/MSC-UCB/dual_crx_control/releases/download/fastdds-2.14.7-shmfix1/ros-jazzy-fastrtps_2.14.7-1noble.20260911.035053+shmfix1_amd64.deb
sha256sum ros-jazzy-fastrtps_*shmfix1_amd64.deb   # must print 0f741511378ab70360bb2019d7707f1f342e79f8f76e6d06b5fccbc90cf65757
sudo dpkg -i ros-jazzy-fastrtps_*shmfix1_amd64.deb
sudo apt-mark hold ros-jazzy-fastrtps
ros2 daemon stop   # every user who has used ROS on this PC runs this once
```

Check: every launch logs `Successful set up FIFO RT scheduling policy` once per arm,
and `check_hardware.py` reports `first_message` and `fastdds_shm_fix` as OK.

## Install and build

Install ROS 2 Jazzy, `colcon`, `rosdep` and Git LFS. Put this package and the
official FANUC packages in the same workspace:

```bash
sudo apt install git-lfs && git lfs install
cd <workspace>/src
# this package: <workspace>/src/dual_crx_control
git clone https://github.com/FANUC-CORPORATION/fanuc_description.git
git clone --recurse-submodules https://github.com/FANUC-CORPORATION/fanuc_driver.git

cd <workspace>
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to dual_crx_control
```

**In every new terminal:**

```bash
cd <workspace>
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## Quick start (mock, no robot)

**Terminal 1**: both simulated arms, the interpolator and RViz (`rviz:=false`
without a display). The mock has no force data, so the limiter is turned off.

```bash
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=true rviz:=true collision_force_limit:=false input_rate_hz:=50.0
```

![Dual CRX in RViz](docs/images/robot_in_riviz.png)

**Terminal 2**: a 1° sine on J1 of both arms (`--rate` matches `input_rate_hz`).
Press Enter when asked.

```bash
ros2 run dual_crx_control joint_sine.py \
  --arms left right --joint 1 --amplitude-deg 1 --period 4 --duration 10 --rate 50
```

Recordings and `report.html` go to `runs/<time>_joint_sine/`. `Ctrl+C` during the
motion ramps back to the start; a second `Ctrl+C` stops sending at once
([details](docs/usage/motion_scripts.md)).

## Real robots

Set `CRX_LEFT_ROBOT_IP` and `CRX_RIGHT_ROBOT_IP` in every terminal used for real hardware.
At MSC Lab, use the [workspace addresses](https://github.com/MSC-UCB/lab-infra/blob/main/docs/fanuc-crx5ia-sharpa-workspace/network.md#addresses-and-routes) **(Private doc · MSC-UCB GitHub organization membership required)**.
Follow the [real-robot checklist](docs/hardware/real_robot_checklist.md) before motion.

1. Pendant on both controllers: AUTO mode, teach pendant switch OFF, alarms reset,
   no TP program running.
2. Read-only check (cannot move the robot):
   ```bash
   ros2 launch dual_crx_control dual_arm.launch.py mock:=false read_only:=true rviz:=false
   ros2 run dual_crx_control check_hardware.py      # second terminal
   ```
3. Motion launch. Wait for
   limiter `ARMED` and interpolation `ACTIVE` in the log:
   ```bash
   ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false
   ```
4. With the E-stop at hand: `move_to_default_pose.py --execute --rate 100`, then
   `check_motion.py` (quick tier, about 2.5 min; `--tier standard` after a
   configuration change).

The launch checks the controller's payload schedule against
[config/payload.yaml](config/payload.yaml) and refuses to start on a mismatch
([details](docs/hardware/fanuc_controller_status.md#payload-schedule-check)).

## Common tasks

| Task | Command (after a launch is running) | Docs |
| --- | --- | --- |
| Move both arms to the default pose | `ros2 run dual_crx_control move_to_default_pose.py --execute --rate 100` | [Motion scripts](docs/usage/motion_scripts.md) |
| Check all joints of both arms (judged, pass/fail) | `ros2 run dual_crx_control check_motion.py` | [Checklist step 4](docs/hardware/real_robot_checklist.md#4-joint-motion-check-moves) |
| Joint sine / step test | `joint_sine.py`, `joint_step.py` | [Motion scripts](docs/usage/motion_scripts.md) |
| Cartesian sine / circle | `cartesian_sine.py`, `cartesian_circle.py`, `facing_circle.py` | [Motion scripts](docs/usage/motion_scripts.md) |
| Keyboard jogging | launch with `method:=ruckig` (default), then `keyboard_control.py` | [Interactive control](docs/usage/interactive_control.md) |
| Hand guiding GUI | `admittance_hand_guiding.py` | [Interactive control](docs/usage/interactive_control.md) |
| External teleoperation | publish a one-point `JointTrajectory` to `/crx5ia/joint_targets` | [Interactive control](docs/usage/interactive_control.md) |
| One arm only | `single_arm.launch.py prefix:=left_` | [Launch files](docs/usage/launch_files.md) |
| Live force plot | `live_wrench.py` | [Recordings and reports](docs/usage/recordings_and_reports.md) |

All launch options: `ros2 launch dual_crx_control dual_arm.launch.py --show-args`.
All script options: `ros2 run dual_crx_control <script> --help`.

## Documentation

| Topic | Document |
| --- | --- |
| **Usage** | |
| Launch files, options, single arm, starting from scripts | [docs/usage/launch_files.md](docs/usage/launch_files.md) |
| Test trajectories, default pose, initial pose | [docs/usage/motion_scripts.md](docs/usage/motion_scripts.md) |
| Keyboard, hand guiding, external teleoperation | [docs/usage/interactive_control.md](docs/usage/interactive_control.md) |
| Recordings, reports, latency, live force | [docs/usage/recordings_and_reports.md](docs/usage/recordings_and_reports.md) |
| **Setup** | |
| One-time PC setup: what, why, checks, undo | [docs/setup/pc_setup.md](docs/setup/pc_setup.md) |
| **Real robots** | |
| Step-by-step real-robot checklist | [docs/hardware/real_robot_checklist.md](docs/hardware/real_robot_checklist.md) |
| Controller status, override, payload check, alarms | [docs/hardware/fanuc_controller_status.md](docs/hardware/fanuc_controller_status.md) |
| Troubleshooting | [docs/troubleshooting.md](docs/troubleshooting.md) |
| **Safety** | |
| Protection layers, what to do after a stop | [docs/safety/safety_overview.md](docs/safety/safety_overview.md) |
| FANUC DCS contact stop | [docs/safety/fanuc_dcs_contact_stop.md](docs/safety/fanuc_dcs_contact_stop.md) |
| ROS collision force limiter | [docs/safety/ros_collision_limiter.md](docs/safety/ros_collision_limiter.md) |
| Motion gate (when commands are sent) | [docs/safety/motion_gate.md](docs/safety/motion_gate.md) |
| **Reference** | |
| ROS topics and data flow | [docs/reference/ros_topics.md](docs/reference/ros_topics.md) |
| Interpolation methods and limits | [docs/reference/interpolation_methods.md](docs/reference/interpolation_methods.md) |
| Code layout, tests, dev tools | [docs/reference/code_layout_and_tests.md](docs/reference/code_layout_and_tests.md) |
