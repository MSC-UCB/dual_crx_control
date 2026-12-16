# Dual CRX Control

**Scope: this is the lowest layer, and it does only control and safety.**

- **In scope:** the ROS 2 Jazzy connection to two FANUC CRX-5iA arms, a 500 Hz joint
  interpolator, and the protection around it (motion gate, collision force limiter,
  joint and derivative limits). Its only motion input is `/crx5ia/joint_targets`.
- **Out of scope:** application-level control such as admittance / force control,
  teleoperation retargeting, task logic and learning. These live in separate
  packages that send targets to this one. Do not add them here.
- **Boundary:** higher-layer packages may import this one, never the reverse. Their
  checks are functional, not safety: this layer does not rely on them, and they do
  not change its thresholds or limits.

Also included, to bring up and test this layer: test trajectories, keyboard jogging,
and recordings with HTML reports. The admittance hand-guiding GUI predates this scope
and is planned to move to its own package, `dual_crx_admittance`
([#7](https://github.com/MSC-UCB/dual_crx_control/issues/7)).

**Start with the three one-time PC settings**:
[realtime scheduling](#first-realtime-scheduling), the
[UDP receive buffer](#first-udp-receive-buffer) and the
[Fast DDS shared-memory fix](#first-fast-dds-shared-memory-fix), to be done before
installing and testing. Then try everything in **mock mode** (no robot) first. All commands are for
a Linux or WSL Bash terminal.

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
  other scripts before starting another. A launch refuses to start if another
  stack already runs on the same ROS domain.
- **Wait for `ACTIVE` before sending motion.**
  `ros2 topic echo /crx5ia/interpolation/state` shows `ACTIVE`, or `WAIT: <reason>`
  telling you what blocks motion.
- **After an E-stop, alarm or pendant use**, Stream Motion ends and the launch must
  be restarted ([details](docs/safety/safety_overview.md#after-a-stop)). **Stop every motion sender first**: a sender that is still
  publishing moves the arm again as soon as the stream is back.
- **Do not change the general override** on the pendant while ROS controls the arm:
  it raises MOTN-606 and ends the stream.

Protection layers, from strongest to weakest ([how they work together, what to do after a stop](docs/safety/safety_overview.md)):

| Layer | What it does |
| --- | --- |
| Hardware E-stop | The only real emergency stop |
| FANUC DCS contact stop | Certified controller function; stops on joint torque (about 30–40 N at the tool with the current setting). [Details](docs/safety/fanuc_dcs_contact_stop.md) |
| ROS collision limiter | Software; stops both arms if any flange force axis exceeds 20 N, latched until relaunch. [Details](docs/safety/ros_collision_limiter.md) |
| Motion gate | The interpolator sends commands only while feedback, controller status and limiter are all OK. [Details](docs/safety/motion_gate.md) |

## First: realtime scheduling

Do this once per PC, **before installing and testing**. It lets the 500 Hz
`ros2_control` loop run with realtime priority. Without it the loop is an ordinary
thread: cycles are sometimes late, and the arm follows about 8 ms later
([#12](https://github.com/MSC-UCB/dual_crx_control/issues/12)). The setup does not
change the kernel or any driver.

```bash
sudo groupadd realtime
sudo usermod -aG realtime $USER
printf '%s\n' \
  '@realtime soft rtprio 99' '@realtime soft priority 99' '@realtime soft memlock unlimited' \
  '@realtime hard rtprio 99' '@realtime hard priority 99' '@realtime hard memlock unlimited' \
  | sudo tee /etc/security/limits.d/99-realtime.conf
```

**Log out and back in.** Check in a new terminal: `ulimit -r` prints `99`.

From then on every launch (mock or real) logs, once per arm:

```
Successful set up FIFO RT scheduling policy with priority 50
```

If it logs `Could not enable FIFO RT scheduling policy` instead, the setup is
missing or you have not logged in again. Fix that before testing on real robots.

## First: UDP receive buffer

Do this once per PC as well. It lets a newly started node (a script, a check,
teleoperation) get its data right away
([#13](https://github.com/MSC-UCB/dual_crx_control/issues/13)).

```bash
echo 'net.core.rmem_default=4194304' | sudo tee /etc/sysctl.d/60-ros2-udp-receive-buffer.conf
sudo sysctl --system
```

Check: `sysctl net.core.rmem_default` prints `4194304`. Restart any running launch;
the setting applies to processes started afterwards.

Why: when a node starts, every running node sends it the list of its topics and
services (about 190 in this launch). Linux's default 208 KB receive buffer drops part
of that burst, and Fast DDS repeats lost parts only once per second. The node then
receives its first `joint_states` 1–3 s late. Measured in mock over 16 node starts:

| | Default 208 KB | 4 MB |
| --- | --- | --- |
| UDP datagrams dropped per node start | 290–540 | 0 |
| First `joint_states` message after | 0.3–1.5 s | 0.2–0.5 s |

`check_hardware.py` reports this time as `global/first_message` and warns above 1 s.

## First: Fast DDS shared-memory fix

Do this once per PC as well, for all users of the PC at once. Without it, when a
node starts (a script, a check, teleoperation), the feedback of **both arms**
sometimes stops for 0.33 s: the gate goes `WAIT`, the limiter `DEGRADED`, and during
motion the interpolator brakes the arms to rest
([#14](https://github.com/MSC-UCB/dual_crx_control/issues/14)).

The cause is a bug in Fast DDS 2.14 (the ROS 2 Jazzy middleware): the first time a
process sends to another process over shared memory, it can wait 333 ms while
holding locks that the arm drivers need. Upstream fixed it in
[eProsima/Fast-DDS#6559](https://github.com/eProsima/Fast-DDS/pull/6559), but not
in the 2.14 releases that Jazzy uses. This repository provides the official
`ros-jazzy-fastrtps` 2.14.7 package with only `libfastrtps.so.2.14.7` rebuilt with
that fix (Ubuntu 24.04, amd64), version `2.14.7-1noble.20260911.035053+shmfix1`.

Stop all ROS processes on the PC first (`pgrep -a ros2; pgrep -a ros2_control_no`
also shows other users' processes; ask them before stopping anything). Then:

```bash
wget https://github.com/MSC-UCB/dual_crx_control/releases/download/fastdds-2.14.7-shmfix1/ros-jazzy-fastrtps_2.14.7-1noble.20260911.035053+shmfix1_amd64.deb
sha256sum ros-jazzy-fastrtps_*shmfix1_amd64.deb   # must print 0f741511378ab70360bb2019d7707f1f342e79f8f76e6d06b5fccbc90cf65757
sudo dpkg -i ros-jazzy-fastrtps_*shmfix1_amd64.deb
sudo apt-mark hold ros-jazzy-fastrtps
ros2 daemon stop
```

Every user who has used ROS on this PC runs `ros2 daemon stop` once; a process that
was started before the install keeps the old library until it restarts.

Check: `dpkg-query -W ros-jazzy-fastrtps` prints a version ending in `+shmfix1`,
and `check_hardware.py` reports `global/fastdds_shm_fix` as OK (it warns while the
fix is missing or a running process still uses the old library).

`apt-mark hold` keeps `apt upgrade` from replacing the package. Remove the hold
(`sudo apt-mark unhold ros-jazzy-fastrtps`, then `sudo apt install ros-jazzy-fastrtps`)
only once an official Jazzy release of Fast DDS contains the fix. To undo the fix,
remove the hold and install the official package again.

Measured on the real arms over 400 node starts, arms at rest:

| | Fast DDS 2.14.6 (official) | 2.14.7 + fix |
| --- | --- | --- |
| Both arms stalled (limiter `DEGRADED`) | 11 | 0 |
| 333 ms waits in the started nodes | 74 | 0 |
| First message 0.3–0.6 s after subscribing | 55 | 2 |

The 1° sine test tracks as before (delay 87–89 ms). Release with the package:
[fastdds-2.14.7-shmfix1](https://github.com/MSC-UCB/dual_crx_control/releases/tag/fastdds-2.14.7-shmfix1).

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

Check: `ros2 pkg executables dual_crx_control` lists `joint_sine.py`,
`interpolation_node` and others.

## Quick start (mock, no robot)

**Terminal 1**: start both simulated arms, the interpolator and RViz.

```bash
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=true rviz:=true collision_force_limit:=false input_rate_hz:=50.0
```

`collision_force_limit:=false` is needed in mock: the mock has no force data, so
the limiter would never arm and motion would stay blocked. Use `rviz:=false`
without a display. The launch itself sends no motion.

![Dual CRX in RViz](docs/images/robot_in_riviz.png)

**Terminal 2**: a 1° sine on J1 of both arms. Press Enter when asked.

```bash
ros2 run dual_crx_control joint_sine.py \
  --arms left right --joint 1 --amplitude-deg 1 --period 4 --duration 10 --rate 50
```

The motion starts and ends at rest at the start pose. The run saves recordings and
`report.html` to `runs/<time>_joint_sine/`. During the motion, `Ctrl+C` ramps
smoothly back to the start; a second `Ctrl+C` stops sending at once. Stop the
launch with `Ctrl+C` in terminal 1.

`--rate` should match the launch's `input_rate_hz` (default 100).

## Real robots

Follow the [real-robot checklist](docs/hardware/real_robot_checklist.md) before the first
motion of a session. In short:

1. Pendant on both controllers: AUTO mode, teach pendant switch OFF, alarms reset,
   no TP program running.
2. Read-only check (cannot move the robot):
   ```bash
   ros2 launch dual_crx_control dual_arm.launch.py mock:=false read_only:=true rviz:=false
   ros2 run dual_crx_control check_hardware.py      # second terminal
   ```
3. Motion launch (default IPs: left `192.168.2.100`, right `192.168.1.100`). Wait for
   limiter `ARMED` and interpolation `ACTIVE` in the log:
   ```bash
   ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false
   ```
4. With the E-stop at hand: `move_to_default_pose.py --execute --rate 100`, then
   small `joint_sine.py` runs.

The launch checks the controller's payload schedule against
[config/payload.yaml](config/payload.yaml) and refuses to start on a mismatch
([details](docs/hardware/fanuc_controller_status.md#payload-schedule-check)).

## Common tasks

| Task | Command (after a launch is running) | Docs |
| --- | --- | --- |
| Move both arms to the default pose | `ros2 run dual_crx_control move_to_default_pose.py --execute --rate 100` | [Motion scripts](docs/usage/motion_scripts.md) |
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
