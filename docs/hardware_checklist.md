# Real-robot checklist

Use this to confirm that both CRX arms work before an experiment, or after
something changed (controller settings, payload, network, driver or this package).
Steps go from no risk to more risk; stop at the first step that fails.

- Steps 0 to 2 are read-only and never move the robot.
- **Before every step that moves the robot (3 and later), confirm on site that the
  workspace is clear and someone is at the hardware E-stop.** `Ctrl+C` is not an
  emergency stop.
- Use one command source at a time. Stop teleoperation and other motion senders first.
- Every step that saves output writes a folder `runs/<YYYYmmdd_HHMMSS>_<script>/`
  in this package (git-ignored), so the results of one session sort together.

Source ROS and the workspace in every terminal:

```bash
source /opt/ros/jazzy/setup.bash
source <workspace>/install/setup.bash
```

## 0. Before starting ROS

| Check | Expected |
| --- | --- |
| No other stack running: `pgrep -af "ros2 launch\|ros2_control_node"` | No output |
| Pendant mode on both controllers | AUTO, teach pendant switch OFF, alarms reset, no TP program running |
| Network | `ping 192.168.2.100` (left) and `ping 192.168.1.100` (right) answer |
| Payload schedules: `ros2 run dual_crx_control check_payload.py` | Exit code 0; schedule in [config/payload.yaml](../config/payload.yaml) shows `OK` |

`check_payload.py` uses RMI, which accepts one client, so run it only while no
launch is connected. Physical launches repeat this check and refuse to start on a
mismatch (see [controller_status.md](controller_status.md#payload-schedule-check)).

## 1. Read-only status (no motion control)

Terminal 1:

```bash
ros2 launch dual_crx_control dual_arm.launch.py mock:=false read_only:=true rviz:=false
```

Terminal 2, with the arms still and untouched:

```bash
ros2 run dual_crx_control check_hardware.py
```

It only subscribes, listens for 3 s, prints one line per check, saves
`report.txt`/`report.json` to `runs/<time>_check_hardware/`, and exits 1 on any FAIL.

| Check | Pass | If not |
| --- | --- | --- |
| `connection` | connected | Network, IP, driver log |
| `e_stopped`, `in_error`, `tp_enabled` | all `false` | Release E-stop / read `error_code` and reset / TP switch OFF |
| `drives_powered` | `true` | Servo power off: reset alarms |
| `motion_possible` | INFO `false` is expected in read-only mode | — |
| `joint_states`, `wrench` | OK: at least 50 Hz, newest sample under 0.5 s old | Controller or broadcaster not active |
| `still` | OK: under 0.1° joint travel | Someone moved the arm, or it is drifting |
| `force` | OK: every axis under 10 N at rest; WARN if all exactly 0 | Contact or cable pull; payload schedule; sensor data |
| `controller` (INFO) | `gen_override`, `speed_clamp_limit` as expected (both clamps were set to 1000 on 2026-12-10) | Compare with the pendant |

Compare `joints_deg` with the pendant's joint positions if in doubt (ROS J3 =
pendant J3 + pendant J2). Stop the read-only launch (`Ctrl+C`) before step 2.

## 2. Motion launch, still no motion

Terminal 1:

```bash
ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false
```

Wait until the log shows the collision limiter `ARMED` and `Interpolation ACTIVE`
(about 3 s of warmup after the drivers connect). Terminal 2:

```bash
ros2 run dual_crx_control check_hardware.py --expect-motion
```

Pass: everything from step 1, plus `motion_possible=true` on both arms,
`global/limiter` `ARMED` and `global/interpolation` `ACTIVE`. If `motion_possible`
stays false, see [controller_status.md](controller_status.md#diagnosing-a-failed-motion-launch).
Keep this launch running for steps 3 to 5.

## 3. Move to the default pose (motion)

Confirm site safety first. Preview, then execute:

```bash
ros2 run dual_crx_control move_to_default_pose.py                         # prints targets only
ros2 run dual_crx_control move_to_default_pose.py --execute --rate 100    # --rate = launch input_rate_hz
```

Pass: the log ends with `Both arms reached default pose; finished.` (within 0.5°,
held for 1 s, by default) and exit code 0. The target is [config/initial_pose.yaml](../config/initial_pose.yaml).

## 4. Small joint motion with recording (motion)

Confirm site safety first. One joint, one arm at a time, 1° amplitude:

```bash
ros2 run dual_crx_control joint_sine.py --arms left --joint 1 --amplitude-deg 1 \
  --period 4 --duration 8 --rate 100      # press ENTER when prompted
```

Repeat with `--arms right`, and with other joints if needed. Each run saves its
recordings and `report.html` to `runs/<time>_joint_sine/`; open the report in a browser.

Pass: the report verdict is 通过 (pass): the interpolator never left `ACTIVE`, the
limiter stayed `ARMED`, no controller alarm, the arm returned to its start, and
feedback follows the target smoothly with no overshoot or oscillation.

To check sudden starts and stops (for example after changing the acceleration or jerk
limits), use the step test, starting small and increasing the step one run at a time:

```bash
ros2 run dual_crx_control joint_step.py --arms left --joint 1 --step-deg 0.5 \
  --hold 2 --repeats 3 --rate 100
```

Its report lists each step's delay, rise time, overshoot, peak acceleration and peak
force. Stop increasing the step once the peak force approaches the 20 N limiter
threshold; free motion alone can trip it.

## 5. Tracking delay (offline)

```bash
ros2 run dual_crx_control analyze_latency.py runs/<time>_joint_sine/joints.csv
```

It prints delay, correlation and gain per joint and saves
`runs/<time>_analyze_latency/latency.json`. Reference from 2026-12-11: about
90 ms delay (mostly the controller), gain about 0.99, with clamps at 1000. A much
larger delay, or a gain clearly above 1 (overshoot), means something changed;
compare `speed_clamp_limit` and the interpolation settings.

## 6. Optional safety functions

Only when these are what changed, and only with the E-stop at hand:

- Collision limiter: with the launch from step 2, push the TCP gently until one
  force axis exceeds 20 N. Expected: `TRIPPED` on `/crx5ia/collision_force_limiter/state`,
  both arms stop and stay stopped until the launch restarts. See
  [Collision force stop](../README.md#collision-force-stop).
- Stream recovery (`auto_recover:=true`): enable and disable the teach pendant,
  reset, and expect the gate to return to `ACTIVE`. See [motion_gate.md](motion_gate.md).
- FANUC DCS contact stop (pendant: DCS > Collaborative robot): measure the force at
  which it triggers. With the read-only launch from step 1 (nothing can move the arm):

  ```bash
  ros2 run dual_crx_control check_contact_stop.py --arms left --limit-n <pendant limit N>
  ```

  Keep the arm untouched for the 1 s baseline, then push it by hand, slowly
  increasing the force, until `contact_stop_mode` goes SAFE -> STOP; release, wait
  for SAFE, repeat; `Ctrl+C` ends. Push at the same point in the same direction each
  time: CRX computes the external force from the joint torques, so the contact point
  changes the result. The script only subscribes. Each trigger prints the force
  estimate (driver wrench, flange frame) just before STOP, the peak before it and
  8 Hz / 4 Hz low-pass values; `runs/<time>_check_contact_stop/` gets wrench.csv,
  events.csv, summary.json, summary.txt and force.png. It exits 2 if the contact stop
  is not enabled (DSBL/NONE).

## Starting a launch from a script or agent

`Ctrl+C` in an interactive terminal always works. A launch started **in the
background from a script, `bash -c '...'`, a `( ... )` subshell or an automation
tool** is different: a shell without job control starts `&` commands with SIGINT
(and SIGQUIT) ignored, and every launched node inherits that. `kill -INT <pid>`
then does nothing, and the FANUC `ros2_control_node`s keep the RMI connection.
`setsid`, `nohup` or `trap - INT` do not undo it. Sending SIGTERM to `ros2 launch`
instead stops the launch but left both `ros2_control_node`s running
(measured 2026-12-11).

Enable job control before the `&`, then stop with SIGINT to the launch PID:

```bash
set -m                                    # job control: '&' keeps SIGINT
ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false > launch.log 2>&1 &
LAUNCH_PID=$!
# ...
kill -INT "$LAUNCH_PID"                   # same as Ctrl+C: everything stops (about 1.3 s on hardware)
```

Where `set -m` is not possible, restore the default handler with a wrapper:

```bash
python3 -c "import os,signal,sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])" \
  ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false > launch.log 2>&1 &
```

To check a running launch: `grep SigIgn /proc/<pid>/status`. SIGINT is ignored
when the last hex digit is 2, 3, 6, 7, a, b, e or f (for example `0000000000000006`). When looking for leftovers from a
script, match the process name (`pgrep -a ros2_control_no`; names are cut to 15
characters), not `pgrep -f <pattern>`, which also matches the calling shell whose
command line contains the pattern.

## Afterwards

Stop all launches (`Ctrl+C`) and confirm with `pgrep -af ros2_control_node` that
none is left; a forgotten hardware launch keeps the RMI connection and mixes topics
with later mock runs. The session's reports and recordings are in `runs/`, sorted
by time.
