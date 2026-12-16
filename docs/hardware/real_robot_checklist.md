# Real-robot checklist

Use this before an experiment, or after anything changed (controller settings,
payload, network, driver, this package). Steps go from no risk to more risk; **stop
at the first step that fails.**

- Steps 0–2 never move the robot.
- **Before steps 3 and later: workspace clear, someone at the hardware E-stop.**
  `Ctrl+C` is not an emergency stop.
- One command source at a time. Stop teleoperation and other senders first.
- Results of each step go to `runs/<time>_<script>/` and sort together.

Source ROS and the workspace in every terminal.

## 0. Before starting ROS

| Check | Expected |
| --- | --- |
| Realtime scheduling set up ([README](../../README.md#first-realtime-scheduling)): `ulimit -r` | `99` |
| No other stack: `pgrep -af "ros2 launch\|ros2_control_node"` | No output |
| Pendant, both controllers | AUTO, teach pendant switch OFF, alarms reset, no TP program running |
| Network: `ping 192.168.2.100` (left), `ping 192.168.1.100` (right) | Both answer |
| Payload: `ros2 run dual_crx_control check_payload.py` | Exit code 0, schedule shows `OK` |

`check_payload.py` needs the controller's single RMI connection, so run it only
while no launch is connected.

## 1. Read-only status

```bash
# Terminal 1
ros2 launch dual_crx_control dual_arm.launch.py mock:=false read_only:=true rviz:=false
# Terminal 2, arms still and untouched
ros2 run dual_crx_control check_hardware.py
```

It waits for the first message of every stream (up to 5 s), listens for 3 s, prints
one line per check, saves a report and exits 1 on any FAIL.

| Check | Pass | If not |
| --- | --- | --- |
| `connection` | connected | Network, IP, driver log |
| `e_stopped`, `in_error`, `tp_enabled` | all `false` | Release E-stop / read `error_code` and reset / pendant switch OFF |
| `drives_powered` | `true` | Reset alarms |
| `motion_possible` | `false` is expected here | — |
| `joint_states`, `wrench` | ≥ 50 Hz, newest sample < 0.5 s old | Controller or broadcaster not active |
| `still` | < 0.1° joint travel | Someone moved the arm, or it drifts |
| `force` | every axis < 10 N at rest; WARN if all exactly 0 | Contact, cable pull, payload schedule |
| `controller` (info) | `speed_clamp_limit` 1000 | Compare with the pendant |
| `first_message` | all streams within 1 s | Set the [UDP receive buffer](../../README.md#first-udp-receive-buffer) |
| `fastdds_shm_fix` | installed version ends in `+shmfix1` | Install the [Fast DDS shared-memory fix](../../README.md#first-fast-dds-shared-memory-fix); restart processes started before it |

If in doubt, compare `joints_deg` with the pendant (ROS J3 = pendant J3 + pendant J2).
Stop this launch before step 2.

## 2. Motion launch, no motion yet

```bash
# Terminal 1
ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false
```

Wait for collision limiter `ARMED` and `Interpolation ACTIVE` in the log (about 3 s
after the drivers connect). The log must also show `Successful set up FIFO RT
scheduling policy` for both arms. Then:

```bash
ros2 run dual_crx_control check_hardware.py --expect-motion
```

Pass: everything from step 1, plus `motion_possible=true` on both arms, limiter
`ARMED`, interpolation `ACTIVE`. If `motion_possible` stays false, see
[fanuc_controller_status.md](fanuc_controller_status.md#launch-fails-or-motion_possible-stays-false).
Keep this launch running for steps 3–5.

## 3. Default pose (moves)

```bash
ros2 run dual_crx_control move_to_default_pose.py                         # preview
ros2 run dual_crx_control move_to_default_pose.py --execute --rate 100
```

Pass: ends with `Both arms reached default pose; finished.`, exit code 0.

## 4. Small joint motion (moves)

One arm, one joint, 1°:

```bash
ros2 run dual_crx_control joint_sine.py --arms left --joint 1 --amplitude-deg 1 \
  --period 4 --duration 8 --rate 100      # press Enter
```

Repeat with `--arms right` and other joints as needed. Open the run's `report.html`.

Pass: verdict 通过 (pass). That means the interpolator stayed `ACTIVE`, the limiter
stayed `ARMED`, no alarm, the arm returned to its start, and feedback follows the
target smoothly without overshoot.

To check sudden starts and stops (for example after changing acceleration or jerk
limits), use steps, starting small and growing one run at a time:

```bash
ros2 run dual_crx_control joint_step.py --arms left --joint 1 --step-deg 0.5 \
  --hold 2 --repeats 3 --rate 100
```

Stop increasing once the peak force in the report nears 20 N.

## 5. Tracking delay (offline)

```bash
ros2 run dual_crx_control analyze_latency.py runs/<time>_joint_sine/joints.csv
```

Normal: about 90 ms delay (mostly the controller), gain about 0.99. A much larger
delay, or gain clearly above 1 (overshoot), means something changed: compare
`speed_clamp_limit` and the interpolation settings.

## 6. Safety functions (optional)

Only when these are what changed, and with the E-stop at hand.

- **Collision limiter**: with the step 2 launch, push the TCP gently until one force
  axis passes 20 N. Expected: `TRIPPED` on `/crx5ia/collision_force_limiter/state`;
  both arms stop and stay stopped until relaunch.
  ([ros_collision_limiter.md](../safety/ros_collision_limiter.md))
- **Stream recovery** (`auto_recover:=true`): enable and disable the pendant, reset;
  the gate should return to `ACTIVE`. ([safety_overview.md](../safety/safety_overview.md#after-a-stop))
- **DCS contact stop**: measure the force at which it triggers, with the read-only
  launch from step 1 (nothing can move the arm):

  ```bash
  ros2 run dual_crx_control check_contact_stop.py --arms left --limit-n <pendant limit N>
  ```

  Leave the arm untouched for the 1 s baseline. Then push by hand, slowly harder,
  until `contact_stop_mode` goes SAFE → STOP. Release, wait for SAFE, repeat.
  `Ctrl+C` ends. Push at the same point and direction every time (the result depends
  on where you push). Each trigger prints the force just before the stop; the run
  folder gets the data and a plot. Exit code 2 means the contact stop is not
  enabled. ([fanuc_dcs_contact_stop.md](../safety/fanuc_dcs_contact_stop.md))

## Afterwards

Stop all launches (`Ctrl+C`) and check `pgrep -af ros2_control_node` shows nothing.
A forgotten real-robot launch keeps the robot connection and mixes its topics into
later mock runs.

To start launches from a script or agent, see
[launch_files.md](../usage/launch_files.md#starting-a-launch-from-a-script-or-agent).
