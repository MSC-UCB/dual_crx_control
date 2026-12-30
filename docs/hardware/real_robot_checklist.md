# Real-robot checklist

Use this before an experiment, or after anything changed (controller settings,
payload, network, driver, this package). Steps go from no risk to more risk; **stop
at the first step that fails.**

- Steps 0–2 never move the robot.
- **Before steps 3 and later: workspace clear, someone at the hardware E-stop.**
  `Ctrl+C` is not an emergency stop.
- One command source at a time. Stop teleoperation and other senders first.
- Results of each step go to `runs/<time>_<script>/` and sort together.

Source ROS and the workspace in every terminal. Export `CRX_LEFT_ROBOT_IP` and
`CRX_RIGHT_ROBOT_IP` from your installation. See the [MSC Lab address table](https://github.com/MSC-UCB/lab-infra/blob/main/docs/fanuc-crx5ia-sharpa-workspace/network.md#addresses-and-routes) **(Private doc · MSC-UCB GitHub organization membership required)**.

## 0. Before starting ROS

| Check | Expected |
| --- | --- |
| Realtime scheduling set up ([setup](../setup/pc_setup.md#realtime-scheduling)): `ulimit -r` and `nice` in the launch terminal | `99` and `0`, respectively |
| No other stack: `pgrep -af "ros2 launch\|ros2_control_node"` | No output |
| Pendant, both controllers | AUTO, teach pendant switch OFF, alarms reset, no TP program running |
| Network: `ping -c 1 "$CRX_LEFT_ROBOT_IP"` and `ping -c 1 "$CRX_RIGHT_ROBOT_IP"` | Both answer |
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
| `first_message` | all streams within 1 s | Set the [UDP receive buffer](../setup/pc_setup.md#udp-receive-buffer) |
| `fastdds_shm_fix` | installed version ends in `+shmfix1` | Install the [Fast DDS shared-memory fix](../setup/pc_setup.md#fast-dds-shared-memory-fix); restart processes started before it |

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
Keep this launch running for steps 3–5. `check_motion.py` in step 4 repeats these
checks itself.

## 3. Default pose (moves)

```bash
ros2 run dual_crx_control move_to_default_pose.py                         # preview
ros2 run dual_crx_control move_to_default_pose.py --execute --rate 100
```

Pass: ends with `Both arms reached default pose; finished.`, exit code 0.

## 4. Joint motion check (moves)

`check_motion.py` runs every joint of both arms through small sines and steps on
the launch from step 2, and judges each run. Before every experiment, run the
`quick` tier. After a configuration change (interpolation settings, payload,
controller settings, driver), run `standard`.

```bash
ros2 run dual_crx_control check_motion.py --dry-run                 # plan and clearance, no motion
ros2 run dual_crx_control check_motion.py                           # quick, about 2.5 min
ros2 run dual_crx_control check_motion.py --tier standard           # about 47 min
```

It reads the rate and interpolation settings from the running nodes. Arms must be at
the default pose (step 3).

| Tier | Poses | Cases |
| --- | --- | --- |
| `quick` | default | Both arms together, per joint: 1° sine (4 s period), 1° step. Then all 12 joints in phase, 1° sine |
| `standard` | default, then the bent pose (upper arms leaning back, forearms down) | Each arm alone, per joint: sine 1°/4 s with positions only, then sines 5°/4 s, 5°/1.2 s, 0.5° at 2 Hz and 0.12° at 4 Hz with velocity and acceleration; steps 0.5°, 1°, 2°, 5°. Both arms together, per joint: sines 1°/4 s and 5°/4 s, steps 1° and 2°. All 12 joints in phase: sines 1°/4 s and 2°/2 s |

Nothing exceeds 5°, 30°/s or 4 Hz. Known characteristics are listed under `exclude` in
the configuration and reported as skipped with the reason: at present the J6 5° step,
because J6 settles slowly after it ([#15](https://github.com/MSC-UCB/dual_crx_control/issues/15)). `standard` moves to the bent pose and back to the
default pose with `move_to_default_pose.py`; it asks before each pose move unless
`--yes` is given.

Before any motion it checks:

- the gate is `ACTIVE` and the limiter `ARMED`;
- feedback is fresh;
- no other node publishes `/crx5ia/joint_targets`;
- `check_hardware.py --expect-motion` passes;
- the sweep of every case clears the table and the other arm, computed with forward
  kinematics.

A case that does not fit is skipped and the reason is written to the report. Steps
go to the side with more clearance. The hand size and table height in
[config/check_motion.yaml](../../config/check_motion.yaml) are **assumed values**
until `clearance.measured` is set to `true`, and the report says so.

**It stops everything** on a gate stop, a limiter trip, an alarm or contact stop, or
a failed child script, and then returns to the default pose if it can. When a run
reaches 15 N, the larger cases of that joint are skipped. Tracking failures are
recorded and the check continues. `Ctrl+C` stops the running case smoothly, then
ends the check.

Result: `runs/<time>_check_motion/report.html` (verdict, arm × joint grid, case table
linking to each run's own report) and `suite.json`. Exit code 0 pass (warnings
included), 1 fail or aborted, 2 preflight failed (nothing moved).

Checks measured on one arm (force, acceleration, return to start, other joints,
gaps, step overshoot and vibration, the baseline criteria) name the arm, for example
`left: return to start within 0.0559 deg`. In the grid, a two-arm case marks only the
arm that missed the limit. Checks of the whole case (gate, limiter, alarms, stack
warnings, a failed run, left/right difference) mark both arms.

Pass: verdict 通过 (pass), or 警告 (warning) after reading each warning. It means, for
every case:

- the gate stayed `ACTIVE` and the limiter `ARMED`, with no alarm or stack warning;
- the force stayed below 15 N and the acceleration below 90 % of the limit;
- the arm returned within 0.02°;
- the other joints of the arm moved at most max(0.03°, 3 % of the amplitude) and ended
  within 0.02°, and the other arm stayed still;
- there were no feedback gaps;
- sines kept their gain;
- step overshoot stayed below 2 % or 0.1° (the FANUC servo overshoots small wrist steps
  by a few hundredths of a degree), and no vibration above about 4 Hz remained after a
  step.

**Relative criteria** compare with a baseline of good runs on this robot, for example
"lag grew by more than 15 ms". They are judged only when the configuration
fingerprint matches. Make the baseline once, from `standard` runs you accept:

```bash
ros2 run dual_crx_control check_motion.py --save-baseline runs/<time>_check_motion [more folders]
# -> config/check_motion_baseline.yaml (refuses mock runs and mismatched settings)
```

The absolute thresholds in `config/check_motion.yaml` are initial values, to be
revised once from the first hardware baseline.

`--poses`, `--arms`, `--joints` and `--skip <case names>` narrow a run, for example
to repeat one failed joint. For single manual runs, use `joint_sine.py` and
`joint_step.py` ([motion_scripts.md](../usage/motion_scripts.md#joint-tests)).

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
