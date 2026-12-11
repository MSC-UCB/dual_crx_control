# Motion gate

The joint interpolator ([interpolation/node.py](../src/dual_crx_control/interpolation/node.py))
publishes `forward_position_controller/commands` only while a motion gate is open.
The gate logic is in [interpolation/gate.py](../src/dual_crx_control/interpolation/gate.py).

## States

`/crx5ia/interpolation/state` (`std_msgs/msg/String`, transient local) carries
the state followed by its reasons, for example `WAIT: left e_stopped; collision limiter WARMUP`.
It is republished only when the text changes.

```
            all inputs ready
   WAIT ─────────────────────────► ACTIVE
    ▲  ▲                            │  │
    │  │  reason B (controller)     │  │ reason A (software)
    │  └────────────────────────────┘  ▼
    │            at rest            STOPPING
    └───────────────────────────────────┘
   ACTIVE ── tracking error ──► FAULT (process exits 1, launch shuts down)
```

- **WAIT**: nothing is published; targets are rejected with the reasons.
  Entering `ACTIVE` creates a fresh planner, so the first command starts from the
  measured joint positions. If the arm moved while the gate was closed (for
  example during an e-stop), the reference does not return to the old target.
- **ACTIVE**: targets are accepted, subject to the joint-limit check.
- **STOPPING**: a software input failed. Quintic and Ruckig replan from the
  current reference state to rest; `linear` and `cubic` stop at the last command.
  Targets are rejected. At rest the node enters `WAIT`.
- **FAULT**: the tracking monitor tripped. The node stops publishing, exits with
  code 1, and the launch `OnProcessExit` handler shuts down the whole launch.

## Inputs

| Input | Required when | Closed reason | Kind |
|---|---|---|---|
| `/<arm>/joint_states` within 0.1 s | always | `joint feedback stale` | A |
| joint limits from `/crx5ia/robot_description` | always | `joint limits unknown` | A |
| `/crx5ia/collision_force_limiter/state` = `ARMED` | `collision_force_limit:=true` | `collision limiter <state>` | A |
| `fanuc_gpio_controller/robot_status` within 0.5 s | `mock:=false` | `robot_status missing/stale` | B |
| `motion_possible` true; `in_error`, `e_stopped`, `tp_enabled` false | `mock:=false` | the flag name | B |
| `forward_position_controller` active (`/<arm>/controller_manager/activity`) | always | `forward_position_controller not active` | B |

**Kind A** (software side): the hardware still follows commands, so the reference
decelerates smoothly (`STOPPING`). **Kind B** (controller side): the controller no
longer follows commands, so the node stops publishing at once and enters `WAIT`.

The launch files set `require_robot_status = not mock` and
`require_limiter = collision_force_limit`. The node's own defaults are `true`
(fail closed) for direct `ros2 run`, and `require_controller` is always true in the
launch files. [tools/dual_mock_robot.py](../tools/dual_mock_robot.py)
has no controller_manager; it publishes the latched description, so run the
interpolator next to it with `require_robot_status:=false require_limiter:=false require_controller:=false`.

The controller input closes a gap seen during automatic recovery: robot_status
reported `motion_possible` about 20 ms before the controller was reactivated, so
the first commands of a target arriving in that window would have been dropped.

## Output guards

- **Joint limits**: a target within 1° of a URDF limit is rejected as a whole
  (both arms of a paired target).
- **Step limit**: every published step is clamped to 1.5 × `MAX_VELOCITY` × 2 ms
  per joint. A clamp logs a warning; it should only happen after a timer stall.
- **Tracking monitor** (only while `ACTIVE`): fault when
  `|q_measured − q_last_command| > tracking_tolerance_deg + tracking_lag_sec × max |v_cmd|`
  over the last 0.2 s, held for 50 ms. Defaults: 2° and 0.2 s.

### Tracking calibration (2026-12-11)

`joint_sine.py` runs on both arms with the 1000 mm/s speed clamp, payload schedule 2
and the default `out_cmd_interp_buff_target:=8`. The rule was replayed on each
recording; *ratio* is the largest error/allowed value (a fault needs 1.0 for 50 ms).

| Arm | Joint | Amplitude, period | Peak command speed | Max error | Lag | Ratio |
|---|---|---|---|---|---|---|
| left | J1 | 1°, 2 s | 3.2°/s | 0.29° | 88 ms | 0.11 |
| left | J1 | 5°, 1.2 s | 21.6°/s | 1.94° | 88 ms | 0.31 |
| left | J1 | 10°, 1.8 s | 32.4°/s | 2.92° | 86 ms | 0.34 |
| left | J4 | 10°, 1.8 s | 33.8°/s | 3.02° | 86 ms | 0.35 |
| left | J4 | 10°, 1.2 s | 45.3°/s | 4.10° | 88 ms | 0.37 |
| right | J1 | 5°, 1.2 s | 21.1°/s | 1.86° | 88 ms | 0.31 |
| right | J1 | 10°, 1.8 s | 32.5°/s | 2.92° | 88 ms | 0.34 |
| right | J4 | 10°, 1.2 s | 45.3°/s | 4.05° | 88 ms | 0.37 |

The error is a pure delay of about 88 ms on both arms and joints (error ≈ 0.09 s ×
speed, no offset). With the 0.2 s lag term, the ratio approaches 0.09/0.2 ≈ 0.44 at
any higher speed, so the defaults keep a margin of about 2.3× without false trips.
Speeds above 45°/s were not tested. More interpolation buffer adds about 1.9 ms
of lag per entry.

## Recovery after the pendant or an e-stop

Enabling the teach pendant, an alarm or an e-stop ends Stream Motion on the
controller. After RESET, `motion_possible` stays false and the FANUC driver does
not reconnect, so the gate stays in `WAIT`. Verified on 2026-12-11: the arm stops
about 0.1° after the last command at 1.4°/s.

**Default (`auto_recover:=false`)**: restart the launch.

**Override.** Enabling the pendant lowers the general override to 10 %, but
starting Stream Motion (a launch, or the restart below) sets it back to 100 %, so
no manual step is needed. Changing it during streaming raises `MOTN-606`. See
[controller_status.md](controller_status.md#general-override).

**`auto_recover:=true`** (physical, non-read-only launches only) starts
[robot/stream_recovery.py](../src/dual_crx_control/robot/stream_recovery.py). For each arm it
restarts the stream when all of these hold:

- the arm had motion control earlier in this launch;
- `motion_possible` is false, and `in_error`, `e_stopped` and `tp_enabled` have been
  false for 2 s, with a fresh `robot_status`;
- the collision limiter is not `TRIPPED` or `STOP_FAILED`.

The sequence is: deactivate `forward_position_controller`, set hardware `crx5ia`
inactive, then active (the driver restarts Stream Motion and holds the measured
joints), and reactivate the controller. If `motion_possible` is not true 5 s
later, or any step fails or times out, the arm stays in `WAIT` and the launch must
be restarted. There is one attempt per interruption.

Verified on hardware (2026-12-11, left arm): the hardware was reactivated in
0.85 s, `motion_possible` returned, the gate reopened without motion, and a ±1°
J1 sine then tracked within 0.27°. The same sequence run by hand at 50 % override
brought the override back to 100 %. (The first version also waited for a 100 %
override; that condition was dropped after this check.)

The gate then reopens from the measured joints. **A motion sender that is still
running and publishing targets moves the arm again without a human action.**
`joint_sine.py` stops for good when the gate closes (verified on hardware); other
senders were not checked, so stop them before resetting the controller.

## Stack checks in the launch files

- Before starting any process, `dual_arm.launch.py` and `single_arm.launch.py`
  look for `/crx5ia/<arm>/controller_manager` and `/crx5ia/joint_interpolation` on
  the domain ([robot/stack_check.py](../src/dual_crx_control/robot/stack_check.py))
  and refuse to start if one exists. This also applies to mock, because a mock
  stack on the same domain shares every `/crx5ia` topic with a physical one.
- If a `ros2_control_node` or the `interpolation_node` exits, the launch shuts down.

## Tests

| Test | Covers |
|---|---|
| [tools/test_interpolation_gate.py](../tools/test_interpolation_gate.py) | gate classification, tracking monitor, step clamp, limits, node state machine (no launch) |
| [tools/test_motion_gate_launch.py](../tools/test_motion_gate_launch.py) (`MOTION_GATE_LAUNCH_TEST=1`) | mock with limiter stays `WAIT`; second stack refused; mock `ACTIVE`; controller crash stops launch |
| [tools/test_stream_recovery.py](../tools/test_stream_recovery.py) (mock part: `STREAM_RECOVERY_LAUNCH_TEST=1`) | recovery conditions, service sequence, failures and timeouts; restart sequence against a mock `controller_manager` |
| [tools/test_single_arm_launch.py](../tools/test_single_arm_launch.py) (`SINGLE_ARM_ROS_MOCK=1`) | full single-arm chain with a synthetic wrench; `TRIPPED` closes the gate |
