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

**Kind A** (software side): the hardware still follows commands, so the reference
decelerates smoothly (`STOPPING`). **Kind B** (controller side): the controller no
longer follows commands, so the node stops publishing at once and enters `WAIT`.

The launch files set `require_robot_status = not mock` and
`require_limiter = collision_force_limit`. The node's own defaults are `true`
(fail closed) for direct `ros2 run`. [tools/dual_mock_robot.py](../tools/dual_mock_robot.py)
publishes the latched description; run the interpolator next to it with
`require_robot_status:=false require_limiter:=false`.

## Output guards

- **Joint limits**: a target within 1° of a URDF limit is rejected as a whole
  (both arms of a paired target).
- **Step limit**: every published step is clamped to 1.5 × `MAX_VELOCITY` × 2 ms
  per joint. A clamp logs a warning; it should only happen after a timer stall.
- **Tracking monitor** (only while `ACTIVE`): fault when
  `|q_measured − q_last_command| > tracking_tolerance_deg + tracking_lag_sec × max |v_cmd|`
  over the last 0.2 s, held for 50 ms. Defaults: 2° and 0.2 s. These were sized
  from slow tests (lag about 90 ms at the 1000 mm/s clamp); recalibrate them with
  faster motion.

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
| [tools/test_single_arm_launch.py](../tools/test_single_arm_launch.py) (`SINGLE_ARM_ROS_MOCK=1`) | full single-arm chain with a synthetic wrench; `TRIPPED` closes the gate |
