# Motion gate

The 500 Hz interpolator sends commands to the arms only while every input is OK.
This is the "motion gate". Code: [interpolation/gate.py](../../src/dual_crx_control/interpolation/gate.py),
[interpolation/node.py](../../src/dual_crx_control/interpolation/node.py).

## State

```bash
ros2 topic echo /crx5ia/interpolation/state
```

Shows the state and the reasons, for example `WAIT: left e_stopped; collision limiter WARMUP`.

```
            all inputs OK
   WAIT ─────────────────────────► ACTIVE
    ▲  ▲                            │  │
    │  │  controller problem        │  │ software problem / contact stop
    │  └────────────────────────────┘  ▼
    │            at rest            STOPPING
    └───────────────────────────────────┘
   ACTIVE ── tracking error ──► FAULT (launch shuts down)
```

| State | Meaning |
| --- | --- |
| `WAIT` | Nothing is sent; targets are rejected. Reasons follow the colon |
| `ACTIVE` | Targets accepted. Motion starts from the measured joints |
| `STOPPING` | Slowing down to rest, then `WAIT` |
| `FAULT` | Arm far from command; the node exits and the launch shuts down |

Motion scripts wait for `ACTIVE` on their own. Every return to `ACTIVE` starts from
the **measured** joints, so the arm never jumps back to an old target. How to get
back to `ACTIVE` after a stop: [safety_overview.md](safety_overview.md#after-a-stop).

## What closes the gate

| Input | Reason text | Reaction |
| --- | --- | --- |
| Joint feedback older than 0.1 s | `joint feedback stale` | Slow down |
| No joint limits from `/crx5ia/robot_description` | `joint limits unknown` | Slow down |
| Collision limiter not `ARMED` (if enabled) | `collision limiter <state>` | Slow down |
| DCS contact stop STOP (real arms) | `contact stop STOP` | Slow down to the measured position |
| `robot_status` older than 0.5 s (real arms) | `robot_status missing or stale` | Stop sending at once |
| `motion_possible` false, `in_error`, `e_stopped`, `tp_enabled` (real arms) | the field name | Stop sending at once |
| DCS contact stop ESCP (real arms) | `contact stop ESCP (push to escape)` | Stop sending at once |
| `forward_position_controller` not active | `forward_position_controller not active` | Stop sending at once |

Why three reactions:

- **Software problem**: the arm still follows commands, so it slows down smoothly
  (`STOPPING`). Ruckig brakes from its current state; quintic comes to rest at the
  reference position where the stop began; linear and cubic hold the last command.
- **Controller problem**: the arm no longer follows commands, so sending stops at once.
- **Contact stop STOP** ([fanuc_dcs_contact_stop.md](fanuc_dcs_contact_stop.md)): the controller
  still follows the stream for 110–185 ms.
  The command already leads the arm by the servo lag, so holding it would keep
  pressing into the obstacle. Instead the reference is brought to rest at the
  **measured** joints. A controller problem at the same time wins.

## Output guards

- **Joint limits**: a target within 1° of a URDF limit is rejected whole (both arms
  of a two-arm target). For a Ruckig target in motion, the same applies to its brake
  distance ([details](../reference/interpolation_methods.md#ruckig-target-states)).
- **Step limit**: each 2 ms step is limited to 1.5 × max velocity. A warning means
  the timer stalled.
- **Tracking monitor** (while `ACTIVE`): `FAULT` when, for 50 ms,
  `|measured − last command| > 2° + 0.2 s × recent max command speed`.
  Normal tracking lag is about 90 ms, so this leaves about 2× margin.

## Running the interpolator by hand

The launch files set `require_robot_status = not mock` and
`require_limiter = collision_force_limit`. Run directly with `ros2 run`, every
`require_*` parameter defaults to `true` (fail closed). Next to
[test/dual_mock_robot.py](../../test/dual_mock_robot.py), which has no controller
manager, use `require_robot_status:=false require_limiter:=false require_controller:=false`.
