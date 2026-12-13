# Interpolation methods

Motion senders publish joint targets at a low rate (10–100 Hz). The interpolator
turns them into a smooth 500 Hz command stream for the controller. Code:
[src/dual_crx_control/interpolation/](../../src/dual_crx_control/interpolation).

## Choosing a method

Set with `method:=` and `input_rate_hz:=` on the launch.

| Method | Behaviour | Use for |
| --- | --- | --- |
| `ruckig` (default) | Plans to each target state within velocity/acceleration/jerk limits. What the target carries decides the motion ([below](#ruckig-target-states)) | Scripts, keyboard (required, positions only), teleoperation, analytic trajectories |
| `quintic` | 5th-order polynomial to each target, ending at rest | Teleoperation |
| `cubic`, `linear` | Simple interpolation over one input period | Comparison only |

Only Ruckig uses target velocities and accelerations; the other methods ignore them.

**`input_rate_hz` must match the sender's actual rate.** It does not throttle the
sender. Its meaning per method:

- Ruckig: a target with `header.stamp` (the send time; `JointTargetClient` sets it)
  is due at stamp + one input period + `ruckig_latency_allowance` (4 ms); an unstamped
  target one input period after it arrives. A target at rest is reached no earlier
  than its due time; a target in motion is joined on its trajectory at its due time
  ([below](#ruckig-target-states)). The target timeout defaults to three input periods.
- Quintic: the minimum time to each target.
- Linear / cubic: the interpolation horizon.

## Limits

Velocity limits come from the URDF. Acceleration and jerk limits come from the
controller's J519 Stream Motion table (full payload, most conservative bin), the
level at which the controller raises an alarm. They are in
[interpolation/ruckig.py](../../src/dual_crx_control/interpolation/ruckig.py) and
shared by Ruckig and quintic.

| Option | Default | Meaning |
| --- | --- | --- |
| `acceleration_limit_fraction` | `1.0` | Fraction of the table acceleration (0 < f ≤ 1) |
| `jerk_limit_fraction` | `0.333` | Fraction of the table jerk (0 < f ≤ 1) |

**Why jerk 0.333:** the jerk limit decides how sharply motion starts and stops. On
the real arm, steps with a J1/J2 jerk of **≥ 0.45 × 11719 ≈ 5300 °/s³ (≈ 92 rad/s³)**
excite a 10–14 Hz arm vibration. It overshoots, shows up as false external force
and can trip the DCS contact stop. 0.35–0.4 (≈ 4100–4700 °/s³) is clean, so the
default 0.333 (≈ 3900 °/s³, 68 rad/s³) keeps a margin. The cost is about 40 ms more
lag on continuous waypoint streams. Most tracking lag comes from the jerk limit.

## Ruckig target states

Targets are one-point `trajectory_msgs/JointTrajectory` messages
([ros_topics.md](ros_topics.md)). The point's fields decide the target state:

| Point carries | Target state | Motion |
| --- | --- | --- |
| `positions` | q, v = 0, a = 0 | Comes to rest at every target. Never passes the last one |
| `positions`, `velocities` | q, v, a = 0 | Follows the straight line through each target |
| `positions`, `velocities`, `accelerations` | q, v, a | Replays a smooth trajectory one input period + 4 ms late |

- Accelerations without velocities are rejected.
- **A target in motion stands for its trajectory** q + v·t + a·t²/2 around its due
  time. Each joint plans on its own to the first point of that trajectory, at or
  after the due time, that it can reach exactly on time, then stays on it (Ruckig
  keeps the final acceleration). A reference already on the trajectory joins at the
  due time; one behind catches up, one ahead slows down. A joint that cannot join
  within 0.25 s plans to the target state instead, time-synchronized with its arm.
  Planning one time-synchronized move to the due state instead does not work: for a
  target in motion the feasible durations have gaps, so 1–2 ms more than the optimum
  can stretch the move to ~0.2 s and the reference falls behind.
- **Stamp targets that carry velocities.** Timed from its arrival, each target's
  time base jitters by the transport delay, and every target needs a jerk-limited
  correction: 2–3× the command acceleration of stamped targets. A stamp older than
  the timeout, or more than 50 ms ahead of this machine's clock, is rejected.
- **Send q + v + a whenever you can.** At jerk 0.333 and 100 Hz, stamped: a 20°/4 s
  sine is replayed exactly with q + v + a, within 0.08° with q + v (lag 10 ms either
  way; positions only: 95 ms, 0.6°). On hardware (left J1, 5°/4 s sine) the command
  peaks at 48 °/s² with q + v + a and 68 °/s² with q + v, within 0.03° of the
  trajectory; lag target → command 14.5 ms, target → measured ~110 ms.
- **Velocities and accelerations must be exact derivatives of an analytic trajectory**
  (sine, spline, …). Do not difference sampled positions: that lags a period and
  amplifies noise.
- A trajectory that needs more jerk than the limit cannot be replayed exactly. The
  reference stays within the limits but lags and overshoots: on a 20°/1.2 s sine
  2.4° with q + v + a, 17° with q + v.
- **Projection**: per joint, v is clipped to ±v_max. Then |a| is reduced to
  min(a_max, √(2·j_max·(v_max − |v|))). Above that, the joint would exceed v_max
  before its acceleration could return to zero. A warning lists the joints that were
  projected.
- **Timeout**: if the last target ended in motion and no new target follows within
  `ruckig_target_timeout`, each joint brakes to rest from its current state as fast as
  the limits allow. It does not return to the last target.
- **Brake distance check**: a target in motion is rejected whole if a joint could
  cross its URDF limit minus 1°. The check assumes the target is reached, then
  continued at constant acceleration for the timeout, then braked. At full speed a
  J1 brake alone takes about 0.5 rad (29°) at jerk 0.333.

## Behaviour common to all methods

- Output is always 500 Hz. With no new target, the last one is held.
- A new target is planned from the current command (position, velocity,
  acceleration), so motion stays continuous.
- Targets that are invalid or within 1° of a joint limit are rejected; the old plan
  continues. Further guards: [motion_gate.md](../safety/motion_gate.md#output-guards).
- A software stop (`STOPPING`) brakes Ruckig from its current state, like the timeout.
- Limits apply to the command, not to the measured arm. When a reversing plan
  overshoots, joint limits and collisions are not checked.

## Quintic details

For a move from rest, with `T = 1/input_rate_hz` and `u = t/T`:

```text
q(u) = q0 + (q1 - q0) · (10u³ − 15u⁴ + 6u⁵)
```

Velocity and acceleration are zero at both ends; acceleration in the first half,
deceleration in the second, no constant-speed middle.

- A new target mid-move starts from the current position, velocity and
  acceleration (continuous up to acceleration; jerk can jump).
- If `T` is too short for the limits, it is stretched in ~20 % steps (rounded to
  2 ms) until velocity, acceleration and jerk stay within limits over the whole
  curve. This is safe but not the shortest possible time.
- Repeating the same target does not restart the move.
- For a move of distance `d` in time `T`: peak speed `1.875·d/T`, peak acceleration
  `5.77·d/T²`, peak jerk `60·d/T³`.

Since each segment ends at rest, continuous retargeting adds lag. Ruckig with only
`minimum_duration` would not give this shape: it uses full jerk at the edges and a
long constant-speed middle.

## Offline evaluation

From the workspace root:

```bash
OPENBLAS_NUM_THREADS=1 python3 -m pytest -q \
  src/dual_crx_control/test/test_quintic.py src/dual_crx_control/test/test_ruckig_timing.py
OPENBLAS_NUM_THREADS=1 python3 src/dual_crx_control/scripts/dev/evaluate_quintic.py
# -> runs/<time>_evaluate_quintic/: report.md, metrics.json, CSV traces, plots
```

Compares Ruckig with q, q + v and q + v + a targets, and quintic, on steps, clean
and noisy sines, reversals and input dropouts. These are reference-generator checks,
not robot tests.
