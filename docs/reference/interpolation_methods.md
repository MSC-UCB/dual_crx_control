# Interpolation methods

Motion senders publish joint targets at a low rate (10–100 Hz). The interpolator
turns them into a smooth 500 Hz command stream for the controller. Code:
[src/dual_crx_control/interpolation/](../../src/dual_crx_control/interpolation).

## Choosing a method

Set with `method:=` and `input_rate_hz:=` on the launch.

| Method | Behaviour | Use for |
| --- | --- | --- |
| `ruckig` + `ruckig_target_mode:=waypoint` (default) | Plans to each target and stops there, within velocity/acceleration/jerk limits | Scripts, noisy or step-like targets. Never passes the last target |
| `ruckig` + `ruckig_target_mode:=stream` | Passes through targets at an estimated velocity | Clean, regular streams. Less lag, but amplifies noise and overshoots when the stream stops |
| `quintic` | 5th-order polynomial to each target, ending at rest | Keyboard (required), teleoperation |
| `cubic`, `linear` | Simple interpolation over one input period | Comparison only |

**`input_rate_hz` must match the sender's actual rate.** It does not throttle the
sender. Its meaning per method:

- Ruckig: each target should be reached no earlier than one input period after it
  arrives (later if the limits require).
- Stream mode: the velocity estimate divides each step by the input period. A target
  may carry exact velocities in `JointState.velocity` (same order as `position`);
  stream mode then uses them. `joint_sine.py --send-velocity` does this.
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

**Why jerk 0.333:** the jerk limit decides how sharply motion starts and stops. At
0.45 and above, steps excite a 10–14 Hz arm vibration that overshoots and can trip
the DCS contact stop. 0.35–0.4 is clean, so 0.333 keeps a margin. The cost is about
40 ms more lag on continuous waypoint streams. Most tracking lag comes from the jerk
limit.

## Behaviour common to all methods

- Output is always 500 Hz. With no new target, the last one is held.
- A new target is planned from the current command (position, velocity,
  acceleration), so motion stays continuous.
- Targets that are invalid or within 1° of a joint limit are rejected; the old plan
  continues. Further guards: [motion_gate.md](../safety/motion_gate.md#output-guards).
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

Compares waypoint, stream and quintic on steps, clean and noisy sines, reversals
and input dropouts. These are reference-generator checks, not robot tests.
