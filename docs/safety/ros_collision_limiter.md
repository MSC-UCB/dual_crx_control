# ROS collision force limiter

A ROS node that stops the arms when the force at the flange gets too large. It is a
**software interlock, not a safety function** ([safety_overview.md](safety_overview.md)).

## What it does

If `|Fx|`, `|Fy|` or `|Fz|` of either arm exceeds **20 N**, it stops **both CRX arms**
(the selected arm with `single_arm.launch.py`): the hardware is deactivated, which
closes Stream Motion. It stays stopped (`TRIPPED`) until the launch is restarted.
It does not stop the Sharpa hands.

It reacts within about 1 ms of the first sample above the threshold.

## Options

On by default in `dual_arm.launch.py` and `single_arm.launch.py`.

| Option | Default | Meaning |
| --- | --- | --- |
| `collision_force_limit` | `true` | `false` turns it off (needed in mock) |
| `collision_force_threshold_n` | `20.0` | Threshold per force axis, N |
| `collision_force_lowpass_hz` | `100.0` | Low-pass filter on each axis before the check; 0 = off |

```bash
ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false \
  collision_force_limit:=true collision_force_threshold_n:=20.0 collision_force_lowpass_hz:=100.0
```

**Filter.** The default 100 Hz is practically no filter (the force updates every
8 ms). After a sudden move the arm vibrates at about 10–14 Hz, which can push the
force estimate past 20 N without any contact. A 4–8 Hz cutoff hides that vibration
but delays a real trip by about `1/(2π·cutoff)`, e.g. 40 ms at 4 Hz.

**Free motion is not zero force:** a J1 sine of ±5° at 1.2 s period reads up to
about 10 N with no contact. Faster J1 motion can trip 20 N.

## States

`/crx5ia/collision_force_limiter/state` (`std_msgs/msg/String`):

| State | Meaning |
| --- | --- |
| `WAITING` | Waiting for feedback, controllers, hardware and stop services |
| `WARMUP` | Everything ready; 3 s before forces are checked |
| `ARMED` | Checking. **Motion is allowed only now** |
| `DEGRADED` | Force data missing or invalid (or a 0.2 s gap). Warning only; valid samples are still checked. Back to `ARMED` when both sides have fresh data |
| `TRIPPED` | Stopped after an overload. Restart the launch |
| `STOP_FAILED` | Stopping failed; the launch shuts down |

- The motion gate accepts targets only while the limiter is `ARMED`.
- Warmup skips only the first 3 s after arming, not a whole move to an initial pose.
- Not started with `read_only:=true`.
- After a trip: [safety_overview.md](safety_overview.md#after-a-stop).

## Mock and sensor data

- The mock has no force data, so the limiter never arms. Use
  `collision_force_limit:=false` in mock, or publish a synthetic wrench in an
  isolated domain (as the tests do). Never publish a synthetic wrench on a real
  robot's domain.
- On real arms, an all-zero wrench does not mean the data is fine. Check the
  payload schedule ([fanuc_controller_status.md](../hardware/fanuc_controller_status.md#payload-schedule-check)).
