# Motion scripts

Scripts that send preplanned motion to a running launch
([launch_files.md](launch_files.md)). Before running one:

- Only one sender at a time. Stop teleoperation and other scripts.
- Set `--rate` to the launch's `input_rate_hz` (launch default 100 Hz).
- On real arms: E-stop at hand, start small.

Every script has `--help` and example commands in its header.

| Script | Starts from | Motion |
| --- | --- | --- |
| `move_to_default_pose.py` | Measured pose | Both arms to the initial pose (or another named pose) |
| `joint_sine.py` | Measured pose | Smooth sine on one or more joints |
| `joint_step.py` | Measured pose | Sudden steps on one or more joints |
| `check_motion.py` | Default pose | Sequence of joint sines and steps on every joint, judged ([checklist step 4](../hardware/real_robot_checklist.md#4-joint-motion-check-moves)) |
| `cartesian_sine.py` | Initial pose (moves there first) | TCP sine along a world axis |
| `cartesian_circle.py` | Initial pose (moves there first) | TCP circle |
| `facing_circle.py` | Initial pose, then a facing pose | Both TCPs face each other and circle |
| `cartesian_probe.py` | Measured pose | Slow vertical push until the controller stops the arm |

## Default pose

```bash
ros2 run dual_crx_control move_to_default_pose.py                        # print targets only
ros2 run dual_crx_control move_to_default_pose.py --execute --rate 100   # move
```

- Moves both arms together in joint space to [config/initial_pose.yaml](../../config/initial_pose.yaml).
  At most 10°/s and 20°/s², at least 5 s.
- Finishes when both arms stay within 0.5° of the target for 1 s; exit code 0.
- Refuses to start if another node publishes `/crx5ia/joint_targets`. This does not
  detect every other command source.
- No collision planning. Check the whole path, including hands and the other arm.
- `Ctrl+C` stops sending; the interpolator finishes its last target.
- `--pose <name>` moves to a pose from [config/check_motion.yaml](../../config/check_motion.yaml)
  instead, for example `--pose bent` (upper arms leaning back). Without it, or
  with `--pose default`, the target is the initial pose.

## Initial pose

[config/initial_pose.yaml](../../config/initial_pose.yaml) is used by mock startup,
`move_to_default_pose.py` and the Cartesian scripts. Values are ROS/URDF degrees,
J1–J6:

| Arm | ROS / URDF | FANUC pendant |
| --- | --- | --- |
| Left | `0, 0, 0, -90, -90, 0` | `0, 0, 0, -90, -90, 0` |
| Right | `0, 0, 180, 90, 90, 0` | `0, 0, 180, 90, 90, 0` |

`J3_ROS = J3_pendant + J2_pendant`; the two agree here because J2 = 0. After editing the file,
restart whatever reads it (with `--symlink-install` no rebuild is needed). Real
launches never move to this pose on their own.

## Joint tests

```bash
# Smooth: 1° sine on left J1, 4 s period, 10 s total
ros2 run dual_crx_control joint_sine.py --arms left --joint 1 --amplitude-deg 1 --period 4 --duration 10 --rate 100

# Sudden: +1° and back, 3 times, 2 s per level
ros2 run dual_crx_control joint_step.py --arms left --joint 1 --step-deg 1 --hold 2 --repeats 3 --rate 100
```

Both start from the measured joints, ask for Enter (`--yes` skips), hold 1 s before
and 0.5 s after the motion, end exactly at the start pose, and write a report
([recordings_and_reports.md](recordings_and_reports.md)). Common options: `--arms left right`, `--joint 1..6`,
`--rate`, `--output-dir`, `--no-report`.

`--joints 1 2 3 4 5 6` replaces `--joint` and moves several joints with the same
profile, in phase (same amplitude and sign on each). The report then has one tab per
arm and joint.

**`joint_sine.py`**: the amplitude ramps up over `--ramp-time` (1 s) and down over
the last `--ramp-time` of `--duration`, so it starts and ends at rest.

- Default amplitude is **20°**. Always set a small `--amplitude-deg` first.
- `--continuous` runs until `Ctrl+C`.
- First `Ctrl+C` ramps back to the start; second `Ctrl+C` stops sending at once.
- `--send-derivatives none|velocity|acceleration` (default `none`): what each target
  carries besides the position. `acceleration` sends the sine's exact velocity and
  acceleration, and Ruckig replays it one input period late. `none` comes to rest at
  every target. Prefer `acceleration` over `velocity` ([why](../reference/interpolation_methods.md#ruckig-target-states)).

**`joint_step.py`**: tests sudden starts and stops on purpose. Steps above 5° need
`--allow-large-step`. `Ctrl+C` stops sending at once. The report adds per-step
delay, rise time, overshoot, peak acceleration and peak force. Increase the step
one run at a time and stop when the peak force nears the 20 N limiter threshold.

## Cartesian motion

```bash
ros2 run dual_crx_control cartesian_sine.py --axis x --amplitude-m 0.02 --period 4 --cycles 2 --rate 100
ros2 run dual_crx_control cartesian_circle.py --plane xy --radius-m 0.02 --direction ccw --period 8 --cycles 1 --rate 100
ros2 run dual_crx_control facing_circle.py --plane xz --radius-m 0.1 --direction cw --period 3 --cycles 10 --rate 100
```

- They **start automatically** when ready, and first **move to the initial pose**,
  so a small amplitude can still mean a large total move. `--no-move-to-initial`
  skips that move (not the facing-pose preparation of `facing_circle.py`).
- IK, joint limits and feedback freshness are checked while running.
- `facing_circle.py`: **not usable on the v2 installation.** It assumes arms that face each other along world Y
  (v1); on v2 they do along X. Try it in mock first; the placement is checked kinematically
  only. It needs both arms.

| CLI option | ROS parameter | Meaning |
| --- | --- | --- |
| `--rate` | `rate` | Target rate, Hz |
| `--amplitude-m` | `amplitude` | Sine amplitude, m |
| `--radius-m` | `radius` | Circle radius, m |
| `--period` | `period` | Seconds per cycle |
| `--cycles` | `cycles` | 0 = forever |
| `--tcp-gap-m` | `tcp_gap` | Facing gap, m |
| `--center-midpoint X Y Z` | `center_midpoint` | Facing circle centre, world, m |
| `--[no-]move-to-initial` | `move_to_initial` | Approach the initial pose first |
| `--[no-]save-plot` | `save_plot` | Recording and plots |
| `--output-dir` | `output_dir` | Parent of the run folder |

Other parameters work the same way (`max_velocity` → `--max-velocity`). Parameter
files also work; a CLI option wins over the same parameter:

```bash
ros2 run dual_crx_control cartesian_circle.py --ros-args \
  --params-file "$(ros2 pkg prefix --share dual_crx_control)/config/facing_circle_mock.yaml"
```

Defaults:

| Script | Defaults |
| --- | --- |
| `cartesian_sine.py` | X axis, 0.02 m, 4 s, forever |
| `cartesian_circle.py` | XY plane, 0.02 m, CCW, 8 s, 1 cycle |
| `facing_circle.py` | XZ plane, 0.1 m, CW, 3 s, 10 cycles, gap 0.02 m, centre `[0.55, -0.38, 0.35]` |

`facing_circle_mock.yaml` uses a 0.2 m gap.

## Contact probe

`cartesian_probe.py` moves one TCP slowly down (world Z, orientation kept) until the
controller's contact stop halts it, then reports the force and depth at the stop.
Run it with the ROS limiter off so the controller's stop acts:

```bash
ros2 launch dual_crx_control single_arm.launch.py prefix:=left_ mock:=false rviz:=false collision_force_limit:=false
ros2 run dual_crx_control cartesian_probe.py --arm left --distance-mm 60 --speed-mm-s 5
ros2 run dual_crx_control cartesian_probe.py --arm left --direction up --distance-mm 20 --no-return   # retract
```

`Ctrl+C` returns to the start at probe speed; a second `Ctrl+C` stops at once. Keep
the E-stop at hand. See [fanuc_dcs_contact_stop.md](../safety/fanuc_dcs_contact_stop.md).
