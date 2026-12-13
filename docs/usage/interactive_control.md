# Interactive control

Three ways to move the arms live. Use one at a time, and stop motion scripts first.

## Keyboard jogging

Hold-to-move. Needs `method:=ruckig` (the launch default), an X11 desktop terminal
(not SSH, not Wayland) and python-xlib (`sudo apt install python3-xlib`).

```bash
# Terminal 1
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=true rviz:=true collision_force_limit:=false method:=ruckig input_rate_hz:=100.0

# Terminal 2 (keep it focused)
ros2 run dual_crx_control keyboard_control.py
```

| Key | Action |
| --- | --- |
| `1` / `2` | Select left / right arm (also disarms) |
| `e` | Enable at the selected arm's current TCP pose |
| `w` / `s` | World X + / − |
| `a` / `d` | World Y + / − |
| `r` / `f` | World Z + / − |
| Space | Disarm |
| `q` / `Ctrl+C` | Exit |

Example: press `1`, `e`, then hold `w`: the left TCP moves along +X until you release.

- Speed is 33 mm/s by default, at most 0.1 m/s: `--ros-args -p speed_m_s:=0.01`.
  Two axis keys together move diagonally at the same speed.
- Key state is read from X11 at 50 Hz, so motion starts on press and stops on release
  (about 60 ms to rest), with no OS auto-repeat delay. Targets carry joint positions only;
  Ruckig blends them into continuous motion.
- Keys act only while the keyboard terminal window has focus; losing focus disarms.
  Other tabs of the same window count as focused, so use a dedicated window.
- `e` is ignored while a movement key is held.
- Orientation stays as it was when you pressed `e`.
- No move to an initial pose.
- Space, arm switch and exit do not cancel a target the interpolator already
  accepted.
- Works with `single_arm.launch.py` too: select the active arm. Selecting the
  missing arm reports `stale/missing feedback` and stays disarmed.
- It does not record. Run `record_joint_streams.py` alongside ([recordings_and_reports.md](recordings_and_reports.md)).

## Hand guiding (admittance GUI)

Push the arm by hand and it follows. Uses the controller's force estimate at the
flange.

```bash
ros2 run dual_crx_control admittance_hand_guiding.py
```

Needs a motion launch (not read-only) with the collision limiter on, so it cannot be
enabled in plain mock. Needs `python3-tk` and a display.

**Use:**

1. Wait for fresh feedback and limiter `ARMED`.
2. Click **Enable** on the left or right panel. Both start disabled.
3. **Disable** stops new targets. Closing the window disables both arms; the launch
   keeps running.

**Tuning (per arm):** type M and D for x, y, z, rx, ry, rz and click **Apply M / D**.
The model is `M · dv/dt + D · v = F` (no spring):

- **D** sets the speed for a given push: `v = F / D`. Larger D = stiffer.
- **M** sets how quickly it speeds up and slows down. Larger M = heavier.
- Both must be positive, and D/M ≤ 100 s⁻¹.
- Changes are applied smoothly while enabled (about 1 s). They are lost when the GUI
  closes.

**Axis selection:** untick **Enable axis** to lock an axis (do not set M or D to 0).
Axes are the **flange's own axes**, not world axes. With only x ticked, the tool moves
in a straight line along the flange x direction it had when enabled. Changing the
selection disables that arm; wait until it stops, then Enable again.

**Defaults** (top of [admittance_hand_guiding.py](../../scripts/teleop/admittance_hand_guiding.py)):

| Setting | Translation | Rotation |
| --- | --- | --- |
| M | 20 kg | 1 kg·m² |
| D | 100 N·s/m | 10 N·m·s/rad |
| Deadband | 1.5 N | 0.06 N·m |
| Speed limit | 0.10 m/s | 0.5 rad/s |
| Acceleration limit | 0.25 m/s² | 1.0 rad/s² |

Also: 8 Hz force filter, 100 Hz control (keep launch `input_rate_hz:=100.0`),
1.0 rad/s per joint, 0.1 s feedback timeout. A 10 N push gives about 0.085 m/s.

**Notes:**

- Forces are taken at `left_fanuc_flange` / `right_fanuc_flange` with no transform or
  tare. Rotation is about the flange origin, so an offset tool swings around it.
- The 20 N collision limiter is still active and stops **both** arms.
- Moves CRX arms only, not the Sharpa hands.
- Not yet tested with enabled hardware.

## External teleoperation

Any program can drive the arms by publishing `trajectory_msgs/msg/JointTrajectory`
with exactly one point to `/crx5ia/joint_targets`:

- Joint names `left_J1`…`left_J6`, `right_J1`…`right_J6`, radians.
- One complete arm, or both arms, per message.
- `positions` only: the arm comes to rest at each target and holds the last one.
- Optional `velocities`, and optional `accelerations` (only together with
  velocities), same order as `positions`. Ruckig then passes each target in that
  state and brakes to rest if no new target follows within the timeout. Send exact
  derivatives of your trajectory, and send accelerations whenever you send velocities
  ([interpolation_methods.md](../reference/interpolation_methods.md#ruckig-target-states)).
- Set `header.stamp` to the send time (same clock as this machine): each target is
  then due one input period + 4 ms after it, independent of transport jitter. Needed
  for smooth motion with velocities. Stamps older than the timeout are rejected.
  `effort` must be empty; `time_from_start` is not used.
- Measured feedback: `/crx5ia/joint_states`.

Set `input_rate_hz` to your publishing rate. See [ros_topics.md](../reference/ros_topics.md)
and [interpolation_methods.md](../reference/interpolation_methods.md) for choosing a method.

```bash
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=true rviz:=false collision_force_limit:=false method:=quintic input_rate_hz:=100.0

ros2 topic hz /crx5ia/joint_targets                    # your input
ros2 topic hz /crx5ia/interpolated_joint_commands      # 500 Hz output
```

Example sender (retargeting_crx repository):

```bash
.venv/bin/python scripts/run_crx_joint_teleop.py \
  --command-hz 20 --publish-hz 100 --output-interpolation cubic --interpolation-horizon-ms 50
```
