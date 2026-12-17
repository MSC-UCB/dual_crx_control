# Safety overview

How the protection layers work together, and what to do after each kind of stop.
Each layer has its own page for details.

## Layers

| Layer | Where | Watches | Trips at | Stops | Needs ROS |
| --- | --- | --- | --- | --- | --- |
| Hardware E-stop | Robot | A person pressing it | — | Everything | No |
| [DCS contact stop](fanuc_dcs_contact_stop.md) | Controller, certified | External torque on each joint | ≈ 22 Nm per joint, about 30–40 N at the tool | That arm | No |
| [ROS collision limiter](ros_collision_limiter.md) | ROS node, software | Force at the flange, per axis | 20 N | Both arms | Yes |
| [Motion gate](motion_gate.md) | Interpolator, software | Feedback, controller status, limiter | Any input not OK | Sending commands | Yes |

- **Only the E-stop and the DCS contact stop are real safety functions.** The ROS
  layers can fail with the software. `Ctrl+C` only stops new targets.
- The ROS limiter is tighter, so it usually trips first. The DCS stop is the backstop
  when ROS is off, slow or wrong.
- The motion gate does not detect contact itself. It reacts to the others: limiter
  not `ARMED`, controller in error, E-stop, contact stop.
- Both force checks use the controller's estimate from joint torques, not a force
  sensor. Fast free motion reads as force too.

## After a stop

| What happened | You see | How to continue |
| --- | --- | --- |
| ROS limiter tripped | limiter state `TRIPPED`; gate in `WAIT` | Clear the contact, stop senders, **restart the launch** |
| DCS contact stop | gate `WAIT: <arm> contact stop STOP` (or `ESCP`) | Free the arm (Push To Escape, or the pendant), reset, then as for an E-stop |
| E-stop, alarm, pendant enabled | gate `WAIT: <arm> e_stopped` / `in_error` / `tp_enabled` / `motion_possible=false` | Fix and reset on the pendant, then **restart the launch** (or use `auto_recover`) |
| Tracking fault | gate `FAULT`, launch shut down | Check for collision or too aggressive motion, then restart |

Restarting the launch is always the safe way back. Each return to `ACTIVE` starts
from the measured joints, so the arm never jumps to an old target.

**`auto_recover:=true`** (real arms, not read-only) restarts Stream Motion after a
reset, without a relaunch, when the arm had motion control earlier in this launch,
the controller has been free of errors, E-stop and pendant for 2 s, and the ROS
limiter has not tripped. If the stream is not back within 5 s, the arm stays in
`WAIT` and the launch must be restarted. One attempt per interruption.

> **Warning:** when the stream comes back (relaunch or `auto_recover`), a motion
> sender that is still publishing **moves the arm again without anyone pressing
> anything**. `joint_sine.py` and `joint_step.py` stop for good when the gate closes;
> stop every other sender before resetting.

Enabling the pendant drops the override to 10 %; starting Stream Motion sets it back
to 100 %, so nothing needs to be changed by hand. Do not change it while ROS streams
([fanuc_controller_status.md](../hardware/fanuc_controller_status.md#general-override)).
