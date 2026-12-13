# FANUC DCS contact stop

The controller's contact stop (pendant: DCS > Collaborative robot) is the
certified collision protection. It works without ROS. How it fits with the ROS
layers: [safety_overview.md](safety_overview.md).

## The two numbers

- **External force limit**: the contact-stop limit, in N.
- **Payload error margin**: an allowance for payload and model errors. It is
  subtracted from the limit:

  ```
  contact-stop threshold = External force limit − Payload error margin
  ```

  A wrong payload schedule makes false stops more likely
  ([payload check](../hardware/fanuc_controller_status.md#payload-schedule-check)).

## The "N" is a joint torque

The controller does not measure force at the tool. It checks the external torque
on **each joint** and converts it to N with a fixed lever of about **0.16 m**:

```
stop when, on any joint:  |external joint torque| / 0.16 m  >  threshold
```

Likely reason: it protects a person hit by any part of the arm, not just the
tool. A contact farther from the joint has a longer lever, so it stops at a
**lower** force than the setting.

## Current setting

| Setting | Value |
| --- | --- |
| External force limit | 280 N |
| Payload error margin | 140 N → contact-stop threshold **140 N** |
| Escape external force limit | 300 N → escape limit 160 N |
| Contact stop while stopping | enabled |

Both arms use the same values.

- Per joint: 140 N × 0.16 m ≈ **22.4 Nm**.
- At the tool, 0.6 m from the joint: 22.4 / 0.6 ≈ **37 N**.

The tool force at the stop depends on pose and direction; expect roughly
30-40 N. **J1 and J2 trigger most often**: they have the longest levers to the tool.

## Other settings

- **Push To Escape** — recommended **on**. After a contact stop (AUTO, pendant
  off, no alarm), pushing the arm by hand makes it yield (J1-J3, state ESCP), so
  a trapped person can get free. Without it, an arm stopped against an obstacle
  keeps pressing until freed from the pendant. Side effect: a firm push on an
  idle arm also moves it.
- **Escape external force limit** — the force limit during escape; escape is
  allowed only below it (also minus the payload error margin).
- **Contact stop while stopping** — recommended **on**. Keeps contact
  detection active while the arm is stopped or stopping, not only while it moves.
- **Retract after contact** — after a stop, back off along the path. Works only
  in TP programs, not Stream Motion, so it does not affect ROS.

## Measuring

`check_contact_stop.py` records the ROS wrench at which the stop triggers when
you push the idle arm by hand ([checklist, step 6](../hardware/real_robot_checklist.md#6-safety-functions-optional)).
Push slowly, at the same point and direction. With Push To Escape on, it
measures the escape trigger, not the contact-stop threshold.
