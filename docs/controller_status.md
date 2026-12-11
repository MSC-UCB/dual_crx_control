# FANUC controller status

With physical hardware, `dual_arm.launch.py` and `single_arm.launch.py` start the
FANUC driver's `fanuc_gpio_controller` for each active arm. It reports the robot
controller's state over ROS, so pendant mode, alarms and E-stop can be checked
without walking to each teach pendant.

| Launch setting | Status controller |
| --- | --- |
| `mock:=false` | Started for each active arm |
| `mock:=false read_only:=true` | Started; the driver has no motion control (`motion_control=0`) |
| `mock:=true` | Not started |

`dual_arm_readonly.launch.py` is separate: it includes the FANUC driver's own
launch file, which starts its own `fanuc_gpio_controller` with the driver's
example GPIO configuration. This page describes the controller started by
`dual_arm.launch.py` and `single_arm.launch.py`.

## Topics

Each arm publishes under `/crx5ia/{left,right}/fanuc_gpio_controller/`:

| Topic | Type | Contents |
| --- | --- | --- |
| `robot_status` | `fanuc_msgs/msg/RobotStatus` | `in_error`, `tp_enabled`, `e_stopped`, `motion_possible`, `contact_stop_mode` |
| `robot_status_ext` | `fanuc_msgs/msg/RobotStatusExt` | `error_code` (active alarm), `drives_powered`, `in_motion`, `gen_override`, `speed_clamp_limit`, `control_mode` |
| `connection_status` | `fanuc_msgs/msg/ConnectionStatus` | `is_connected` |

`robot_status` and `connection_status` come from the driver's state interfaces in
the controller update loop. `robot_status_ext` is queried from the robot
controller over RMI on a 33 ms timer.

`contact_stop_mode`: 0 NONE (not collaborative, or safety sensor disabled),
1 SAFE, 2 STOP, 3 DSBL, 4 ESCP.

Read one arm:

```bash
source /opt/ros/jazzy/setup.bash
source <workspace>/install/setup.bash
ros2 topic echo /crx5ia/left/fanuc_gpio_controller/robot_status --once
ros2 topic echo /crx5ia/left/fanuc_gpio_controller/robot_status_ext --once
ros2 topic echo /crx5ia/left/fanuc_gpio_controller/connection_status --once
```

Replace `left` with `right` for the other arm. These commands only subscribe.

## Pre-motion checklist

The driver can take motion control only if the robot controller is in AUTO mode,
all alarms are reset, the teach pendant is disabled (OFF), and all TP programs are
aborted. Before streaming motion, expect on both arms:

| Field | Expected | If not |
| --- | --- | --- |
| `is_connected` | `true` | Check network and IP; see the driver log |
| `e_stopped` | `false` | Release the E-stop, then reset alarms on the pendant |
| `in_error` | `false` | Read `error_code`, then fix and reset the alarm |
| `tp_enabled` | `false` | Turn the teach pendant switch OFF |
| `drives_powered` | `true` after reset | Servo power is off; reset alarms |
| `motion_possible` | `true` (motion launch) | Driver lacks motion control; see below |

With `read_only:=true`, `motion_possible` stays `false` by design.

## General override

`robot_status_ext.gen_override` is the pendant's general override (%). Measured on
both controllers on 2026-12-11:

- **Starting Stream Motion sets it to 100 %.** This happens when a motion launch
  connects (50 % before, 100 % after) and when the hardware component is
  deactivated and activated again, as `auto_recover:=true` does (see
  [motion_gate.md](motion_gate.md)). It does not need to be restored by hand for ROS.
- **Enabling the teach pendant lowers it** to `$SCR.$TPENBLEOVRD`, which is 10 % on
  both controllers. Related variables, read only: `$SCR.$RECOV_OVRD` = 0,
  `$SCR.$FENCEOVRD` = 10, `$SCR.$COLDOVRD` = 10. Pendant programs and jogging run at
  this override until it is raised again or Stream Motion restarts.
- **Changing it while Stream Motion runs** (pendant keys or `~/set_gen_override`)
  raises `MOTN-606` and ends the stream: `motion_possible` becomes false and the
  interpolator gate drops to `WAIT`. Do not change the override while ROS controls
  the arm.

Whether the override scales Stream Motion itself could not be measured, because it
cannot be changed during streaming and every stream start resets it to 100 %.

## Payload schedule check

The FANUC driver selects a payload schedule on **every connect**, including
`read_only:=true`. This overrides whatever schedule is active on the pendant. If
someone renumbers or edits schedules on the controller, ROS would silently run
with the wrong payload, which degrades the controller's force estimation and
contact detection.

[config/payload.yaml](../config/payload.yaml) therefore records the expected
schedule number and its contents (mass in kg, CG in cm, as on the pendant) per arm.
The default is the Sharpa hand in schedule 2. Before any driver process starts,
physical launches read that schedule over RMI and compare it with the file:

- Match: the launch logs `Payload check passed: schedule right=2, left=2 ...` and
  continues. This adds about 1 s.
- Mismatch: the launch exits with `Payload check failed; the driver was not
  started`, listing schedules 1-10 of the affected arm. If the expected values now
  sit in another schedule, the report names it. The check never selects another
  schedule or writes payload data on its own.
- Controller unreachable or RMI busy (another launch connected): the launch exits.

| Launch argument | Default | Meaning |
| --- | --- | --- |
| `payload_schedule` | from `config/payload.yaml` | Use another schedule number; its contents are still checked |
| `payload_check` | `true` | `false` skips the check, with a warning; the driver still selects the schedule |

The check is read-only: it sends only `FRC_Connect_STMO`, `FRC_ReadVariable`
(`$PLST_GRP1[n].$PAYLOAD`, `$PAYLOAD_X/Y/Z`) and `FRC_Disconnect`, then disconnects
before the driver connects. Mock launches skip it.

To inspect schedules without launching (stop any ROS launch first, because RMI
accepts one client):

```bash
ros2 run dual_crx_control check_payload.py
```

If the hand changes, update `config/payload.yaml` from the pendant values, or
launch with `payload_check:=false`. On the pendant, keep a comment on the schedule,
for example `SHARPA (ROS)`, so others know it is in use.

The driver's `~/get_payload_id`, `~/get_payload_value` and `~/get_payload_comp`
services do not work with these controllers: the controller answers
`{"Command" : "Unknown"}`. The driver's `FRC_ReadVariable` parser also rejects
every reply, for two reasons: the replies lack the `VariableType` field that the
driver requires, and values below 1 are written as `-.231`, which strict JSON
rejects. The check therefore uses its own minimal RMI client.

## Diagnosing a failed motion launch

If a `mock:=false` launch fails to configure an arm, for example with
`Failed to initialize RMI. Error: Cannot Execute TP program`, the robot controller
refused to run the driver's RMI program. Start the same arms read-only to see why:

```bash
ros2 launch dual_crx_control dual_arm.launch.py \
  mock:=false read_only:=true rviz:=false \
  left_robot_ip:=192.168.2.100 right_robot_ip:=192.168.1.100
```

Then read `robot_status` and `robot_status_ext` as above and correct the pendant
state. Common alarm codes:

| `error_code` | Meaning |
| --- | --- |
| `SRVO-002` | Teach pendant E-stop pressed |
| `RMIT-016` | First RMI connection; power-cycle the robot controller and restart the driver |
| `MOTN-615` | Brake control must be disabled for Stream Motion (see the FANUC driver troubleshooting guide) |
| `MOTN-606` | Seen when the general override was changed during Stream Motion; the stream ends (see [General override](#general-override)) |

Stop the read-only launch before starting the motion launch. Run only one launch
connected to the same robots at a time.

## Services

The controller also exposes the FANUC driver services under the same namespace,
including `~/switch_control_state`, `~/set_bool_io`, `~/set_num_reg`,
`~/set_payload_value`, `~/set_gen_override` and `~/read_error`. Launching the
controller calls none of them. They act on the physical robot controller; call
them only deliberately. `~/set_gen_override` during Stream Motion raises
`MOTN-606` and ends the stream. For example, after alarms are reset the driver can try
to regain motion control with:

```bash
ros2 service call /crx5ia/left/fanuc_gpio_controller/switch_control_state \
  fanuc_msgs/srv/SwitchControlState "status: 1"
```

## Implementation notes

- [config/robot_status_gpio.yaml](../config/robot_status_gpio.yaml) sets
  `gpio_topic_config: {}`. With no IO or register topics, the controller claims no
  command interfaces and cannot conflict with `forward_position_controller`. It
  claims only the `Status/*` and `ConnectionStatus/*` state interfaces.
- The controller is registered in
  [config/dual_arm_controllers.yaml](../config/dual_arm_controllers.yaml) and spawned
  by a separate `status_controller_spawner`. If it fails to activate, the joint
  controllers and interpolation are unaffected.
- Mock mode skips it. The driver's mock description lacks the
  `ConnectionStatus/motion_command_type` state interface, which the controller
  requires, and mock mode has no RMI connection for `robot_status_ext`.

See the [FANUC ROS 2 driver documentation](https://fanuc-corporation.github.io/fanuc_driver_doc/)
for controller setup, required software options (J519 and R912, or S636), and
alarm recovery.
