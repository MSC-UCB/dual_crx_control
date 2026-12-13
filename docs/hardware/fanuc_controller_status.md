# FANUC controller status

On real arms (`mock:=false`, also with `read_only:=true`), the launch starts the
driver's `fanuc_gpio_controller` for each arm. It reports the controller's state
over ROS, so mode, alarms and E-stop can be checked without walking to each
pendant. It only reads; it is not started in mock.

## Topics

Under `/crx5ia/{left,right}/fanuc_gpio_controller/`:

| Topic | Contents |
| --- | --- |
| `robot_status` | `in_error`, `tp_enabled`, `e_stopped`, `motion_possible`, `contact_stop_mode` |
| `robot_status_ext` | `error_code` (active alarm), `drives_powered`, `in_motion`, `gen_override`, `speed_clamp_limit`, `control_mode` |
| `connection_status` | `is_connected` |

```bash
ros2 topic echo /crx5ia/left/fanuc_gpio_controller/robot_status --once
ros2 topic echo /crx5ia/left/fanuc_gpio_controller/robot_status_ext --once
```

`contact_stop_mode`: 0 NONE (off), 1 SAFE, 2 STOP, 3 DSBL (disabled), 4 ESCP
(push to escape).

## Before motion

The driver gets motion control only if the controller is in AUTO, alarms are reset,
the pendant is OFF and no TP program is running. Expected on both arms:

| Field | Expected | If not |
| --- | --- | --- |
| `is_connected` | `true` | Network, IP, driver log |
| `e_stopped` | `false` | Release the E-stop, reset alarms |
| `in_error` | `false` | Read `error_code`, fix, reset |
| `tp_enabled` | `false` | Pendant switch OFF |
| `drives_powered` | `true` | Reset alarms |
| `motion_possible` | `true` | Driver has no motion control; see below. Always `false` with `read_only:=true` |

## Launch fails or `motion_possible` stays false

An error like `Failed to initialize RMI. Error: Cannot Execute TP program` means the
controller refused the driver. Start read-only to see why:

```bash
ros2 launch dual_crx_control dual_arm.launch.py mock:=false read_only:=true rviz:=false
```

Read `robot_status` and `robot_status_ext`, fix the pendant state, stop the
read-only launch, then start the motion launch.

| `error_code` | Meaning |
| --- | --- |
| `SRVO-002` | Pendant E-stop pressed |
| `RMIT-016` | First RMI connection: power-cycle the controller, restart the launch |
| `MOTN-615` | Brake control must be disabled for Stream Motion (FANUC driver troubleshooting guide) |
| `MOTN-606` | General override changed during Stream Motion; the stream ended |

## General override

`gen_override` is the pendant's speed override (%).

- **Starting Stream Motion sets it to 100 %** (at launch, and on automatic
  recovery). No need to set it by hand for ROS.
- **Enabling the pendant drops it to 10 %** (`$SCR.$TPENBLEOVRD`). Pendant jogging
  and programs then run at 10 % until raised.
- **Changing it while ROS streams** raises `MOTN-606` and ends the stream. Don't.

## Payload schedule check

The FANUC driver selects a payload schedule **every time it connects** (read-only
too), overriding the pendant. If someone renumbers or edits schedules, ROS would run
with the wrong payload, which spoils force estimation and contact detection.

So [config/payload.yaml](../../config/payload.yaml) stores the expected schedule
(default: Sharpa hand, schedule 2, 1.30 kg) and its mass and CG. Before the driver
starts, the launch reads that schedule from each controller (about 1 s) and:

- **Match**: logs `Payload check passed ...` and continues.
- **Mismatch**: exits with `Payload check failed; the driver was not started` and
  lists schedules 1–10, naming the one that holds the expected values if any. It
  never changes anything on the controller.
- **Controller unreachable or busy** (another launch connected): exits.

| Option | Default | Meaning |
| --- | --- | --- |
| `payload_schedule:=N` | from `payload.yaml` | Use schedule N (still checked) |
| `payload_check:=false` | `true` | Skip the check (warning) |

Inspect schedules with no launch running (RMI allows one client):

```bash
ros2 run dual_crx_control check_payload.py
```

When the hand changes, update `config/payload.yaml` from the pendant values. Keep a
comment like `SHARPA (ROS)` on the schedule so others know it is in use.

The driver's own payload services (`~/get_payload_*`) do not work with these
controllers, so the check uses its own minimal read-only RMI client.

## Services

The status controller also offers the driver's services, for example
`~/switch_control_state`, `~/set_bool_io`, `~/set_num_reg`, `~/set_payload_value`,
`~/set_gen_override`, `~/read_error`. The launch calls none of them. They act on the
real controller; call them only on purpose. Example, regain motion control after
alarms are reset:

```bash
ros2 service call /crx5ia/left/fanuc_gpio_controller/switch_control_state \
  fanuc_msgs/srv/SwitchControlState "status: 1"
```

## Notes

- [config/robot_status_gpio.yaml](../../config/robot_status_gpio.yaml) configures no
  IO or register topics, so the status controller claims no command interfaces and
  cannot conflict with `forward_position_controller`. It is spawned separately; if
  it fails, the joint controllers still start, but the motion gate stays in
  `WAIT: <arm> robot_status missing or stale`.
- `dual_arm_readonly.launch.py` uses the driver's own launch and example GPIO
  configuration instead.
- Controller setup, required options (J519 and R912, or S636) and alarm recovery:
  [FANUC ROS 2 driver documentation](https://fanuc-corporation.github.io/fanuc_driver_doc/).
