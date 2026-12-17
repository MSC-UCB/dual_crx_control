# Code layout, tests and tools

## Scope

This package is the lowest layer and does only control and safety.

- **In scope:** the ROS 2 Jazzy connection to two FANUC CRX-5iA arms, a 500 Hz joint
  interpolator, and the protection around it (motion gate, collision force limiter,
  joint and derivative limits). Its only motion input is `/crx5ia/joint_targets`.
- **Out of scope:** application-level control such as admittance / force control,
  teleoperation retargeting, task logic and learning. These live in separate
  packages that send targets to this one. Do not add them here.
- **Boundary:** higher-layer packages may import this one, never the reverse. Their
  checks are functional, not safety: this layer does not rely on them, and they do
  not change its thresholds or limits.

Also included, to bring up and test this layer: test trajectories, keyboard jogging,
and recordings with HTML reports. The admittance hand-guiding GUI predates this scope
and is planned to move to its own package, `dual_crx_admittance`
([#7](https://github.com/MSC-UCB/dual_crx_control/issues/7)).

## Layout

| Folder | Content |
| --- | --- |
| `launch/` | Launch files |
| `config/` | Controllers, initial pose, payload, status reader, facing-circle preset |
| `urdf/` | Two-arm model with base placements and TCP offsets |
| `scripts/` | Entry points, installed for `ros2 run` (see below) |
| `src/dual_crx_control/` | Python package with the actual implementation |
| `test/` | Automated tests (offline or software mock, never a real robot) |
| `runs/` | Output of runs (git-ignored) |

Scripts, grouped by purpose. All are installed under their file name, except
`scripts/dev/` and `calibrate_arm_bases.py`, which run from the source tree.

```text
scripts/
  nodes/                   started by the launch files
    interpolation_node, collision_force_limiter.py, stream_recovery.py
  setup/                   preparation and checks
    move_to_default_pose.py, check_hardware.py, check_motion.py,
    check_payload.py, check_contact_stop.py, calibrate_arm_bases.py
  preplanned_trajectory/   test motions
    joint_sine.py, joint_step.py, cartesian_sine.py, cartesian_circle.py,
    facing_circle.py, cartesian_probe.py
  teleop/                  interactive control
    keyboard_control.py, admittance_hand_guiding.py
  analysis/                recording and evaluation
    record_joint_streams.py, analyze_latency.py, make_report.py, live_wrench.py
  dev/                     offline development tools
    smoke_motion.py, search_facing_circle.py, evaluate_quintic.py
```

Python package `dual_crx_control`:

| Module | Responsibility |
| --- | --- |
| `robot` | Joint names and order, robot description, FK/IK, stack and payload checks, stream recovery |
| `interpolation` | Interpolation node, backends (Ruckig, quintic, …), motion gate, target clients |
| `motion` | Motion controllers, joint test base and profiles, initial approach, circles, probe, `check_motion.py` runner (`motion_check_runner.py`) |
| `analysis` | Recording, plots, latency analysis, HTML reports; `motion_check.py`: check plan, clearance and criteria (pure functions, no ROS) |
| `teleop` | Keyboard control |
| `collision_force_limiter.py` | Collision force limiter |
| `runs.py` | `runs/<time>_<script>/` folders |

The native Ruckig extension is `dual_crx_control._ruckig`.

## Adding a joint test trajectory

`joint_sine.py` and `joint_step.py` share `motion/joint_test.py` (start, recording,
report) and `motion/profiles.py` (pure functions of time). For a new one: add a
profile function with a test in `test/test_profiles.py` that checks how it starts
and ends, and a short entry script in `scripts/preplanned_trajectory/`.

To add a case to `check_motion.py`, add it under `cases:` in
[config/check_motion.yaml](../../config/check_motion.yaml) and list it in a tier. It
must stay within the caps in `analysis/motion_check.py` (5°, 30°/s, 4 Hz).
`test/test_motion_check.py` checks the tier sizes.

## Tests

From the workspace root, after building:

```bash
colcon test --packages-select dual_crx_control
colcon test-result --verbose
```

Launch-level mock tests are opt-in with environment variables:

| Variable | Test |
| --- | --- |
| `MOTION_GATE_LAUNCH_TEST=1` | `test_motion_gate_launch.py`: gate states, second stack refused, crash stops launch |
| `STREAM_RECOVERY_LAUNCH_TEST=1` | `test_stream_recovery.py`: restart sequence against a mock controller manager |
| `SINGLE_ARM_ROS_MOCK=1` | `test_single_arm_launch.py`: single-arm chain with a synthetic wrench |
| `COLLISION_ROS_MOCK=1` | `test_collision_force_launch.py` |
| `ISSUE2_ROS_MOCK=1` | `test_ruckig_mock_launch.py`: Ruckig (positions only and with velocities) and quintic in mock |
| `CHECK_MOTION_LAUNCH_TEST=1` | `test_check_motion_launch.py`: `check_motion.py` dry run, a short run with a pose move, `Ctrl+C` (about 1.5 min) |
| `KEYBOARD_ROS_TEST=1` | `test_keyboard.py` |
| `ADMITTANCE_ROS_MOCK=1` (+ `ADMITTANCE_GUI_TEST=1` with a display) | `test_admittance_hand_guiding.py` |

Example, from the package folder:

```bash
ADMITTANCE_ROS_MOCK=1 ADMITTANCE_GUI_TEST=1 \
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 \
  python3 -m pytest -q test/test_admittance_hand_guiding.py
```

New tests go in `test/` and must be registered in `CMakeLists.txt`.

## Development tools

Run from the package folder after sourcing the workspace.

```bash
# End-to-end software scenarios (sine, Ctrl+C, Cartesian, circles) on an ideal mock robot
ROS_DOMAIN_ID=177 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 scripts/dev/smoke_motion.py

# Offline search for well-conditioned facing-circle placements; writes suggested YAML
python3 scripts/dev/search_facing_circle.py --gap 0.2

# Compare interpolation methods offline (see interpolation_methods.md)
python3 scripts/dev/evaluate_quintic.py
```

None of these start a FANUC driver or move a robot.

## Old script names

| Old | Now |
| --- | --- |
| `test2_j1_periotic.py`, `dual_test2_periodic.py` | `joint_sine.py --arms left` (or `right`) |
| `dual_test3_sychronized_motion.py` | `joint_sine.py --arms left right` |
| `dual_test3_sychronized_motion_infinite.py` | `joint_sine.py --arms left right --continuous` |
| `dual_test_5_cartesion_sychro_motion.py` | `cartesian_sine.py` |
| `dual_test_6_cartesian_circle_motion.py` | `cartesian_circle.py` |
| `dual_test_7_cartesian_facing_circle_motion.py` | `facing_circle.py` |
| `simple_motion.py` | `joint_step.py`, or `move_to_default_pose.py` |
| `dual_arm_teleop.launch.py`, `teleop_bridge`, `/teleop/*` | `dual_arm.launch.py` + `/crx5ia/joint_targets` |

Old names are no longer installed. Check with a fresh `install/` so stale copies do
not hide them.
