# Recordings and reports

## Where output goes

Every run that saves something gets its own folder in this package:
`runs/<YYYYmmdd_HHMMSS>_<script>/`, for example `runs/20261211_150312_joint_sine/`.
Folders sort by start time; `runs/` is git-ignored.

- Another parent folder for one run: `--output-dir` (or parameter `output_dir`).
- Another default root: environment variable `DUAL_CRX_RUNS_DIR`.

## What a run contains

All trajectory scripts (saved on normal end or `Ctrl+C`):

| File | Content |
| --- | --- |
| `joints.csv` | `time_s,arm,source,J1_rad..J6_rad`; source is `target`, `interpolated` or `feedback` |
| `left_joints.png`, `right_joints.png` | Six-joint plots |
| `axis_*`, `circle_*` (.csv/.png/.json) | Cartesian scripts: TCP motion from forward kinematics |

`joint_sine.py` and `joint_step.py` also write:

| File | Content |
| --- | --- |
| `report.html` | **Open this.** Verdict (pass / near a limit / stopped), max force, tracking lag, peak velocity and acceleration vs. the controller table, step table. Works offline |
| `summary.json` | The same numbers, machine-readable, per arm and tested joint. Also: `return_err_deg` (last 0.2 s vs. start), `gap_fb_ms` / `gap_it_ms` / `gap_tg_ms` (longest feedback / 500 Hz command / target gap while moving), `other_joints` / `other_joints_final` (largest / final deviation of the joints not under test), and for sines `gain`, `delay_tg_fb_ms` and `fit_resid_deg` from a fit at the known frequency. Step rows add `settle_p2p_deg` (peak to peak after settling, including the slow creep to the target) and `residual_p2p_deg` (vibration only: the same window minus a 0.2 s moving average, about 4 Hz and up) |
| `run.json` | Settings, start pose, interpolator method and limits, limiter threshold, how the run ended |
| `wrench.csv` | Force/torque of both arms |
| `events.csv` | Limiter and interpolator state changes, controller alarms, contact stop, script events |

Regenerate a report, or compare runs on one page:

```bash
ros2 run dual_crx_control make_report.py runs/<time>_joint_step                     # rewrite in place
ros2 run dual_crx_control make_report.py runs/<A> runs/<B> runs/<C> -o compare.html
```

`check_motion.py` writes one folder for the whole check,
`runs/<time>_check_motion/`, with the case runs under `cases/`:

| File | Content |
| --- | --- |
| `report.html` | **Open this.** Verdict, scope, arm × joint grid per pose, configuration fingerprint, case table with the failed checks; each case links to its own `report.html` |
| `suite.json` | Plan, clearance, every check of every case (`arm` is the arm it was measured on, `null` for checks of the whole case), fingerprint |
| `suite_events.csv` | Gate and limiter states, alarms and stack warnings for the whole check, including pose moves |
| `cases/<time>_joint_sine/`, `cases/<time>_joint_step/` | Each case's run folder (files above), in case order |
| `cases/<nnn>_<pose>_<arms>_<joints>_<case>.log` | Console output of each case's script; `nnn` is the number printed as `[nnn/total]` |
| `move_to_<pose>.log` | Console output of each pose move |

## Recording other sources

Keyboard control and external teleoperation do not record. Run the recorder next to
them and press `Ctrl+C` to save:

```bash
ros2 run dual_crx_control record_joint_streams.py   # -> runs/<time>_record_joint_streams/
```

## Tracking delay

```bash
ros2 run dual_crx_control analyze_latency.py runs/<time>_joint_sine/joints.csv
# -> runs/<time>_analyze_latency/latency.json
```

Prints delay, correlation and gain per joint between interpolated command and
feedback. Normal on hardware: about 90 ms delay, gain about 0.99.

## Force

Live plot of the flange force (any running launch, read-only is enough):

```bash
ros2 run dual_crx_control live_wrench.py                        # left arm
ros2 run dual_crx_control live_wrench.py --arms left right --window 20
```

Shows Fx, Fy, Fz, |F|, peak |F| (key `r` resets), the contact stop state and alarms.
Dashed lines mark the 20 N limiter threshold. It only subscribes.

Raw topic (N and N·m):

```bash
ros2 topic echo /crx5ia/left/force_torque_sensor_broadcaster/wrench
```

## Reading the data correctly

- Timestamps are local publish/receive times, not the robot's execution time.
  Measured delays include feedback transport.
- TCP traces are computed from joint feedback (forward kinematics), not measured
  externally.
- Force is the controller's estimate from joint torques, not a force sensor. It is
  not zero during fast free motion.
- Plots are thinned to about 10,000 points per trace; the CSV files are complete.
