"""Measure the force at which the FANUC DCS contact stop triggers while a person pushes a still arm.

The node only subscribes (wrench, robot_status, robot_status_ext): it never
publishes, calls services or sets parameters, so it cannot move the robot.

A *trial* starts when an arm's contact_stop_mode changes to STOP after it was SAFE
and ends when it is SAFE again. Push To Escape (ESCP) and further STOP periods in
between belong to the same trial (the person kept pushing after the stop). For each trial the force estimate (the driver's wrench, flange frame)
just before the status change, the peak over the preceding window and the time
the push took are kept. After the session, analyze() adds low-pass values so the
raw and filtered force at the trigger can be compared with the pendant limit.

ContactStopDetector and analyze() are independent of ROS so they can be tested offline.
"""
from collections import deque
from dataclasses import asdict, dataclass, field
import math

import numpy as np

from dual_crx_control.robot.hardware_check import CONTACT_STOP_MODES

STOP = 2
SAFE = 1
ARM_NAMES = {'left': '左臂', 'right': '右臂'}


def magnitude(force):
    return math.sqrt(sum(f * f for f in force))


@dataclass
class Trial:
    arm: str
    index: int                      # 1-based per arm
    t_trigger: float                # first STOP status, seconds since the session started
    force_at_trigger: tuple         # newest (fx, fy, fz) received before the STOP status [N]
    magnitude_at_trigger: float     # |F| of that sample [N]
    peak_magnitude: float           # max |F| over the window before the trigger [N]
    peak_force: tuple               # (fx, fy, fz) at that peak
    peak_before_trigger_s: float | None   # how long before the STOP status the peak was
    push_duration_s: float | None   # from |F| first above onset_n (after the last quiet moment) to the trigger
    previous_mode: str
    t_release: float | None = None  # first SAFE status after the trigger
    release_mode: str | None = None
    modes: list = field(default_factory=list)          # contact_stop modes during the trial, in order
    error_codes: list = field(default_factory=list)   # controller alarms seen during the trial
    lowpass: dict = field(default_factory=dict)       # filled by analyze()


class ContactStopDetector:
    """Turn wrench samples and contact_stop_mode updates into Trial records.

    Times are seconds on one clock (the caller uses the receive time of each message).
    """

    def __init__(self, arms, window_s=2.0, onset_n=5.0):
        self.arms = tuple(arms)
        self.window_s = window_s
        self.onset_n = onset_n
        self.history = {arm: deque() for arm in self.arms}    # (t, (fx, fy, fz), |F|)
        self.mode = {arm: None for arm in self.arms}
        self.trials = []
        self.open = {arm: None for arm in self.arms}
        self.armed = {arm: False for arm in self.arms}         # SAFE seen since the last trial
        self.session_peak = {arm: 0. for arm in self.arms}    # since the last trigger, for the live display

    def on_wrench(self, t, arm, force):
        force = tuple(float(f) for f in force)
        if not all(math.isfinite(f) for f in force):
            return
        value = magnitude(force)
        history = self.history[arm]
        history.append((t, force, value))
        while history and history[0][0] < t - self.window_s:
            history.popleft()
        self.session_peak[arm] = max(self.session_peak[arm], value)

    def on_status(self, t, arm, mode):
        """Return the new Trial when this update starts one, else None."""
        mode = int(mode)
        previous, self.mode[arm] = self.mode[arm], mode
        name = CONTACT_STOP_MODES.get(mode, str(mode))
        trial = self.open[arm]
        if trial is not None:
            if mode != previous:
                trial.modes.append(name)
            if mode == SAFE:
                trial.t_release, trial.release_mode = t, name
                self.open[arm] = None
        if mode == SAFE:
            self.armed[arm] = True
        elif mode == STOP and previous != STOP and self.armed[arm]:
            self.armed[arm] = False
            return self._start(t, arm, previous)
        return None

    def on_error(self, arm, code):
        trial = self.open[arm]
        if trial is not None and code and code not in trial.error_codes:
            trial.error_codes.append(code)

    def _start(self, t, arm, previous):
        samples = [s for s in self.history[arm] if s[0] <= t]
        if samples:
            last, peak = samples[-1], max(samples, key=lambda s: s[2])
            # The push starts after the last sample under onset_n before the peak.
            quiet = [s[0] for s in samples if s[2] < self.onset_n and s[0] <= peak[0]]
            above = [s[0] for s in samples if s[2] >= self.onset_n and (not quiet or s[0] > quiet[-1])]
            push = t - above[0] if above else None
            values = dict(force_at_trigger=last[1], magnitude_at_trigger=last[2],
                          peak_magnitude=peak[2], peak_force=peak[1], push_duration_s=push,
                          peak_before_trigger_s=t - peak[0])
        else:
            nan = (math.nan,) * 3
            values = dict(force_at_trigger=nan, magnitude_at_trigger=math.nan,
                          peak_magnitude=math.nan, peak_force=nan, push_duration_s=None,
                          peak_before_trigger_s=None)
        index = 1 + sum(1 for trial in self.trials if trial.arm == arm)
        trial = Trial(arm=arm, index=index, t_trigger=t, modes=['STOP'],
                      previous_mode=CONTACT_STOP_MODES.get(previous, str(previous)), **values)
        self.trials.append(trial)
        self.open[arm] = trial
        self.session_peak[arm] = 0.
        return trial

    def latest(self, arm):
        """(t, force, |F|) of the newest wrench sample, or None."""
        return self.history[arm][-1] if self.history[arm] else None


def replay(wrench_rows, events, arms, window_s=2.0):
    """Rebuild the trials of a saved session from wrench.csv and events.csv rows.

    wrench_rows: (t, arm, fx, fy, fz, ...); events: (t, arm, source, value).
    """
    names = {name: mode for mode, name in CONTACT_STOP_MODES.items()}
    detector = ContactStopDetector(arms, window_s=window_s)
    stream = [(float(r[0]), 0, r) for r in wrench_rows if r[1] in detector.arms]
    stream += [(float(e[0]), 1, e) for e in events if e[1] in detector.arms]
    for t, kind, row in sorted(stream, key=lambda x: (x[0], x[1])):
        if kind == 0:
            detector.on_wrench(t, row[1], row[2:5])
        elif row[2] == 'contact_stop':
            detector.on_status(t, row[1], names.get(row[3], -1))
        elif row[2] == 'error_code' and row[3] not in ('', 'N/A', 'None', '0'):
            detector.on_error(row[1], row[3])
    return detector.trials


def butterworth_lowpass(values, rate_hz, cutoff_hz):
    """Causal 2nd-order Butterworth low-pass along axis 0 (what an online filter would see)."""
    values = np.asarray(values, dtype=float)
    k = math.tan(math.pi * cutoff_hz / rate_hz)
    norm = 1. / (1. + math.sqrt(2.) * k + k * k)
    b0 = k * k * norm
    b1, b2 = 2. * b0, b0
    a1 = 2. * (k * k - 1.) * norm
    a2 = (1. - math.sqrt(2.) * k + k * k) * norm
    out = np.empty_like(values)
    x1 = x2 = y1 = y2 = values[0] if len(values) else 0.
    for i, x in enumerate(values):
        y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
        out[i] = y
        x2, x1, y2, y1 = x1, x, y1, y
    return out


def analyze(trials, wrench, cutoffs_hz=(8., 4.), rate_hz=500., window_s=2.0):
    """Add low-pass |F| at the trigger and its peak over the window to each trial.

    wrench maps arm -> array of rows (t, fx, fy, fz). The force is resampled on a
    uniform grid, filtered per axis, then the magnitude is taken.
    """
    for arm in {trial.arm for trial in trials}:
        rows = np.asarray(wrench.get(arm, ()), dtype=float)
        if len(rows) < 2:
            continue
        grid = np.arange(rows[0, 0], rows[-1, 0], 1. / rate_hz)
        if len(grid) < 2:
            continue
        axes = np.column_stack([np.interp(grid, rows[:, 0], rows[:, k]) for k in (1, 2, 3)])
        for cutoff in cutoffs_hz:
            filtered = np.linalg.norm(butterworth_lowpass(axes, rate_hz, cutoff), axis=1)
            for trial in trials:
                if trial.arm != arm:
                    continue
                at = np.searchsorted(grid, trial.t_trigger, side='right') - 1
                start = np.searchsorted(grid, trial.t_trigger - window_s)
                if at < 0:
                    continue
                trial.lowpass[f'{cutoff:g}Hz'] = {
                    'at_trigger': float(filtered[at]),
                    'peak': float(filtered[start:at + 1].max())}
    return trials


def format_trial(trial):
    fx, fy, fz = trial.force_at_trigger
    lines = [f'{ARM_NAMES.get(trial.arm, trial.arm)} 第 {trial.index} 次触发 (t={trial.t_trigger:.2f} s, '
             f'{trial.previous_mode} -> STOP)',
             f'  触发时 |F| = {trial.magnitude_at_trigger:.1f} N  (Fx {fx:+.1f}, Fy {fy:+.1f}, Fz {fz:+.1f})',
             f'  触发前峰值 |F| = {trial.peak_magnitude:.1f} N'
             + (f'（在 STOP 前 {trial.peak_before_trigger_s * 1e3:.0f} ms）'
                if trial.peak_before_trigger_s else '')]
    if trial.push_duration_s is not None:
        lines.append(f'  推的时长 ≈ {trial.push_duration_s:.2f} s')
    for name, values in trial.lowpass.items():
        lines.append(f'  低通 {name}: 触发时 {values["at_trigger"]:.1f} N, 峰值 {values["peak"]:.1f} N')
    if len(trial.modes) > 1:
        lines.append(f'  状态经过: {" -> ".join(trial.modes)}'
                     + ('（触发后继续推，进入了 Push To Escape，机械臂会被推动）' if 'ESCP' in trial.modes else ''))
    if trial.t_release is not None:
        lines.append(f'  {trial.t_release - trial.t_trigger:.2f} s 后恢复为 {trial.release_mode}')
    if trial.error_codes:
        lines.append(f'  控制柜报警: {", ".join(trial.error_codes)}')
    return '\n'.join(lines)


def summary_dict(trials, baseline, options):
    def clean(value):
        if isinstance(value, float) and not math.isfinite(value):
            return None
        if isinstance(value, (list, tuple)):
            return [clean(v) for v in value]
        if isinstance(value, dict):
            return {k: clean(v) for k, v in value.items()}
        return value

    per_arm = {}
    for arm in {trial.arm for trial in trials}:
        values = [t.magnitude_at_trigger for t in trials if t.arm == arm and math.isfinite(t.magnitude_at_trigger)]
        if values:
            per_arm[arm] = {'trials': len(values), 'min': min(values), 'max': max(values),
                            'mean': float(np.mean(values))}
    return clean({'options': options, 'baseline_force': baseline, 'per_arm': per_arm,
                  'trials': [asdict(t) for t in trials]})
