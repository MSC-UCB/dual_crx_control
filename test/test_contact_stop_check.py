"""Contact stop trigger detection and analysis (no ROS)."""
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest

from dual_crx_control.robot.contact_stop_check import (
    SAFE, STOP, ContactStopDetector, analyze, butterworth_lowpass, format_trial, summary_dict)

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'setup' / 'check_contact_stop.py'


def push(detector, arm, t0, t1, ramp_n_per_s, rate=500.):
    """Feed a force ramp along -y from t0 to t1; return the last time and force."""
    t = t0
    while t <= t1 + 1e-9:
        f = ramp_n_per_s * (t - t0)
        detector.on_wrench(t, arm, (0.2, -f, 0.1))
        t += 1. / rate
    return t, f


def test_trigger_records_force_before_status_and_release():
    d = ContactStopDetector(['left', 'right'], window_s=2., onset_n=5.)
    for t in np.arange(0., 1., .002):
        d.on_wrench(t, 'left', (.1, .1, .1))
    assert d.on_status(.5, 'left', SAFE) is None and d.on_status(.5, 'right', SAFE) is None
    push(d, 'left', 1., 3., 20.)          # reaches 40 N at t=3
    trial = d.on_status(3.001, 'left', STOP)
    assert trial is not None and (trial.arm, trial.index, trial.previous_mode) == ('left', 1, 'SAFE')
    assert trial.magnitude_at_trigger == pytest.approx(40., abs=.1)
    assert trial.force_at_trigger[1] == pytest.approx(-40., abs=.1)
    assert trial.peak_magnitude == pytest.approx(40., abs=.1)
    assert trial.push_duration_s == pytest.approx(3.001 - 1.25, abs=.01)   # |F| >= 5 N from t=1.25
    assert d.on_status(3.1, 'left', STOP) is None          # staying in STOP is the same trial
    d.on_error('left', 'SYST-xxx')
    d.on_status(4., 'left', SAFE)
    assert (trial.t_release, trial.release_mode, trial.error_codes) == (4., 'SAFE', ['SYST-xxx'])
    assert d.trials == [trial]


def test_no_trial_from_initial_stop_and_second_trial_counts_per_arm():
    d = ContactStopDetector(['left'])
    assert d.on_status(0., 'left', STOP) is None           # already STOP when we connect: not a measurement
    d.on_status(.5, 'left', SAFE)
    push(d, 'left', 1., 2., 30.)
    first = d.on_status(2.01, 'left', STOP)
    d.on_status(3., 'left', SAFE)
    push(d, 'left', 4., 5., 25.)
    second = d.on_status(5.01, 'left', STOP)
    assert (first.index, second.index) == (1, 2)
    # The second push started at t=4.2 (5 N at 25 N/s), not at the first push.
    assert second.push_duration_s == pytest.approx(5.01 - 4.2, abs=.01)
    assert d.session_peak['left'] == 0.                    # reset at each trigger


def test_lowpass_dc_gain_and_attenuation():
    rate = 500.
    t = np.arange(0, 4, 1 / rate)
    step = butterworth_lowpass(np.ones_like(t) * 10., rate, 4.)
    assert step[-1] == pytest.approx(10.)
    sine = butterworth_lowpass(np.sin(2 * math.pi * 12. * t), rate, 4.)
    assert np.abs(sine[len(t) // 2:]).max() < .15          # 12 Hz is cut by ~(4/12)^2


def test_analyze_and_summary():
    d = ContactStopDetector(['left'])
    d.on_status(0., 'left', SAFE)
    _, f = push(d, 'left', 0., 2., 25.)
    rows = [(t, .2, -25. * t, .1) for t in np.arange(0., 2.002, .002)]
    trial = d.on_status(2.001, 'left', STOP)
    analyze(d.trials, {'left': rows})
    # A slow ramp is barely delayed by a 4 Hz filter (lag ~ 1/(2 pi 4) * sqrt(2) ~ 56 ms -> ~1.4 N).
    assert trial.lowpass['8Hz']['at_trigger'] == pytest.approx(50., abs=1.5)
    assert trial.lowpass['4Hz']['at_trigger'] == pytest.approx(50., abs=2.5)
    assert '第 1 次触发' in format_trial(trial)
    summary = summary_dict(d.trials, {'left': {'mean_magnitude': .2}}, {'arms': ['left']})
    json.dumps(summary)
    assert summary['per_arm']['left']['trials'] == 1
    assert summary['per_arm']['left']['mean'] == pytest.approx(50., abs=.1)


def test_cli_arguments():
    spec = importlib.util.spec_from_file_location('check_contact_stop', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    args = module.parse_args(['--arms', 'left', '--limit-n', '50', '--trials', '3'])
    assert (args.arms, args.limit_n, args.trials) == (['left'], 50., 3)
    for bad in (['--limit-n', '200'], ['--trials', '-1'], ['--arms', 'left', 'left'], ['--window', '0']):
        with pytest.raises(SystemExit):
            module.parse_args(bad)


def test_escape_and_restop_belong_to_the_same_trial():
    d = ContactStopDetector(['left'])
    d.on_status(0., 'left', SAFE)
    push(d, 'left', 1., 2., 20.)
    first = d.on_status(2.01, 'left', STOP)
    assert d.on_status(2.03, 'left', 4) is None             # ESCP: still pushing, the arm yields
    assert d.on_status(3.2, 'left', STOP) is None           # back to STOP: not a new trigger
    assert first.t_release is None
    d.on_status(3.7, 'left', SAFE)
    assert (first.modes, first.t_release, len(d.trials)) == (['STOP', 'ESCP', 'STOP', 'SAFE'], 3.7, 1)
    assert 'Push To Escape' in format_trial(first)


def test_replay_matches_live_detection_and_peak_timing():
    from dual_crx_control.robot.contact_stop_check import replay
    rows, events = [], [(0., 'left', 'contact_stop', 'SAFE')]
    for t in np.arange(0., 3., .002):
        f = 50. * math.exp(-((t - 1.8) / .1) ** 2)          # a quick tap peaking at t=1.8
        rows.append((t, 'left', f, 0., 0., 0., 0., 0.))
    events += [(2.0, 'left', 'contact_stop', 'STOP'), (2.0, 'left', 'contact_stop', 'ESCP'),
               (2.1, 'left', 'contact_stop', 'STOP'), (2.5, 'left', 'error_code', 'SYST-320'),
               (2.6, 'left', 'contact_stop', 'SAFE')]
    trials = replay(rows, events, ['left'])
    assert len(trials) == 1
    trial = trials[0]
    assert trial.peak_magnitude == pytest.approx(50., abs=.1)
    assert trial.peak_before_trigger_s == pytest.approx(.2, abs=.005)
    assert trial.magnitude_at_trigger == pytest.approx(50. * math.exp(-4), abs=.2)
    assert trial.error_codes == ['SYST-320'] and trial.t_release == 2.6


def test_live_wrench_arguments_and_lowpass():
    path = Path(__file__).resolve().parents[1] / 'scripts' / 'analysis' / 'live_wrench.py'
    spec = importlib.util.spec_from_file_location('live_wrench', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    args = module.parse_args(['--arms', 'right', 'left', '--contact-stop-n', '66'])
    assert (args.arms, args.contact_stop_n, args.threshold_n, args.window) == (['left', 'right'], 66., 20., 10.)
    for bad in (['--window', '0'], ['--window', '500'], ['--lowpass-hz', '-1'], ['--arms', 'left', 'left']):
        with pytest.raises(SystemExit):
            module.parse_args(bad)
    raw = module.LowPass(0.)
    assert raw(0., (1., 2., 3.)) == (1., 2., 3.)
    lp = module.LowPass(4.)
    lp(0., (0., 0., 0.))
    out = [lp(i * .002, (10., 0., 0.))[0] for i in range(1, 1001)]
    assert 0 < out[0] < 1 and out[-1] == pytest.approx(10., abs=1e-3)
    buffers = module.Buffers(['left'], 1., 0.)
    buffers.add('left', (3., 4., 0.))
    rows, peak, mode, error, last = buffers.snapshot('left')
    assert rows[-1][4] == pytest.approx(5.) and peak == pytest.approx(5.) and mode is None
