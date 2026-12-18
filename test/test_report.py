"""Report generation from synthetic run folders (no ROS)."""
import csv
import json
import math

import numpy as np
import pytest

from dual_crx_control.analysis.report import analyze, load_run, write_report, write_run_report

LAG = .09


def write_run(folder, *, step=True, trip_at=None, with_monitor=True):
    """A left-arm J1 run: target at 50 Hz, interpolated at 500 Hz, feedback = interpolated delayed by LAG."""
    folder.mkdir()
    start = np.array([.0, .5, -.5, 0., 1., 0.])
    t_target = np.arange(1., 9., .02)
    if step:
        # Two pulses: +2 deg on [2, 3.5) and [5, 6.5), held 1.5 s at each level.
        level = np.where(((t_target - 2.) // 1.5 % 2 == 0) & (t_target >= 2.) & (t_target < 8.), math.radians(2.), 0.)
    else:
        level = math.radians(3.) * np.sin(2 * math.pi * (t_target - 1.) / 1.5)
    t = np.arange(.5, 9.5, .002)
    target_now = np.interp(t, t_target, level, left=0., right=0.)
    # A critically damped second-order response stands in for the interpolator
    # (peak acceleration about 450 deg/s^2 for a 2 deg step, under the 937.5 table value).
    interp, rate, w = np.zeros_like(t), 0., 15.
    for i in range(1, len(t)):
        rate += (w * w * (target_now[i] - interp[i - 1]) - 2 * w * rate) * .002
        interp[i] = interp[i - 1] + rate * .002
    feedback = np.interp(t - LAG, t, interp, left=0.)
    with (folder / 'joints.csv').open('w', newline='') as stream:
        w = csv.writer(stream)
        w.writerow(['time_s', 'arm', 'source', *[f'J{i}_rad' for i in range(1, 7)]])
        for tt, q in zip(t_target, level):
            w.writerow([tt, 'left', 'target', *(start + [q, 0, 0, 0, 0, 0])])
        for tt, qi, qf in zip(t, interp, feedback):
            w.writerow([tt, 'left', 'interpolated', *(start + [qi, 0, 0, 0, 0, 0])])
            w.writerow([tt, 'left', 'feedback', *(start + [qf, 0, 0, 0, 0, 0])])
    if not with_monitor:
        return folder
    with (folder / 'wrench.csv').open('w', newline='') as stream:
        w = csv.writer(stream)
        w.writerow(['time_s', 'arm', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz'])
        for tt in t[::1]:
            fx = 25. if trip_at is not None and abs(tt - trip_at) < .01 else 3.
            w.writerow([tt, 'left', fx, -1., .5, 0, 0, 0])
            w.writerow([tt, 'right', 1., 1., 1., 0, 0, 0])
    with (folder / 'events.csv').open('w', newline='') as stream:
        w = csv.writer(stream)
        w.writerow(['time_s', 'source', 'value'])
        w.writerows([[.6, 'limiter', 'ARMED'], [.6, 'interpolation', 'ACTIVE'], [.6, 'left/error_code', 'N/A'],
                     [1., 'script', 'started'], [2., 'script', 'motion start']])
        if trip_at is not None:
            w.writerows([[trip_at, 'limiter', 'TRIPPED'], [trip_at + .05, 'interpolation', 'WAIT: collision limiter TRIPPED']])
    info = {'script': 'joint_step.py' if step else 'joint_sine.py', 'title': 'synthetic', 'arms': ['left'],
            'joint': 1, 'settings': [['阶跃', '+2°']], 'args': {'step_deg': 2.} if step else {},
            'interpolation': {'method': 'ruckig', 'acceleration_limit_fraction': 1., 'jerk_limit_fraction': 1.,
                              'input_rate_hz': 50., 'ruckig_target_timeout': .06, 'gc_freeze': True},
            'force_limit_n': 20., 'motion_start_s': 2., 'outcome': 'completed'}
    (folder / 'run.json').write_text(json.dumps(info))
    return folder


def test_step_run_metrics_and_verdict(tmp_path):
    result = analyze(load_run(write_run(tmp_path / '20261212_170000_joint_step')))
    assert result['verdict'] == {'level': 'ok', 'text': '通过', 'reasons': []}
    arm = result['arms'][0]
    assert (arm['arm'], arm['joint']) == ('left', 1)
    assert arm['metrics']['lag_ms'] == pytest.approx(LAG * 1e3, abs=4)
    assert arm['metrics']['err_rms'] < .05
    assert [round(s['delta_deg'], 6) for s in arm['steps']] == [2., -2., 2., -2.]
    assert all(s['peak_force'] == pytest.approx(3.) for s in arm['steps'])
    assert all(s['delay_50_ms'] > LAG * 1e3 for s in arm['steps'])
    assert result['max_force'] == {'left': 3., 'right': pytest.approx(1.)}
    assert ['插值', 'ruckig'] in result['settings'] and ['加速度比例', '1'] in result['settings']
    assert ['插值进程 GC 冻结', 'True'] in result['settings']
    assert result['time'] == '2026-12-12 17:00:00'


def test_trip_makes_the_run_critical(tmp_path):
    result = analyze(load_run(write_run(tmp_path / '20261212_170100_joint_sine', step=False, trip_at=7.)))
    assert result['verdict']['level'] == 'crit' and result['verdict']['text'] == '触发停机'
    assert result['max_force']['left'] == pytest.approx(25.)
    crit = [e for e in result['events'] if e['level'] == 'crit']
    assert [e['label'] for e in crit] == ['力限制器 TRIPPED']
    assert crit[0]['t'] == pytest.approx(7. - .5)          # relative to the first feedback sample
    warn = [e for e in result['events'] if e['level'] == 'warn']
    assert warn and warn[0]['label'].startswith('插值器 WAIT')
    assert result['arms'][0]['steps'] == []                 # a smooth sine has no target jumps


def test_files_and_legacy_run(tmp_path):
    folder = write_run(tmp_path / '20261212_170200_joint_step')
    summary_path, report_path = write_run_report(folder)
    summary = json.loads(summary_path.read_text())
    assert summary['verdict']['level'] == 'ok' and 'series' not in summary['arms'][0]
    html = report_path.read_text()
    assert '/*__DATA__*/null' not in html and '"runs":[' in html and '</html>' in html
    # A run recorded before run.json / wrench.csv / events.csv existed still renders.
    legacy = write_run(tmp_path / '20261211_120000_joint_sine', step=False, with_monitor=False)
    result = analyze(load_run(legacy))
    assert result['max_force'] == {} and result['events'] == [] and result['arms'][0]['joint'] == 1
    assert result['verdict']['level'] == 'warn' and result['verdict']['text'].startswith('无监控记录')
    combined = write_report([folder, legacy], tmp_path / 'out' / 'compare.html')
    data = json.loads(combined.read_text().split('const DATA = ', 1)[1].split(';\n', 1)[0])
    assert [r['id'] for r in data['runs']] == ['20261211_120000_joint_sine', '20261212_170200_joint_step']


def test_controller_contact_stop_is_critical(tmp_path):
    folder = write_run(tmp_path / '20261212_170300_joint_step')
    with (folder / 'events.csv').open('a', newline='') as stream:
        csv.writer(stream).writerows([[.6, 'left/contact_stop', 'SAFE'], [4., 'left/contact_stop', 'STOP'],
                                      [6., 'left/contact_stop', 'SAFE']])
    result = analyze(load_run(folder))
    assert result['verdict']['level'] == 'crit' and result['verdict']['text'] == '控制柜接触停止'
    labels = [e['label'] for e in result['events'] if e['source'] == 'left/contact_stop']
    assert labels == ['左臂接触停止：SAFE（已启用，正常）', '左臂接触停止触发（STOP）', '左臂接触停止：SAFE（已启用，正常）']


def test_controller_speed_scaling_is_a_warning(tmp_path):
    folder = write_run(tmp_path / '20261212_170400_joint_sine', step=False)
    with (folder / 'events.csv').open('a', newline='') as stream:
        csv.writer(stream).writerows([[.6, 'left/speed_scaling', '1.00'], [3., 'left/speed_scaling', '0.62'],
                                      [3.5, 'left/speed_scaling', '1.00']])
    result = analyze(load_run(folder))
    labels = [e['label'] for e in result['events'] if e['source'] == 'left/speed_scaling']
    assert labels == ['左臂控制柜速度缩放 0.62', '左臂控制柜速度缩放 1.00']
    assert result['verdict']['level'] == 'warn' and '控制柜降速' in result['verdict']['text']


# ---------- metrics used by check_motion.py ----------

def write_sine_run(folder, *, joints=(1, 2), arms=('left', 'right'), gain=.95, delay=.11, to_command=.014,
                   freq=.5, amplitude_deg=2., hiccup=None):
    """Multi-joint sine without envelope: command = target delayed, feedback = gain x target delayed."""
    folder.mkdir()
    start = {'left': np.array([0., .5, -.5, 0., 1., 0.]), 'right': np.array([-1.5, -.5, 3.6, 0., -1., 0.])}
    a, w = math.radians(amplitude_deg), 2 * math.pi * freq
    motion_start, duration = 2., 8.
    wave = lambda t: np.where((t >= motion_start) & (t <= motion_start + duration),
                              a * np.sin(w * (t - motion_start)), 0.)
    t_target, t = np.arange(1., 11., .01), np.arange(.5, 11.5, .002)
    t_feedback = t if hiccup is None else t[(t < hiccup) | (t > hiccup + .06)]   # 60 ms without feedback
    with (folder / 'joints.csv').open('w', newline='') as stream:
        out = csv.writer(stream)
        out.writerow(['time_s', 'arm', 'source', *[f'J{i}_rad' for i in range(1, 7)]])
        for arm in arms:
            for source, times, values in (('target', t_target, wave(t_target)),
                                          ('interpolated', t, wave(t - to_command)),
                                          ('feedback', t_feedback, gain * wave(t_feedback - delay))):
                for tt, v in zip(times, values):
                    q = start[arm].copy()
                    q[[j - 1 for j in joints]] += v
                    out.writerow([tt, arm, source, *q])
    info = {'script': 'joint_sine.py', 'title': 'synthetic', 'arms': list(arms), 'joint': joints[0],
            'joints': list(joints), 'settings': [], 'force_limit_n': 20., 'motion_start_s': motion_start,
            'outcome': 'completed', 'start_positions_rad': {s: list(start[s]) for s in arms},
            'args': {'period': 1 / freq, 'duration': duration, 'ramp_time': 1., 'continuous': False}}
    (folder / 'run.json').write_text(json.dumps(info))
    return folder


def test_multi_joint_sine_metrics(tmp_path):
    result = analyze(load_run(write_sine_run(tmp_path / '20261216_120000_joint_sine')))
    assert [(a['arm'], a['joint']) for a in result['arms']] == [('left', 1), ('left', 2), ('right', 1), ('right', 2)]
    assert result['joints_tested'] == [1, 2]
    for a in result['arms']:
        m = a['metrics']
        assert set(m['other_joints']) == {'J3', 'J4', 'J5', 'J6'}
        assert m['sine_freq_hz'] == pytest.approx(.5)
        assert m['gain'] == pytest.approx(.95, abs=1e-3) and m['gain_it'] == pytest.approx(1., abs=1e-3)
        assert m['delay_tg_it_ms'] == pytest.approx(14., abs=1.) and m['delay_tg_fb_ms'] == pytest.approx(110., abs=1.)
        assert m['lag_ms'] == pytest.approx(96., abs=3.)
        assert m['return_err_deg'] < 1e-6
        assert m['gap_fb_ms'] == pytest.approx(2., abs=.1) and m['gap_tg_ms'] == pytest.approx(10., abs=.1)
    # The 6 Hz runs of 2026-12-16: ~111 ms is more than half a period, still found.
    fast = analyze(load_run(write_sine_run(tmp_path / '20261216_120100_joint_sine', joints=(1,), arms=('left',),
                                           freq=4., amplitude_deg=.12, gain=.9)))
    m = fast['arms'][0]['metrics']
    assert m['delay_tg_fb_ms'] == pytest.approx(110., abs=1.) and m['gain'] == pytest.approx(.9, abs=2e-3)


def test_feedback_gap_and_missing_sine_window(tmp_path):
    gap = analyze(load_run(write_sine_run(tmp_path / '20261216_120200_joint_sine', joints=(3,), arms=('left',),
                                          hiccup=5.)))
    assert gap['arms'][0]['metrics']['gap_fb_ms'] == pytest.approx(62., abs=2.)
    # Steps and old runs have no sine metrics.
    step = analyze(load_run(write_run(tmp_path / '20261216_120300_joint_step')))
    assert step['arms'][0]['metrics']['gain'] is None and step['arms'][0]['metrics']['delay_tg_fb_ms'] is None


def test_step_residual_vibration(tmp_path):
    result = analyze(load_run(write_run(tmp_path / '20261216_120400_joint_step')))
    steps = result['arms'][0]['steps']
    residual = [s['residual_p2p_deg'] for s in steps]
    # The synthetic second-order response is still converging (about 0.017 deg): settle_p2p_deg
    # counts that creep, residual_p2p_deg (vibration above about 4 Hz) does not.
    assert len(residual) == 4 and all(r is not None and r < .005 for r in residual)
    assert all(.005 < s['settle_p2p_deg'] < .02 for s in steps)
    # A 12 Hz ring after each step shows up.
    folder = tmp_path / '20261216_120500_joint_step'
    write_run(folder)
    rows = list(csv.reader((folder / 'joints.csv').open()))
    for row in rows[1:]:
        if row[2] == 'feedback' and float(row[0]) > 2.5:
            row[3] = str(float(row[3]) + math.radians(.02) * math.sin(2 * math.pi * 12 * float(row[0])))
    with (folder / 'joints.csv').open('w', newline='') as stream:
        csv.writer(stream).writerows(rows)
    ringing = analyze(load_run(folder))
    assert min(s['residual_p2p_deg'] for s in ringing['arms'][0]['steps']) > max(residual) + .03
