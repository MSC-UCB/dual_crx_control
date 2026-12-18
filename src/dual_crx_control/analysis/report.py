"""Summaries and self-contained HTML reports for joint test runs.

A run folder (see motion/joint_test.py) holds joints.csv and, for runs recorded
since 2026-12-12, run.json, wrench.csv and events.csv. write_run_report() adds
summary.json (metrics, steps, events, verdict) and report.html next to them;
write_report() combines several runs into one page. Missing optional files only
leave the matching parts of the report empty.

    ros2 run dual_crx_control make_report.py runs/<time>_joint_step [more runs...] [-o report.html]
"""

import argparse
import csv
import json
import math
from pathlib import Path
import warnings

import numpy as np

GRID_S = .008                      # controller Stream Motion period
DEFAULT_FORCE_LIMIT_N = 20.        # collision_force_limiter default
WARN_FORCE_FRACTION = .75
WARN_ACCELERATION_FRACTION = .9
# J519 full payload, most conservative bin (deg/s^2); same table as interpolation/ruckig.py.
CONTROLLER_ACCELERATION_LIMIT_DEG = (937.5, 937.5, 1125.0, 1406.25, 1406.25, 1406.25)
ARM_NAMES = {'left': '左臂', 'right': '右臂'}
CONTACT_STOP_LABELS = {
    'SAFE': '接触停止：SAFE（已启用，正常）', 'STOP': '接触停止触发（STOP）',
    'DSBL': '接触停止：DSBL（未启用）', 'ESCP': '接触停止：ESCP（推开逃离中）', 'NONE': '接触停止：NONE',
}
SCRIPT_EVENTS = {
    'started': '脚本开始', 'motion start': '开始运动', 'motion end': '运动结束',
    'completed': '完成，回到起点', 'stopped smoothly (Ctrl+C)': '平滑停止完成',
}


def template_path():
    source = Path(__file__).resolve().parents[3] / 'templates' / 'report.html'
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('dual_crx_control')) / 'templates' / 'report.html'


# ---------- loading ----------

def _read_csv(path):
    if not path.is_file():
        return []
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def load_run(run_dir):
    run_dir = Path(run_dir)
    info_path = run_dir / 'run.json'
    info = json.loads(info_path.read_text()) if info_path.is_file() else {}
    joints = {}
    for row in _read_csv(run_dir / 'joints.csv'):
        joints.setdefault(row['arm'], {}).setdefault(row['source'], []).append(
            [float(row['time_s'])] + [float(row[f'J{j}_rad']) for j in range(1, 7)])
    joints = {arm: {k: np.asarray(v) for k, v in s.items()} for arm, s in joints.items()}
    if not joints:
        raise ValueError(f'{run_dir}: joints.csv missing or empty')
    wrench = {}
    for row in _read_csv(run_dir / 'wrench.csv'):
        wrench.setdefault(row['arm'], []).append(
            (float(row['time_s']), max(abs(float(row[k])) for k in ('fx', 'fy', 'fz'))))
    wrench = {arm: np.asarray(v) for arm, v in wrench.items()}
    events = [(float(r['time_s']), r['source'], r['value']) for r in _read_csv(run_dir / 'events.csv')]
    return {'dir': run_dir, 'info': info, 'joints': joints, 'wrench': wrench, 'events': events}


# ---------- analysis ----------

def _tested_joints(run, arm):
    """Joints the run moved on purpose: run.json `joints` (several in phase), else `joint`."""
    info = run['info']
    if info.get('joints'):
        return [int(j) for j in info['joints']]
    if info.get('joint'):
        return [int(info['joint'])]
    target = run['joints'][arm].get('target')
    if target is None or not len(target):
        return [1]
    return [int(np.argmax(np.ptp(target[:, 1:], axis=0))) + 1]


def _arms(run):
    arms = run['info'].get('arms') or [a for a, s in run['joints'].items() if 'target' in s]
    return [a for a in arms if a in run['joints']]


def best_lag(t, q, ref_t, ref_q, window, max_lag=.3, step=.002):
    """Delay of q behind ref (RMS-minimizing shift) inside window, or None."""
    m = (t >= window[0] + max_lag) & (t <= window[1])
    if m.sum() < 20 or np.ptp(np.interp(t[m], ref_t, ref_q)) < 1e-6:
        return None
    lags = np.arange(0., max_lag, step)
    rms = [np.sqrt(np.mean((np.interp(t[m] - lag, ref_t, ref_q) - q[m]) ** 2)) for lag in lags]
    return float(lags[int(np.argmin(rms))])


def max_gap_ms(times, window):
    """Longest interval [ms] between consecutive samples that overlaps window, or None."""
    t = np.sort(np.asarray(times, dtype=float))
    if len(t) < 2:
        return None
    gaps = np.diff(t)
    m = (t[:-1] <= window[1]) & (t[1:] >= window[0])
    return float(gaps[m].max() * 1e3) if m.any() else None


def sine_fit(t, q, freq):
    """Least-squares q ≈ c + A·sin(ωt + φ) at a known frequency; (A, φ, residual RMS)."""
    w = 2. * math.pi * freq
    basis = np.column_stack((np.sin(w * t), np.cos(w * t), np.ones_like(t)))
    coef = np.linalg.lstsq(basis, q, rcond=None)[0]
    a, b = coef[0], coef[1]
    residual = q - basis @ coef
    return float(math.hypot(a, b)), float(math.atan2(b, a)), float(np.sqrt(np.mean(residual ** 2)))


def sine_window(info):
    """Full-amplitude part of a finite joint_sine run (recording time), with margin for the response."""
    args = info.get('args') or {}
    start = info.get('motion_start_s')
    if info.get('script') != 'joint_sine.py' or start is None or args.get('continuous'):
        return None
    try:
        period, duration, ramp = float(args['period']), float(args['duration']), float(args['ramp_time'])
    except (KeyError, TypeError, ValueError):
        return None
    lo, hi = start + ramp + .25, start + duration - ramp
    return (lo, hi) if hi - lo >= max(period, .5) else None


def sine_response(tg, it, fb, j, freq, window, coarse_lag):
    """Gain and delay of the interpolated command and the feedback against the target sine.

    The fitted phase gives the delay modulo one period; the feedback delay is taken
    as the value closest to target->command delay + coarse_lag (command->feedback).
    """
    fits = {}
    for name, x in (('tg', tg), ('it', it), ('fb', fb)):
        m = (x[:, 0] >= window[0]) & (x[:, 0] <= window[1])
        if m.sum() < 20:
            return None
        fits[name] = sine_fit(x[m, 0], x[m, j], freq)
    amp, phase = fits['tg'][0], fits['tg'][1]
    if amp < 1e-9:
        return None
    period, w = 1. / freq, 2. * math.pi * freq

    def delay(other):
        return ((phase - fits[other][1]) / w) % period

    to_it = delay('it')
    to_it = to_it - period if to_it >= period / 2 else to_it
    raw = delay('fb')
    to_fb = raw + period * round((to_it + coarse_lag - raw) / period)
    return {'sine_freq_hz': freq, 'gain': fits['fb'][0] / amp, 'gain_it': fits['it'][0] / amp,
            'delay_tg_it_ms': to_it * 1e3, 'delay_tg_fb_ms': to_fb * 1e3,
            'fit_resid_deg': math.degrees(fits['fb'][2])}


SINE_KEYS = ('sine_freq_hz', 'gain', 'gain_it', 'delay_tg_it_ms', 'delay_tg_fb_ms', 'fit_resid_deg')


def _binned_max(t, values, g0, n):
    out = np.full(n, -np.inf)
    idx = np.floor((t - g0) / GRID_S).astype(int)
    ok = (idx >= 0) & (idx < n)
    np.maximum.at(out, idx[ok], values[ok])
    out[~np.isfinite(out)] = np.nan
    return out


def _steps(tg, j, fb, it_a_t, it_a, force_t, force, min_jump):
    """Response to each target jump larger than min_jump [rad]."""
    jumps = np.where(np.abs(np.diff(tg[:, j])) > min_jump)[0] + 1
    rows = []
    for k, i in enumerate(jumps):
        t0 = tg[i, 0]
        t1 = tg[jumps[k + 1], 0] if k + 1 < len(jumps) else max(tg[-1, 0], fb[-1, 0])
        old, new = tg[i - 1, j], tg[i, j]
        delta = new - old
        sign = math.copysign(1., delta)
        m = (fb[:, 0] >= t0) & (fb[:, 0] < t1)
        progress = sign * (fb[m, j] - old) / abs(delta)
        times = fb[m, 0] - t0

        def crossing(level):
            hit = np.where(progress >= level)[0]
            return float(times[hit[0]]) if len(hit) else None

        t10, t50, t90 = crossing(.1), crossing(.5), crossing(.9)
        ma = (it_a_t >= t0) & (it_a_t < t1)
        mf = (force_t >= t0) & (force_t < t1)
        # After settling: feedback from 0.2 s after reaching 90 % until the next jump.
        # settle_p2p_deg: its peak to peak, including the slow creep to the target (J2
        # under gravity). residual_p2p_deg: vibration only, after removing a 0.2 s moving
        # average (keeps roughly 4 Hz and up; the known jerk >= 0.45 mode is 10-14 Hz).
        settled = None if t90 is None else fb[m][times >= t90 + .2]
        rows.append({
            't': float(t0), 'delta_deg': math.degrees(delta),
            'delay_50_ms': None if t50 is None else t50 * 1e3,
            'rise_10_90_ms': None if t10 is None or t90 is None else (t90 - t10) * 1e3,
            'overshoot_pct': float(max(0., (progress.max() - 1.) * 100.)) if len(progress) else None,
            'peak_acc_it': float(np.degrees(np.abs(it_a[ma]).max())) if ma.any() else None,
            'peak_force': float(np.nanmax(force[mf])) if mf.any() and np.isfinite(force[mf]).any() else None,
            'settle_p2p_deg': None if settled is None or len(settled) < 10 else float(np.degrees(np.ptp(settled[:, j]))),
            'residual_p2p_deg': _vibration_p2p_deg(settled, j),
        })
    return rows


VIBRATION_WINDOW_S = .2


def _vibration_p2p_deg(samples, j, window=VIBRATION_WINDOW_S):
    """Peak to peak of samples[:, j] minus its centred moving average over `window` s (None if too short)."""
    if samples is None or len(samples) < 10:
        return None
    dt = float(np.median(np.diff(samples[:, 0])))
    n = max(3, int(round(window / dt)) if dt > 0 else 0)
    if len(samples) < n + 10:
        return None
    x = samples[:, j]
    mean = np.convolve(x, np.ones(n) / n, mode='valid')
    start = (n - 1) // 2
    return float(np.degrees(np.ptp(x[start:start + len(mean)] - mean)))


def _events(run, motion_start):
    out, alarm = [], {}
    for t, source, value in run['events']:
        level, label = 'info', f'{source}: {value}'
        if source == 'limiter':
            label = f'力限制器 {value}'
            level = 'crit' if value.startswith('TRIPPED') else 'info'
        elif source == 'interpolation':
            label = f'插值器 {value[:90]}'
            level = 'warn' if motion_start is not None and t > motion_start and not value.startswith('ACTIVE') else 'info'
        elif source.endswith('/error_code'):
            arm = source.split('/')[0]
            if value in ('', 'N/A', 'None', '0'):
                if alarm.get(arm):
                    label, level = f'{ARM_NAMES.get(arm, arm)}报警清除', 'info'
                    alarm[arm] = False
                else:
                    continue
            else:
                label, level = f'{ARM_NAMES.get(arm, arm)}控制柜报警 {value}', 'crit'
                alarm[arm] = True
        elif source.endswith('/speed_scaling'):
            arm = ARM_NAMES.get(source.split('/')[0], source)
            try:
                scale = float(value)
            except ValueError:
                continue
            if motion_start is None or t < motion_start:
                if scale >= .99:
                    continue
            label = f'{arm}控制柜速度缩放 {scale:.2f}'
            level = 'warn' if scale < .99 else 'info'
        elif source.endswith('/contact_stop'):
            arm = ARM_NAMES.get(source.split('/')[0], source)
            label = CONTACT_STOP_LABELS.get(value, f'接触停止状态 {value}')
            label = f'{arm}{label}'
            level = 'crit' if value == 'STOP' else 'info'
        elif source == 'script':
            if value.startswith('stopped sending:'):
                label, level = '停止发送目标：' + value.split(':', 1)[1].strip(), 'warn'
            elif value.startswith('stop requested'):
                label = 'Ctrl+C：开始平滑停止'
            else:
                label = SCRIPT_EVENTS.get(value, value)
        out.append({'t': t, 'source': source, 'label': label, 'level': level})
    return out


def analyze(run):
    info = run['info']
    arms = _arms(run)
    force_limit = float(info.get('force_limit_n') or DEFAULT_FORCE_LIMIT_N)
    fbs = [run['joints'][a]['feedback'] for a in arms if 'feedback' in run['joints'][a]]
    if not fbs:
        raise ValueError(f'{run["dir"]}: no feedback recorded')
    g0 = min(fb[0, 0] for fb in fbs)
    n = int((max(fb[-1, 0] for fb in fbs) - g0) / GRID_S) + 1
    g = g0 + GRID_S * np.arange(n)

    force = {arm: _binned_max(w[:, 0], w[:, 1], g0, n) for arm, w in run['wrench'].items() if len(w)}
    with warnings.catch_warnings():   # bins with no wrench sample in any arm stay NaN
        warnings.simplefilter('ignore', RuntimeWarning)
        force_any = np.nanmax(np.vstack(list(force.values())), axis=0) if force else np.full(n, np.nan)
    max_force = {arm: (float(np.nanmax(f)) if np.isfinite(f).any() else None) for arm, f in force.items()}

    motion_start = info.get('motion_start_s')
    events = _events(run, motion_start)
    step_script = info.get('script') == 'joint_step.py'
    step_deg = (info.get('args') or {}).get('step_deg')

    window_sine = sine_window(info)
    args = info.get('args') or {}
    starts = info.get('start_positions_rad') or {}
    per_arm = []
    for arm, j in ((arm, j) for arm in arms for j in _tested_joints(run, arm)):
        s = run['joints'][arm]
        joints = _tested_joints(run, arm)
        fb, it, tg = s.get('feedback'), s.get('interpolated'), s.get('target')
        if fb is None or it is None or tg is None or min(len(fb), len(it), len(tg)) < 2:
            continue
        start = fb[0, j]
        commanded_start = starts[arm][j - 1] if arm in starts else start
        final = fb[fb[:, 0] >= fb[-1, 0] - .2, j]
        fb_q, it_q = np.interp(g, fb[:, 0], fb[:, j]), np.interp(g, it[:, 0], it[:, j])
        fb_v, it_v = np.gradient(fb_q, GRID_S), np.gradient(it_q, GRID_S)
        fb_a, it_a = np.gradient(fb_v, GRID_S), np.gradient(it_v, GRID_S)
        window = (tg[0, 0], tg[-1, 0])
        lag = best_lag(fb[:, 0], fb[:, j], it[:, 0], it[:, j], window)
        err = fb_q - np.interp(g - (lag or 0.), it[:, 0], it[:, j])
        m = (g >= window[0] + (lag or 0.)) & (g <= window[1])
        table = CONTROLLER_ACCELERATION_LIMIT_DEG[j - 1]
        min_jump = math.radians(.5 * abs(step_deg)) if step_script and step_deg else math.radians(1.)
        steps = _steps(tg, j, fb, g, it_a, g, force_any, min_jump)
        sine = None
        if window_sine is not None:
            sine = sine_response(tg, it, fb, j, 1. / float(args['period']), window_sine, lag if lag is not None else .09)
        if not step_script:
            for row in steps:
                events.append({'t': row['t'], 'source': f'{arm}/target', 'level': 'warn',
                               'label': f'{ARM_NAMES.get(arm, arm)}目标阶跃 {row["delta_deg"]:+.2f}°'})
            steps = []
        per_arm.append({
            'arm': arm, 'joint': j, 'steps': steps,
            'metrics': {
                'lag_ms': None if lag is None else lag * 1e3,
                'err_rms': float(np.degrees(np.sqrt(np.mean(err[m] ** 2)))) if m.any() else None,
                'err_max': float(np.degrees(np.abs(err[m]).max())) if m.any() else None,
                'peak_vel_it': float(np.degrees(np.abs(it_v).max())),
                'peak_vel_fb': float(np.degrees(np.abs(fb_v).max())),
                'peak_acc_it': float(np.degrees(np.abs(it_a).max())),
                'peak_acc_fb': float(np.degrees(np.abs(fb_a).max())),
                'acc_table': table,
                'other_joints': {f'J{k}': float(np.degrees(np.abs(fb[:, k] - fb[0, k]).max()))
                                 for k in range(1, 7) if k not in joints},
                # Same joints at the end: mean of the last 0.2 s vs the first sample.
                'other_joints_final': {f'J{k}': float(np.degrees(abs(fb[fb[:, 0] >= fb[-1, 0] - .2, k].mean()
                                                                     - fb[0, k])))
                                       for k in range(1, 7) if k not in joints},
                'return_err_deg': float(np.degrees(abs(final.mean() - commanded_start))),
                'gap_fb_ms': max_gap_ms(fb[:, 0], window),
                'gap_it_ms': max_gap_ms(it[:, 0], window),
                'gap_tg_ms': max_gap_ms(tg[:, 0], window),
                **{k: (sine or {}).get(k) for k in SINE_KEYS},
            },
            'series': {
                'fb_q': np.degrees(fb_q - start), 'it_q': np.degrees(it_q - start),
                'fb_v': np.degrees(fb_v), 'it_v': np.degrees(it_v),
                'fb_a': np.degrees(fb_a), 'it_a': np.degrees(it_a), 'err': np.degrees(err),
                'tg_t': tg[:, 0] - g0, 'tg_q': np.degrees(tg[:, j] - start),
            },
        })
    events.sort(key=lambda e: e['t'])
    for e in events:                     # all times relative to the first feedback sample
        e['t'] -= g0
    for a in per_arm:
        for row in a['steps']:
            row['t'] -= g0

    outcome = info.get('outcome', '')
    reasons = []
    if any(e['source'] == 'limiter' and e['level'] == 'crit' for e in events):
        reasons.append(('crit', '触发停机'))
    if any(e['source'].endswith('/speed_scaling') and e['level'] == 'warn' for e in events):
        reasons.append(('warn', '控制柜降速（协作速度缩放 < 1）'))
    if any(e['source'].endswith('/contact_stop') and e['level'] == 'crit' for e in events):
        reasons.append(('crit', '控制柜接触停止'))
    if any(e['source'].endswith('/error_code') and e['level'] == 'crit' for e in events):
        reasons.append(('crit', '控制柜报警'))
    if outcome.startswith('failed'):
        reasons.append(('crit', '脚本中止'))
    fmax = max([v for v in max_force.values() if v is not None], default=None)
    if fmax is not None and fmax > WARN_FORCE_FRACTION * force_limit and fmax <= force_limit:
        reasons.append(('warn', f'力接近阈值（{fmax:.1f} N）'))
    for a in per_arm:
        frac = a['metrics']['peak_acc_it'] / a['metrics']['acc_table']
        if frac > WARN_ACCELERATION_FRACTION:
            reasons.append(('warn', f'{ARM_NAMES.get(a["arm"], a["arm"])}加速度达到表上限的 {frac:.0%}'))
    if outcome.startswith('interrupted'):
        reasons.append(('warn', '手动中断'))
    if not run['events'] and not run['wrench']:
        reasons.append(('warn', '无监控记录，无法判断是否停机或报警'))
    level = 'crit' if any(r[0] == 'crit' for r in reasons) else 'warn' if reasons else 'ok'
    verdict = {'level': level, 'text': reasons[0][1] if reasons else '通过', 'reasons': [r[1] for r in reasons]}

    name = run['dir'].name
    stamp = name[:15]
    when = f'{stamp[:4]}-{stamp[4:6]}-{stamp[6:8]} {stamp[9:11]}:{stamp[11:13]}:{stamp[13:15]}' \
        if len(stamp) == 15 and stamp[8] == '_' else name
    interp = info.get('interpolation') or {}
    settings = [list(p) for p in info.get('settings', [])]
    for key, label in (('method', '插值'), ('acceleration_limit_fraction', '加速度比例'),
                       ('jerk_limit_fraction', 'jerk 比例'), ('input_rate_hz', '插值输入频率'),
                       ('gc_freeze', '插值进程 GC 冻结')):
        if interp.get(key) is not None:
            settings.append([label, f'{interp[key]:g}' if isinstance(interp[key], float) else str(interp[key])])
    return {
        'id': name, 'dir': str(run['dir']), 'time': when,
        'title': info.get('title') or name, 'script': info.get('script') or name.split('_', 2)[-1] + '.py',
        'outcome': outcome, 'settings': settings,
        'arms_tested': arms, 'joints_tested': sorted({a['joint'] for a in per_arm}), 'verdict': verdict, 'force_limit': force_limit,
        'max_force': max_force, 'events': events, 'arms': per_arm,
        'grid': {'dt': GRID_S, 'n': n},
        'force': {arm: f for arm, f in force.items()},
        'note': info.get('note', ''),
    }


# ---------- output ----------

def _round(values, digits):
    return [None if not math.isfinite(v) else round(float(v), digits) for v in values]


def _page_data(result):
    digits = {'fb_q': 3, 'it_q': 3, 'err': 3, 'tg_q': 3, 'tg_t': 3, 'fb_v': 1, 'it_v': 1, 'fb_a': 0, 'it_a': 0}
    data = {k: v for k, v in result.items() if k not in ('arms', 'force')}
    data['arms'] = [{**{k: v for k, v in a.items() if k != 'series'},
                     'series': {k: _round(v, digits[k]) for k, v in a['series'].items()}} for a in result['arms']]
    data['force'] = {arm: _round(f, 1) for arm, f in result['force'].items()}
    return data


def summary(result):
    """JSON-serializable summary without time series."""
    return {k: v for k, v in result.items() if k not in ('force', 'grid')} | {
        'arms': [{k: v for k, v in a.items() if k != 'series'} for a in result['arms']]}


def render(results):
    payload = json.dumps({'runs': [_page_data(r) for r in results]}, ensure_ascii=False,
                         separators=(',', ':')).replace('</', '<\\/')
    return template_path().read_text().replace('/*__DATA__*/null', payload)


def write_run_report(run_dir):
    run_dir = Path(run_dir)
    result = analyze(load_run(run_dir))
    summary_path, report_path = run_dir / 'summary.json', run_dir / 'report.html'
    summary_path.write_text(json.dumps(summary(result), ensure_ascii=False, indent=2) + '\n')
    report_path.write_text(render([result]))
    return summary_path, report_path


def write_report(run_dirs, output):
    results = sorted((analyze(load_run(d)) for d in run_dirs), key=lambda r: r['id'])
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(render(results))
    return output


def main(argv=None):
    parser = argparse.ArgumentParser(description='Write summary.json/report.html for joint test runs.')
    parser.add_argument('runs', nargs='+', help='Run folders (runs/<time>_<label>)')
    parser.add_argument('-o', '--output', help='Combined report path (default: report.html in a new '
                                               'runs/<time>_report/ folder when several runs are given)')
    args = parser.parse_args(argv)
    if len(args.runs) == 1 and not args.output:
        for path in write_run_report(args.runs[0]):
            print(f'Saved {path}')
        return
    if args.output:
        output = Path(args.output)
    else:
        from dual_crx_control.runs import new_run_dir
        output = new_run_dir('report') / 'report.html'
    print(f'Saved {write_report(args.runs, output)}')
