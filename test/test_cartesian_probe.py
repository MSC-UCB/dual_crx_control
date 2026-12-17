"""cartesian_probe: travel profile, CLI and the summary from a synthetic run folder (no ROS graph)."""
import csv
from types import SimpleNamespace

import numpy as np
import pytest

from dual_crx_control.motion import cartesian_probe as probe


def test_travel_profile_is_smooth_and_reaches_the_distance():
    duration, s = probe.travel_profile(.06, .005, .5)
    assert duration == pytest.approx(12.5)
    t = np.linspace(0, duration, 25001)
    x = np.array([s(v) for v in t])
    v = np.gradient(x, t)
    assert x[0] == 0 and x[-1] == pytest.approx(.06)
    assert v.max() == pytest.approx(.005, rel=1e-3) and abs(v[0]) < 1e-6 and abs(v[-1]) < 1e-6
    assert np.all(np.diff(x) >= -1e-12)
    # A move shorter than speed*ramp never reaches full speed but stays rest to rest.
    duration, s = probe.travel_profile(.001, .005, .5)
    assert s(duration) == pytest.approx(.001) and s(duration / 2) == pytest.approx(.0005)


def test_depth_sequence_down_hold_back_and_soft_stop():
    args = probe.parse_args(['--distance-mm', '10', '--speed-mm-s', '5', '--hold', '1', '--ramp-time', '.5'])
    node = probe.CartesianProbe.__new__(probe.CartesianProbe)
    node.args, node.stop_at, node.stop_depth, node.depth_now = args, None, None, 0.
    node.speed = .005
    node.travel_time, node.travel = probe.travel_profile(.01, .005, .5)
    assert node.motion_duration() == pytest.approx(2 * 2.5 + 1)
    assert node.depth(2.5) == pytest.approx(.01) and node.depth(3.) == pytest.approx(.01)
    assert node.depth(6.) == pytest.approx(0., abs=1e-12)
    # Ctrl+C at 1.5 s: back to the start from the current depth at the probe speed.
    node.depth_now = node.depth(1.5)
    node.stop_at = 1.5
    first = node.depth(1.5)
    assert first == pytest.approx(node.depth_now)
    assert node.soft_stop_time == pytest.approx(first / .005 + .5)
    assert node.depth(1.5 + node.soft_stop_time) == pytest.approx(0., abs=1e-12)


def test_cli_limits():
    args = probe.parse_args(['--distance-mm', '60'])
    assert (args.arms, args.direction, args.speed_mm_s, args.tip, args.report, args.rate) == (
        ['left'], 'down', 5., 'tcp', False, 100.)
    for bad in (['--distance-mm', '0'], ['--distance-mm', '500'], ['--distance-mm', '10', '--speed-mm-s', '50'],
                ['--distance-mm', '10', '--ramp-time', '0'], []):
        with pytest.raises(SystemExit):
            probe.parse_args(bad)


def write(path, header, rows):
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def test_summary_reports_onset_stop_and_depth(tmp_path):
    t = np.arange(0, 6, .01)
    z_cmd = .134 - np.clip(t - 1, 0, None) * .005           # 5 mm/s down from t=1
    z_fb = .134 - np.clip(t - 1.1, 0, 3.0) * .005           # lags, stops at the table (15 mm down)
    write(tmp_path / 'probe.csv', ['time_s', 'source', 'z_m'],
          [[a, 'target', b] for a, b in zip(t, z_cmd)] + [[a, 'feedback', b] for a, b in zip(t, z_fb)])
    force = np.clip((t - 4.0) * 200, 0, 80)                  # contact at 4 s, rising 200 N/s
    force[(t > 2.0) & (t < 2.05)] = 3.5                      # a free-motion noise excursion must not count
    write(tmp_path / 'wrench.csv', ['time_s', 'arm', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz'],
          [[a, 'left', 0, 0, -f, 0, 0, 0] for a, f in zip(t, force)])
    write(tmp_path / 'events.csv', ['time_s', 'source', 'value'],
          [[0, 'left/contact_stop', 'SAFE'], [4.35, 'left/contact_stop', 'STOP']])
    text = probe.summarize(tmp_path)
    assert '接触开始' in text and '控制柜接触停止: t=4.35 s，此时 |F| = 68.0 N' in text
    assert '从接触开始到接触停止: 330 ms' in text      # onset at 4.02 s (force > 3 N), not the 2 s blip
    assert '最大实测下降 15.0 mm' in text


def test_until_stop_goes_down_without_hold_or_return():
    args = probe.parse_args(['--until-stop', '--speed-mm-s', '5'])
    assert (args.no_return, args.hold, args.distance_mm, args.floor_mm, args.direction) == (True, 0., 400., 10., 'down')
    with pytest.raises(SystemExit):
        probe.parse_args(['--until-stop', '--direction', 'up'])
