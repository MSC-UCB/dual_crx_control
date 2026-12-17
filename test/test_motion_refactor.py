"""Regression checks for Cartesian CLI mapping and bounded plotting.

Joint sine/step behavior is covered by test_joint_tests.py.

Run with colcon test, or after sourcing ROS and the built workspace:
    python3 -m pytest test/test_motion_refactor.py
"""

import csv

import numpy as np
import pytest

from dual_crx_control.motion.cli import parse_parameters
from dual_crx_control.analysis.motion_recording import JointRecording


def test_cli_maps_units_and_leaves_defaults_to_controller():
    assert parse_parameters('cartesian_circle', []) == []
    values = {p.name: p.value for p in parse_parameters('cartesian_circle', [
        '--radius-m', '.03', '--rate', '50', '--cycles', '2', '--no-move-to-initial',
        '--center-midpoint', '.55', '-.38', '.35'])}
    assert values == dict(radius=.03, rate=50., cycles=2, move_to_initial=False,
                          center_midpoint=[.55, -.38, .35])


def test_single_arm_csv_is_complete_and_plots_are_bounded(tmp_path, monkeypatch):
    from matplotlib.axes import Axes
    original_plot = Axes.plot
    lengths = []

    def plot(self, x, *args, **kwargs):
        lengths.append(len(x))
        return original_plot(self, x, *args, **kwargs)

    monkeypatch.setattr(Axes, 'plot', plot)
    recorder = JointRecording(tmp_path, target_source='target', arms=('right',))
    for i in range(21001):
        recorder.add(recorder.started_at + i * .002, 'right', 'target', np.full(6, i * 1e-6))
    paths = recorder.save()
    recorder.flush()
    recorder.close()
    assert recorder.save() == paths
    assert [p.name for p in paths] == ['joints.csv', 'right_joints.png']
    assert max(lengths) <= 10001
    with recorder.csv_path.open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 21001
    assert float(rows[-1]['J1_rad']) == pytest.approx(.021)
