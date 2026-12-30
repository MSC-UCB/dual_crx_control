"""Offline motion checks using installed ROS Python/KDL libraries; no nodes."""

from pathlib import Path

import numpy as np
import pytest

pytest.importorskip('PyKDL')
xacro = pytest.importorskip('xacro')
pytest.importorskip('rclpy')
from dual_crx_control.robot.kinematics import CRXKinematics
from dual_crx_control.robot.ik_solver import DampedLeastSquaresIK
from dual_crx_control.robot.initial_pose import load_initial_radians
from dual_crx_control.motion.circular_trajectory import CircularTrajectory
from dual_crx_control.motion.cli import parse_parameters

ROOT = Path(__file__).resolve().parents[1]


def test_cartesian_initial_override_preserved():
    assert parse_parameters('cartesian_sine', []) == []
    for kind in ('cartesian_sine', 'cartesian_circle'):
        params = parse_parameters(kind, ['--left-initial-deg', '1', '2', '3', '4', '5', '6'])
        assert {p.name: p.value for p in params} == {'left_initial_deg': [1., 2., 3., 4., 5., 6.]}


@pytest.mark.parametrize('plane', ['xy', 'xz', 'yz'])
def test_circles_from_the_default_pose_stay_solvable_and_slow(plane):
    """cartesian_circle's default size and period, from the shipped default pose and base placement."""
    xml = xacro.process_file(str(ROOT / 'urdf/dual_crx.urdf.xacro')).toxml()
    curve = CircularTrajectory(.02, 8., plane, 'ccw')
    for side, start in load_initial_radians().items():
        model = CRXKinematics(xml, side + '_tcp')
        solver = DampedLeastSquaresIK(model)
        q = np.asarray(start)
        first = model.fk(q)
        times = np.linspace(0., 8., 201)
        for t in times:
            pose = first.copy()
            pose[:3, 3] += curve.offset(t, 1)
            result = solver.solve(pose, q)
            assert result.success, result.reason
            assert model.valid_joints(result.q)
            assert np.max(np.abs(result.q - q)) / times[1] < .5   # rad/s
            q = result.q
