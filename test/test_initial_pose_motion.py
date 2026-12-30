"""Offline motion checks using installed ROS Python/KDL libraries; no nodes."""

from pathlib import Path

import numpy as np
import pytest

pytest.importorskip('PyKDL')
xacro = pytest.importorskip('xacro')
pytest.importorskip('rclpy')
from dual_crx_control.robot.kinematics import CRXKinematics
from dual_crx_control.robot.ik_solver import DampedLeastSquaresIK
from dual_crx_control.motion.facing_circle import (
    facing_start_poses, solve_facing_start, check_joint_approach, scaled_min_singular_value)
from dual_crx_control.motion.circular_trajectory import CircularTrajectory
from dual_crx_control.motion.cli import parse_parameters

ROOT = Path(__file__).resolve().parents[1]
# facing_circle assumes arms that face each other along world Y: the v1 installation and its initial pose.
BASES = {'right_xyz': '0.03340744 -0.99546257 0.01093060',
         'right_rpy': '0.01335405 -0.02065696 -1.54875984'}
V1_POSE_DEG = {'left': [0, 30, -30, 0, 60, 0], 'right': [-90, -30, 210, 0, -60, 0]}


def test_cartesian_initial_override_preserved():
    assert parse_parameters('cartesian_sine', []) == []
    for kind in ('cartesian_sine', 'cartesian_circle', 'facing_circle'):
        params = parse_parameters(kind, ['--left-initial-deg', '1', '2', '3', '4', '5', '6'])
        assert {p.name: p.value for p in params} == {'left_initial_deg': [1., 2., 3., 4., 5., 6.]}


@pytest.mark.parametrize('center,gap,period,max_velocity', [
    ([.55, -.38, .35], .02, 3., 3.), ([.55, -.38, .30], .2, 4., 2.)])
def test_facing_approach_and_circle_from_shared_pose(center, gap, period, max_velocity):
    xml = xacro.process_file(str(ROOT / 'urdf/dual_crx.urdf.xacro'), mappings=BASES).toxml()
    home = {s: np.radians(q) for s, q in V1_POSE_DEG.items()}
    models = {s: CRXKinematics(xml, s + '_tcp') for s in home}
    solvers = {s: DampedLeastSquaresIK(m) for s, m in models.items()}
    assert all(models[s].valid_joints(q) for s, q in home.items())
    poses = facing_start_poses(center, gap, .1, 'xz')
    seeds = solve_facing_start(models, solvers, home, poses)
    assert check_joint_approach(models, home, seeds, .1) >= .1
    curve = CircularTrajectory(.1, period, 'xz', 'cw')
    for t in np.linspace(0., period, 201):
        for side, model in models.items():
            pose = poses[side].copy()
            pose[:3, 3] += curve.offset(t, 1)
            result = solvers[side].solve(pose, seeds[side])
            assert result.success, result.reason
            assert model.valid_joints(result.q)
            assert scaled_min_singular_value(model, result.q) >= .1
            assert np.max(np.abs(result.q - seeds[side])) / (period / 200) < max_velocity
            seeds[side] = result.q
