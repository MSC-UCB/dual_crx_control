"""Opt-in canonical launch smoke test for Issue #2 Phase 0.

This starts only the software mock stack. Run it explicitly with:

    ISSUE2_ROS_MOCK=1 pytest -q test/test_ruckig_mock_launch.py

The test is opt-in because a full ROS launch takes longer than the offline
regression and leaves a process group to clean up.
"""
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from dual_crx_control.motion.joint_test import INTERPOLATION_NODE, query_parameters
from dual_crx_control.robot.joint_config import (
    INTERPOLATED_COMMANDS_TOPIC, INTERPOLATION_STATE_TOPIC, JOINT_NAMES, JOINT_STATES_TOPIC,
    JOINT_TARGETS_TOPIC, SIDES, arm_topic)


pytestmark = pytest.mark.skipif(
    os.environ.get('ISSUE2_ROS_MOCK') != '1',
    reason='set ISSUE2_ROS_MOCK=1 to run the canonical mock launch')


ROOT = Path(__file__).resolve().parents[1]
DOMAIN = 192


def spin(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.01)


def wait_until(node, predicate, timeout=20.):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.02)
    assert predicate(), 'ROS mock condition timed out'


@pytest.mark.parametrize('method,send_velocity,freeze', [
    ('ruckig', False, True), ('ruckig', True, True), ('quintic', False, True),
    ('ruckig', False, False),
])
def test_canonical_mock_launch_has_500hz_ruckig_stream(tmp_path, method, send_velocity, freeze):
    environment = dict(os.environ,
                       ROS_DOMAIN_ID=str(DOMAIN),
                       ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    log_path = tmp_path / 'dual_arm_mock.log'
    with log_path.open('w') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'dual_crx_control', 'dual_arm.launch.py',
             'mock:=true', 'rviz:=false', 'collision_force_limit:=false',
             f'method:={method}', 'input_rate_hz:=10.0', *([] if freeze else ['gc_freeze:=false'])],
            env=environment, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
    rclpy.init(domain_id=DOMAIN)
    node = Node('issue2_ruckig_mock_probe')
    feedback = []
    arm_feedback = {side: [] for side in SIDES}
    commands = []
    targets = node.create_publisher(JointTrajectory, JOINT_TARGETS_TOPIC, 1)
    node.create_subscription(JointState, JOINT_STATES_TOPIC, feedback.append, 10)
    for side in SIDES:
        node.create_subscription(JointState, arm_topic(side, 'joint_states'),
                                 arm_feedback[side].append, 10)
    node.create_subscription(JointState, INTERPOLATED_COMMANDS_TOPIC, commands.append, 100)
    gate = []
    node.create_subscription(String, INTERPOLATION_STATE_TOPIC, lambda m: gate.append(m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        def has_complete_feedback():
            required = {name for side in SIDES for name in JOINT_NAMES[side]}
            return (targets.get_subscription_count() > 0 and gate and gate[-1] == 'ACTIVE'
                    and node.count_publishers(INTERPOLATED_COMMANDS_TOPIC) > 0
                    and all(arm_feedback[side] for side in SIDES)
                    and any(required.issubset(message.name)
                            and len(message.name) == len(message.position)
                            for message in feedback))

        wait_until(node, has_complete_feedback)
        params = query_parameters(node, INTERPOLATION_NODE, ['gc_freeze'])
        assert params['gc_freeze'] is freeze
        start = {}
        for side in SIDES:
            state = next(message for message in reversed(arm_feedback[side])
                         if set(JOINT_NAMES[side]).issubset(message.name)
                         and len(message.name) == len(message.position))
            by_name = dict(zip(state.name, state.position))
            start[side] = np.array([by_name[name] for name in JOINT_NAMES[side]])
        target_values = []
        start_time = time.monotonic()
        next_publish = start_time
        while time.monotonic() - start_time < .65:
            now = time.monotonic()
            if now >= next_publish:
                k = len(target_values) + 1
                target = {side: q.copy() for side, q in start.items()}
                for side in SIDES:
                    target[side][0] += k * 1e-4
                point = JointTrajectoryPoint(
                    positions=np.concatenate([target[side] for side in SIDES]).tolist())
                if send_velocity:   # 1e-4 rad per 0.1 s on J1 of each arm
                    point.velocities = [1e-3 if i % 6 == 0 else 0. for i in range(12)]
                targets.publish(JointTrajectory(
                    joint_names=sum((JOINT_NAMES[side] for side in SIDES), []), points=[point]))
                target_values.append(target)
                next_publish += .1
            rclpy.spin_once(node, timeout_sec=.002)
        assert len(target_values) >= 5
        spin(node, .35)
        assert len(commands) > 350
        stamps = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                           for m in commands])
        positions = np.array([m.position for m in commands])
        assert np.isfinite(stamps).all() and np.isfinite(positions).all()
        assert np.all(np.diff(stamps) >= 0.)
        observed_hz = (len(stamps) - 1) / (stamps[-1] - stamps[0])
        assert 350. < observed_hz < 650., observed_hz
        expected = np.concatenate([target_values[-1][side] for side in SIDES])
        velocity = np.diff(positions[:, 0]) / np.diff(stamps)
        if send_velocity:
            # Passed the last target in motion, then braked to rest after the timeout.
            np.testing.assert_allclose(positions[-1], positions[-2], atol=1e-12, rtol=0.)
            assert np.all(positions[-1][::6] > expected[::6])
            # At most v x timeout (3 input periods = 0.3 s) past it, plus a tiny brake.
            assert np.all(positions[-1][::6] < expected[::6] + 1e-3 * .3 + 1e-5)
        else:
            np.testing.assert_allclose(positions[-1], expected, atol=1e-9, rtol=0.)
            # Keep the observed plateau count as a smoke metric. The deterministic
            # offline harness owns the exact move-hold measurement; ROS scheduling
            # and controller startup add timing jitter here.
            assert np.count_nonzero(np.abs(velocity) < 1e-8) >= 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
