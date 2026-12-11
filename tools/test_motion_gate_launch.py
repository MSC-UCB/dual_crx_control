"""Opt-in mock launch checks for the motion gate, duplicate-stack refusal and crash shutdown.

    MOTION_GATE_LAUNCH_TEST=1 python3 -m pytest -q tools/test_motion_gate_launch.py

Never starts a physical driver. Uses a private ROS domain.
"""
from contextlib import contextmanager
import os
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from dual_crx_control.robot.joint_config import INTERPOLATION_STATE_TOPIC

pytestmark = pytest.mark.skipif(os.environ.get('MOTION_GATE_LAUNCH_TEST') != '1',
                                reason='set MOTION_GATE_LAUNCH_TEST=1 for the mock launch checks')
DOMAIN = 193
ENV = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')


def start(log_path, *args):
    with log_path.open('w') as log:
        return subprocess.Popen(['ros2', 'launch', 'dual_crx_control', 'dual_arm.launch.py',
                                 'mock:=true', 'rviz:=false', *args],
                                env=ENV, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15.)
        except subprocess.TimeoutExpired:
            pass
    try:
        os.killpg(process.pid, signal.SIGKILL)  # leftovers in the session, if any
    except ProcessLookupError:
        pass
    process.wait(timeout=5.)


@contextmanager
def stack(tmp_path, *args):
    log = tmp_path / 'launch.log'
    process = start(log, *args)
    rclpy.init(domain_id=DOMAIN)
    probe = Node('motion_gate_launch_probe')
    states = []
    probe.create_subscription(String, INTERPOLATION_STATE_TOPIC, lambda m: states.append(m.data),
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        yield probe, states, process, log
    except Exception:
        print(log.read_text())
        raise
    finally:
        probe.destroy_node()
        rclpy.shutdown()
        stop(process)


def wait(probe, predicate, timeout=30.):
    end = time.monotonic() + timeout
    while not predicate() and time.monotonic() < end:
        rclpy.spin_once(probe, timeout_sec=.02)
    assert predicate(), 'mock launch condition timed out'


def session_pids(process, pattern):
    out = subprocess.run(['pgrep', '-s', str(process.pid), '-f', pattern],
                         capture_output=True, text=True).stdout
    return [int(pid) for pid in out.split()]


def test_mock_with_limiter_stays_wait_and_second_stack_is_refused(tmp_path):
    with stack(tmp_path) as (probe, states, process, _):
        wait(probe, lambda: states and states[-1].startswith('WAIT') and 'collision limiter' in states[-1])
        end = time.monotonic() + 2.
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=.05)
        assert states[-1].startswith('WAIT'), 'mock has no wrench, so the limiter never arms'
        second_log = tmp_path / 'second.log'
        second = start(second_log)
        try:
            second.wait(timeout=30.)
        finally:
            stop(second)
        text = second_log.read_text()
        assert second.returncode != 0 and 'Another dual_crx_control stack is running' in text, text
        assert 'ros2_control_node' not in text
        assert process.poll() is None


def test_mock_active_and_controller_crash_stops_launch(tmp_path):
    with stack(tmp_path, 'collision_force_limit:=false') as (probe, states, process, log):
        wait(probe, lambda: states and states[-1] == 'ACTIVE')
        pids = session_pids(process, 'ros2_control_node')
        assert len(pids) == 2, pids
        os.kill(pids[0], signal.SIGKILL)
        process.wait(timeout=30.)
        text = log.read_text()
        died = text.index('[ros2_control_node-')  # first line of either controller node
        died = text.index('process has died', died)
        assert "sending signal 'SIGINT' to process[interpolation_node" in text[died:], text
        deadline = time.monotonic() + 10.
        while session_pids(process, 'interpolation_node|ros2_control_node') and time.monotonic() < deadline:
            time.sleep(.2)
        assert not session_pids(process, 'interpolation_node|ros2_control_node')
