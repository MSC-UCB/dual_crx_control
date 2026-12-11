"""Automatic Stream Motion recovery: decision logic, service sequence, and an opt-in mock check.

    python3 -m pytest -q tools/test_stream_recovery.py
    STREAM_RECOVERY_LAUNCH_TEST=1 python3 -m pytest -q tools/test_stream_recovery.py  # + mock launch
"""
from contextlib import contextmanager
import os
import signal
import subprocess
import time

from lifecycle_msgs.msg import State
import pytest

from dual_crx_control.robot import stream_recovery as sr

OK = dict(motion_possible=True, in_error=False, e_stopped=False, tp_enabled=False)
LOST = dict(OK, motion_possible=False)


class Future:
    def __init__(self, result=None, exc=None):
        self._result, self._exc, self._done = result, exc, False

    def done(self):
        return self._done

    def result(self):
        if self._exc:
            raise self._exc
        return self._result


class Response:
    def __init__(self, ok=True, state=None):
        self.ok = ok
        self.state = State(id=state or 0)


class Client:
    def __init__(self, log, ready=True):
        self.log, self.ready = log, ready
        self.futures = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.log.append(request)
        future = Future(Response(ok=True, state=getattr(request, 'target_state', State()).id))
        self.futures.append(future)
        return future


def complete(clients):
    for client in clients.values():
        for future in client.futures:
            future._done = True


class Harness:
    def __init__(self):
        self.now = 100.
        self.arm = sr.ArmRecovery('left')
        self.requests = []
        self.clients = {'switch': Client(self.requests), 'hardware': Client(self.requests)}
        self.lines = []
        self.limiter = 'ARMED'

    def step(self, flags=None, dt=.05, override=100, auto_complete=True):
        self.now += dt
        if flags is not None:
            self.arm.robot_status(self.now, **flags)
        if override is not None:
            self.arm.robot_status_ext(self.now, override)
        if auto_complete:
            complete(self.clients)
        line = self.arm.tick(self.now, self.limiter, lambda t: sr.RestartSequence(self.clients, t))
        if line:
            self.lines.append(line)
        return line

    def hold(self, flags, seconds, **kw):
        for _ in range(int(round(seconds / .05))):
            self.step(flags, **kw)


def stages(requests):
    out = []
    for r in requests:
        if hasattr(r, 'target_state'):
            out.append('hw_' + ('inactive' if r.target_state.id == State.PRIMARY_STATE_INACTIVE else 'active'))
        else:
            out.append('deactivate' if r.deactivate_controllers else 'activate')
    return out


def test_never_acts_before_motion_control_was_seen():
    h = Harness()
    h.hold(LOST, 5.)
    assert h.arm.state == sr.INIT and not h.requests


def test_waits_for_flags_to_clear_then_settles():
    h = Harness()
    h.step(OK)
    h.step(dict(LOST, tp_enabled=True))
    assert h.arm.state == sr.LOST
    h.hold(dict(LOST, tp_enabled=True, in_error=True), 5.)
    h.hold(dict(LOST, in_error=True), 1.)
    assert not h.requests
    h.hold(LOST, sr.SETTLE_SEC - .1)
    assert not h.requests
    h.hold(LOST, .5)
    assert stages(h.requests) == ['deactivate', 'hw_inactive', 'hw_active', 'activate']
    assert h.arm.state == sr.VERIFYING
    controller = [r for r in h.requests if hasattr(r, 'strictness')]
    assert controller[0].deactivate_controllers == ['forward_position_controller']
    assert controller[1].activate_controllers == ['forward_position_controller']
    assert all(r.name == 'crx5ia' for r in h.requests if hasattr(r, 'target_state'))
    h.step(OK)
    assert h.arm.state == sr.RUNNING and h.lines[-1] == 'Stream Motion restored'


def test_flag_during_settle_restarts_the_timer():
    h = Harness()
    h.step(OK)
    h.hold(LOST, sr.SETTLE_SEC - .2)
    h.step(dict(LOST, e_stopped=True))
    h.hold(LOST, sr.SETTLE_SEC - .2)
    assert not h.requests


@pytest.mark.parametrize('limiter', ['TRIPPED', 'STOP_FAILED'])
def test_latched_limiter_blocks(limiter):
    h = Harness()
    h.limiter = limiter
    h.step(OK)
    h.hold(LOST, 5.)
    assert not h.requests and h.lines[-1] == f'not restarting: collision limiter {limiter}'


def test_override_must_be_100_percent():
    h = Harness()
    h.step(OK)
    h.hold(LOST, 3., override=10)
    assert not h.requests and 'override 10%' in h.lines[-1]
    h.hold(LOST, .1, override=100)
    assert h.requests


def test_stale_status_does_nothing():
    h = Harness()
    h.step(OK)
    h.step(LOST)
    for _ in range(100):
        h.step(None)  # no new robot_status
    assert not h.requests


def test_verify_timeout_and_single_attempt():
    h = Harness()
    h.step(OK)
    h.hold(LOST, sr.SETTLE_SEC + .5)
    assert h.arm.state == sr.VERIFYING
    h.hold(LOST, sr.VERIFY_TIMEOUT_SEC + .1)
    assert h.arm.state == sr.FAILED and 'restart the launch' in h.lines[-1]
    count = len(h.requests)
    h.hold(LOST, 10.)
    assert len(h.requests) == count, 'no second attempt'


def test_rejected_stage_fails_without_continuing():
    h = Harness()

    def reject(request):
        h.requests.append(request)
        future = Future(Response(ok=False))
        future._done = True
        return future
    h.clients['hardware'].call_async = reject
    h.step(OK)
    h.hold(LOST, sr.SETTLE_SEC + .5)
    assert h.arm.state == sr.FAILED and 'hardware_inactive rejected' in h.lines[-1]
    assert stages(h.requests) == ['deactivate', 'hw_inactive']


def test_stage_timeout():
    h = Harness()
    h.step(OK)
    h.hold(LOST, sr.SETTLE_SEC + .2, auto_complete=False)
    assert h.arm.state == sr.RESTARTING
    h.hold(LOST, sr.SERVICE_TIMEOUT_SEC + .1, auto_complete=False)
    assert h.arm.state == sr.FAILED and 'deactivate_controller timed out' in h.lines[-1]
    assert stages(h.requests) == ['deactivate']


# ----- opt-in: the real controller_manager sequence on mock hardware --------------------

launch_test = pytest.mark.skipif(os.environ.get('STREAM_RECOVERY_LAUNCH_TEST') != '1',
                                 reason='set STREAM_RECOVERY_LAUNCH_TEST=1 for the mock launch check')
DOMAIN = 194


@contextmanager
def background(command, log_path, env):
    with log_path.open('w') as log:
        process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=15.)
            except subprocess.TimeoutExpired:
                pass
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=5.)


@launch_test
def test_mock_restart_sequence(tmp_path):
    import rclpy
    from rclpy.node import Node
    from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
    from fanuc_msgs.msg import RobotStatus, RobotStatusExt
    from std_msgs.msg import String
    from rclpy.qos import DurabilityPolicy, QoSProfile

    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    stack = ['ros2', 'launch', 'dual_crx_control', 'single_arm.launch.py', 'prefix:=left_', 'mock:=true',
             'rviz:=false', 'collision_force_limit:=false']
    recovery = ['ros2', 'run', 'dual_crx_control', 'stream_recovery.py', '--ros-args', '-r', '__ns:=/crx5ia',
                '-p', 'active_arms:=[left]']
    with background(stack, tmp_path / 'stack.log', env) as launch, \
            background(recovery, tmp_path / 'recovery.log', env):
        rclpy.init(domain_id=DOMAIN)
        probe = Node('stream_recovery_probe')
        try:
            status_pub = probe.create_publisher(RobotStatus, '/crx5ia/left/fanuc_gpio_controller/robot_status', 1)
            ext_pub = probe.create_publisher(RobotStatusExt, '/crx5ia/left/fanuc_gpio_controller/robot_status_ext', 1)
            gate = []
            probe.create_subscription(String, '/crx5ia/interpolation/state', lambda m: gate.append(m.data),
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            controllers = probe.create_client(ListControllers, '/crx5ia/left/controller_manager/list_controllers')
            components = probe.create_client(ListHardwareComponents,
                                             '/crx5ia/left/controller_manager/list_hardware_components')
            flags = dict(OK)

            def spin(seconds, until=None):
                end = time.monotonic() + seconds
                next_pub = 0.
                while time.monotonic() < end:
                    if time.monotonic() >= next_pub:
                        status_pub.publish(RobotStatus(**flags))
                        ext_pub.publish(RobotStatusExt(gen_override=100))
                        next_pub = time.monotonic() + .05
                    rclpy.spin_once(probe, timeout_sec=.01)
                    if until is not None and until():
                        return True
                return until is None

            def query(client, kind):
                future = client.call_async(kind.Request())
                assert spin(5., future.done)
                return future.result()

            def active():
                return {c.name for c in query(controllers, ListControllers).controller if c.state == 'active'}

            assert spin(40., lambda: gate and gate[-1] == 'ACTIVE'), (tmp_path / 'stack.log').read_text()
            end = time.monotonic() + 20.
            while 'forward_position_controller' not in active() and time.monotonic() < end:
                spin(.2)
            assert 'forward_position_controller' in active()
            spin(1.)
            flags.update(LOST, tp_enabled=True, in_error=True)
            spin(1.)
            flags.update(LOST)
            log = tmp_path / 'recovery.log'
            assert spin(sr.SETTLE_SEC + 10., lambda: 'waiting for motion_possible' in log.read_text()), log.read_text()
            assert 'forward_position_controller' in active()
            hardware = query(components, ListHardwareComponents)
            assert any(c.name == 'crx5ia' and c.state.id == State.PRIMARY_STATE_ACTIVE for c in hardware.component)
            flags.update(OK)
            assert spin(5., lambda: 'Stream Motion restored' in log.read_text()), log.read_text()
            stack_text = (tmp_path / 'stack.log').read_text()
            assert 'deactivating' in stack_text or 'Deactivating' in stack_text
            assert launch.poll() is None, stack_text
        finally:
            probe.destroy_node()
            rclpy.shutdown()
