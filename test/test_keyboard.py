"""Keyboard regression tests; opt into isolated software-only ROS integration.

After sourcing ROS and the built workspace:
    python3 -m pytest test/test_keyboard.py
    ROS_DOMAIN_ID=178 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST KEYBOARD_ROS_TEST=1 \
        python3 -m pytest test/test_keyboard.py -s
"""

import os
import pty
import select
import sys
import termios
import time
from types import SimpleNamespace

import numpy as np
import pytest

from dual_crx_control.teleop.keyboard import (
    DEFAULTS, MOVES, RATE, JogTarget, KeyboardControl, Terminal, X11Keys, direction)
from dual_crx_control.robot.joint_config import JOINT_TARGETS_TOPIC

STEP = DEFAULTS['speed_m_s'] / RATE


class Model:
    velocity = np.ones(6)

    def valid_joints(self, q):
        return np.isfinite(q).all() and np.max(np.abs(q)) < 1.

    def fk(self, q):
        pose = np.eye(4)
        pose[:3, 3] = q[:3]
        return pose


class Solver:
    def solve(self, target, seed):
        return SimpleNamespace(success=True, q=np.r_[target[:3, 3], np.zeros(3)], reason='ok')


def test_default_speed_matches_former_auto_repeat():
    # Former behaviour: 1 mm per OS auto-repeat every 30 ms.
    assert DEFAULTS['speed_m_s'] == pytest.approx(.001 / .030, rel=.02)


@pytest.mark.parametrize('key,axis,sign', [(k, *v) for k, v in MOVES.items()])
def test_cartesian_key_and_fixed_orientation(key, axis, sign):
    jog = JogTarget(Model(), Solver(), np.zeros(6), DEFAULTS)
    pose, q = jog.candidate(direction({key}) * STEP, np.zeros(6))
    assert pose[axis, 3] == pytest.approx(sign * STEP)
    np.testing.assert_array_equal(pose[:3, :3], np.eye(3))
    np.testing.assert_array_equal(jog.q, np.zeros(6))  # no commit before publish
    np.testing.assert_array_equal(q[:3], pose[:3, 3])


@pytest.mark.parametrize('keys,expected', [
    (set(), [0, 0, 0]), ({'w', 's'}, [0, 0, 0]), ({'e', '1', ' '}, [0, 0, 0]),
    ({'w', 'a'}, [2 ** -.5, 2 ** -.5, 0]), ({'w', 's', 'f'}, [0, 0, -1]),
])
def test_direction_is_unit_and_opposites_cancel(keys, expected):
    np.testing.assert_allclose(direction(keys), expected)


@pytest.mark.parametrize('failure', ['ik', 'limits', 'step', 'velocity', 'tracking'])
def test_rejection_does_not_accumulate(failure):
    settings = DEFAULTS.copy()
    solver = Solver()
    if failure in ('ik', 'limits'):
        solver.solve = lambda *args: SimpleNamespace(success=failure != 'ik', q=np.ones(6) * 2, reason=failure)
    for name, setting in [('step', 'max_joint_step'), ('velocity', 'max_joint_velocity'),
                          ('tracking', 'tracking_tolerance')]:
        if failure == name:
            settings[setting] = .00001
    jog = JogTarget(Model(), solver, np.zeros(6), settings)
    for _ in range(2):
        with pytest.raises(ValueError):
            jog.candidate(direction({'w'}) * STEP, np.zeros(6))
        np.testing.assert_array_equal(jog.q, np.zeros(6))
        np.testing.assert_array_equal(jog.pose, np.eye(4))


def test_terminal_restores_settings_and_flushes(monkeypatch):
    master, slave = pty.openpty()
    try:
        with os.fdopen(os.dup(slave), 'r') as stream:
            monkeypatch.setattr(sys, 'stdin', stream)
            saved = termios.tcgetattr(slave)
            with pytest.raises(KeyboardInterrupt):
                with Terminal() as terminal:
                    assert not termios.tcgetattr(slave)[3] & termios.ECHO
                    os.write(master, b'wwww')
                    assert select.select([terminal.fd], [], [], 1)[0]
                    terminal.flush()
                    assert not select.select([terminal.fd], [], [], 0)[0]
                    raise KeyboardInterrupt
            assert termios.tcgetattr(slave) == saved
    finally:
        os.close(master)
        os.close(slave)


def test_non_tty_rejected(monkeypatch):
    with open(os.devnull) as stream:
        monkeypatch.setattr(sys, 'stdin', stream)
        with pytest.raises(ValueError, match='TTY'):
            with Terminal():
                pass


# ----- X11 key state (fake display) ------------------------------------------
class Window:
    def __init__(self, wid, parent=None):
        self.id, self.parent = wid, parent

    def query_tree(self):
        if self.parent == 'bad':
            from Xlib.error import XError

            class BadWindow(XError):
                def __init__(self):
                    Exception.__init__(self, 'BadWindow')

                def __str__(self):
                    return 'BadWindow'
            raise BadWindow()
        return SimpleNamespace(parent=self.parent if self.parent is not None else 0)


class Display:
    def __init__(self):
        from Xlib import XK
        self.root = Window(1)
        self.terminal = Window(10, self.root)          # WM frame
        self.focus = Window(11, Window(12, self.terminal))  # client inside the frame
        self.held = set()
        self.keysym = {XK.string_to_keysym(n): 20 + i for i, n in
                       enumerate(['w', 's', 'a', 'd', 'r', 'f', '1', '2', 'e', 'q', 'space'])}
        self.closed = False

    def screen(self):
        return SimpleNamespace(root=self.root)

    def keysym_to_keycode(self, keysym):
        return self.keysym.get(keysym, 0)

    def get_input_focus(self):
        return SimpleNamespace(focus=self.focus)

    def query_keymap(self):
        keymap = [0] * 32
        for code in self.held:
            keymap[code // 8] |= 1 << (code % 8)
        return keymap

    def close(self):
        self.closed = True


def test_x11_keys_reads_physical_state_only_with_focus():
    pytest.importorskip('Xlib')
    display = Display()
    keys = X11Keys(display)
    assert keys.window == 10  # resolved to the top-level frame
    assert keys.read() == frozenset()
    display.held = {keys.codes['w'], keys.codes[' '], 99}
    assert keys.read() == {'w', ' '}
    display.focus = Window(11, Window(12, display.terminal))  # another child of the same frame
    assert keys.read() == {'w', ' '}
    display.focus = Window(30, display.root)  # another application
    assert keys.read() is None
    display.focus = 1  # PointerRoot
    assert keys.read() is None
    display.focus = Window(31, 'bad')  # destroyed while walking up
    assert keys.read() is None
    keys.close()
    assert display.closed


def test_x11_keys_requires_focused_window():
    pytest.importorskip('Xlib')
    display = Display()
    display.focus = 0
    with pytest.raises(ValueError, match='focused'):
        X11Keys(display)


# ----- node logic with fake readiness --------------------------------------
@pytest.fixture
def node():
    import rclpy
    rclpy.init(domain_id=179)
    state = {'keys': frozenset()}
    control = KeyboardControl(lambda: state['keys'])
    control.state, control.sent = state, []
    control.models, control.solvers, control.description = {'left': Model()}, {'left': Solver()}, 'fake'
    control.method_ready = True
    client = control.target_clients['left']
    client.available = lambda: True
    client.publish = lambda commands: control.sent.append(commands['left'].copy())

    def step(*keys, cycles=1):
        for _ in range(cycles):
            state['keys'] = None if keys == (None,) else frozenset(keys)
            control.method_checked = control.received['left'] = time.monotonic()
            # Ideal tracking: feedback equals the last sent target.
            control.positions['left'] = control.sent[-1] if control.sent else np.zeros(6)
            control.cycle()
    control.step_keys = step
    yield control
    control.destroy_node()
    rclpy.shutdown()


def test_hold_moves_every_cycle_and_release_stops(node):
    node.step_keys(cycles=1)            # first read only records the held set
    node.step_keys('w')                 # before enable: no target
    assert node.sent == []
    node.step_keys()
    node.step_keys('e')
    assert node.jog is not None
    node.step_keys('w', cycles=10)
    assert len(node.sent) == 10
    assert node.jog.pose[0, 3] == pytest.approx(10 * STEP)
    node.step_keys(cycles=5)            # released
    assert len(node.sent) == 10
    node.step_keys('w', 'a', cycles=4)  # diagonal keeps the speed
    assert np.linalg.norm(node.sent[-1][:3] - node.sent[-2][:3]) == pytest.approx(STEP)


def test_keys_held_at_start_are_not_presses(node):
    node.step_keys('e')
    node.step_keys('e')
    assert node.jog is None


def test_enable_requires_movement_keys_released(node):
    node.step_keys()
    node.step_keys('w', 'e')
    assert node.jog is None and node.sent == []


def test_focus_loss_disarms_and_return_needs_new_press(node):
    node.step_keys()
    node.step_keys('e')
    node.step_keys('w', cycles=3)
    assert node.jog is not None and len(node.sent) == 3
    node.step_keys(None)
    assert node.jog is None
    node.step_keys('e')                 # 'e' already held when focus returns
    node.step_keys('e', 'w')
    assert node.jog is None and len(node.sent) == 3


def test_space_and_selection_disarm(node):
    node.step_keys()
    node.step_keys('e')
    node.step_keys(' ')
    assert node.jog is None
    node.step_keys()
    node.step_keys('2')
    assert node.side == 'right' and node.jog is None
    node.step_keys()
    node.step_keys('1', '2')            # both pressed in one cycle: keep side
    assert node.side == 'right'
    node.step_keys()
    node.step_keys('2')
    node.step_keys('1', '2')            # only '1' is new
    assert node.side == 'left'
    node.step_keys()
    node.step_keys('q')
    assert node.finished


@pytest.mark.parametrize('method,ready', [('ruckig', True), ('quintic', False),
                                         ('linear', False), ('cubic', False), ('', False)])
def test_keyboard_requires_ruckig_method(method, ready):
    from concurrent.futures import Future
    node = SimpleNamespace(method_ready=False, method_checked=0.)
    response = Future()
    response.set_result(SimpleNamespace(values=[SimpleNamespace(string_value=method)]))
    KeyboardControl.method_result(node, response)
    assert node.method_ready is ready
    assert node.method_checked > 0.


def test_method_query_failure_revokes_readiness():
    from concurrent.futures import Future
    node = SimpleNamespace(method_ready=True, method_checked=0.)
    response = Future()
    response.set_exception(RuntimeError('interpolator unavailable'))
    KeyboardControl.method_result(node, response)
    assert not node.method_ready


# ----- opt-in ROS software mock ------------------------------------------------
@pytest.mark.skipif(os.environ.get('KEYBOARD_ROS_TEST') != '1', reason='opt-in ROS software mock')
def test_ros_mock_both_arms_and_watchdog():
    from pathlib import Path
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory
    from ament_index_python.packages import get_package_share_directory
    import xacro
    from dual_crx_control.interpolation.node import InterpolationNode
    from dual_crx_control.robot.joint_config import JOINT_NAMES
    from dual_mock_robot import DualMockRobot

    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    assert os.environ.get('ROS_DOMAIN_ID') == '178', 'Use the dedicated test domain'
    description = xacro.process_file(str(Path(get_package_share_directory('dual_crx_control')) /
                                         'urdf/dual_crx.urdf.xacro')).toxml()
    rclpy.init()
    nodes = []
    executor = SingleThreadedExecutor()
    state = {'keys': frozenset(), 'reads': 0}

    def read_keys():
        state['reads'] += 1
        return state['keys']

    def spin_until(predicate, timeout=5.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.005)
            if predicate():
                return
        raise AssertionError('Timed out waiting for mock condition')

    def hold(*keys, cycles=1):
        state['keys'] = frozenset(keys)
        start = state['reads']
        spin_until(lambda: state['reads'] >= start + cycles)

    def press(*keys):
        hold(*keys)
        hold()

    try:
        mock = DualMockRobot(parameter_overrides=[Parameter('robot_description', value=description)])
        nodes.append(mock)
        interpolator = InterpolationNode(namespace='crx5ia', parameter_overrides=[
            Parameter('method', value='ruckig'), Parameter('input_rate_hz', value=100.),
            Parameter('require_robot_status', value=False), Parameter('require_limiter', value=False),
            Parameter('require_controller', value=False)])
        assert interpolator.method == 'ruckig'
        nodes.append(interpolator)
        keyboard = KeyboardControl(read_keys, parameter_overrides=[Parameter('robot_description', value=description)])
        nodes.append(keyboard)
        targets = []
        keyboard.create_subscription(JointTrajectory, JOINT_TARGETS_TOPIC, targets.append, 10)
        for node in nodes:
            executor.add_node(node)
        spin_until(lambda: keyboard.readiness_error() is None and len(keyboard.positions) == 2)
        assert keyboard.jog is None
        press('w')
        assert targets == []
        keyboard.method_ready = False
        press('e')
        assert keyboard.jog is None
        spin_until(lambda: keyboard.readiness_error() is None)
        for side, selector in [('left', '1'), ('right', '2')]:
            press(selector)
            assert keyboard.jog is None
            spin_until(lambda: keyboard.readiness_error() is None)
            other = 'right' if side == 'left' else 'left'
            other_before = mock.positions[other].copy()
            press('e')
            assert keyboard.jog is not None
            original_jog = keyboard.jog
            press('e')
            assert keyboard.jog is original_jog
            start = keyboard.jog.pose.copy()
            count = len(targets)
            # Pick a reachable inward direction at the mock's initial configuration.
            for key in MOVES:
                try:
                    keyboard.jog.candidate(direction({key}) * STEP, keyboard.positions[side])
                    break
                except ValueError:
                    continue
            else:
                raise AssertionError(f'No valid jog direction for {side}')
            hold(key, cycles=10)
            hold()
            spin_until(lambda: len(targets) >= count + 10)
            sent = len(targets)
            assert sent - count in (10, 11)  # the release may land one cycle late
            assert all(t.joint_names == JOINT_NAMES[side] for t in targets[count:])
            point = targets[-1].points[0]
            assert len(point.positions) == 6
            assert not point.velocities and not point.accelerations
            goal = keyboard.jog.pose.copy()
            assert np.linalg.norm(goal[:3, 3] - start[:3, 3]) == pytest.approx((sent - count) * STEP)
            hold(cycles=5)
            assert len(targets) == sent  # released: no more targets
            press(' ')
            assert keyboard.jog is None
            # Disarm stops new targets, not the accepted Ruckig segment (ends at rest).
            q_goal = np.array(targets[-1].points[0].positions)
            spin_until(lambda: np.max(np.abs(mock.positions[side] - q_goal)) < 1e-7)
            actual = keyboard.models[side].fk(mock.positions[side])
            np.testing.assert_allclose(actual[:3, 3], goal[:3, 3], atol=2e-5)
            np.testing.assert_allclose(actual[:3, :3], start[:3, :3], atol=2e-5)
            np.testing.assert_array_equal(mock.positions[other], other_before)
            hold(key, cycles=3)
            hold()
            assert len(targets) == sent
        press('e')
        assert keyboard.jog is not None
        executor.remove_node(mock)
        spin_until(lambda: keyboard.jog is None, timeout=2.)
        press('e')
        assert keyboard.jog is None
        executor.add_node(mock)
        spin_until(lambda: keyboard.readiness_error() is None)
        assert keyboard.jog is None  # no automatic re-enable
        press('e')
        assert keyboard.jog is not None
        keyboard.positions[keyboard.side] = keyboard.jog.q + .2
        keyboard.cycle()
        assert keyboard.jog is None
        spin_until(lambda: keyboard.readiness_error() is None)
        press('e')
        keyboard.feedback(keyboard.side, JointState(name=['bad'], position=[0.]))
        assert keyboard.jog is None
        press('q')
        assert keyboard.finished
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()
