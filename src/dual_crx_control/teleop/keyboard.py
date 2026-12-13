"""Small, event-driven Cartesian jogger using the shared Ruckig interpolator.

Hold-to-move: the physical key state is polled from X11 (XQueryKeymap) at 50 Hz, so
motion starts on press and stops on release without the OS auto-repeat delay.
Targets carry positions only, so each target ends at rest.
"""

from functools import partial
import os
import sys
import termios
import time
import tty
from xml.parsers.expat import ExpatError
from xml.dom.minidom import parseString

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from dual_crx_control.interpolation.client import JointTargetClient
from dual_crx_control.robot.ik_solver import DampedLeastSquaresIK
from dual_crx_control.robot.joint_config import (
    INTERPOLATION_NODE, JOINT_NAMES, ROBOT_DESCRIPTION_TOPIC, SIDES,
    arm_topic, ordered_feedback)
from dual_crx_control.robot.kinematics import CRXKinematics


RATE = 50.
REQUIRED_METHOD = 'ruckig'
MOVES = {'w': (0, 1), 's': (0, -1), 'a': (1, 1),
         'd': (1, -1), 'r': (2, 1), 'f': (2, -1)}
# Logical key -> X11 keysym name.
KEYSYMS = {**{key: key for key in MOVES}, '1': '1', '2': '2', 'e': 'e', 'q': 'q', ' ': 'space'}
MAX_SPEED = .1
# 33 mm/s matches the former 1 mm step per OS auto-repeat (30 ms).
DEFAULTS = dict(speed_m_s=.033, state_timeout=.25,
                max_joint_step=.03, max_joint_velocity=.5, tracking_tolerance=.1)


def direction(keys):
    """Unit world-frame direction of the held movement keys; opposite keys cancel."""
    vector = np.zeros(3)
    for key in keys:
        if key in MOVES:
            axis, sign = MOVES[key]
            vector[axis] += sign
    norm = np.linalg.norm(vector)
    return vector / norm if norm else vector


class Terminal:
    """cbreak + no echo, so held keys do not print or reach the shell after exit."""
    def __enter__(self):
        if not sys.stdin.isatty():
            raise ValueError('Keyboard control requires an interactive TTY terminal')
        self.fd = sys.stdin.fileno()
        self.saved = termios.tcgetattr(self.fd)
        try:
            tty.setcbreak(self.fd)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except BaseException:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
            raise
        return self

    def flush(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def __exit__(self, *exc):
        termios.tcflush(self.fd, termios.TCIFLUSH)
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)


class X11Keys:
    """Held keys from X11, only while the window focused at start keeps the focus.

    XQueryKeymap returns the physical state of every key, so a missed release event
    cannot leave a key "stuck". read() returns None when that window is not focused.
    """
    def __init__(self, display=None):
        from Xlib import XK
        if display is None:
            if not os.environ.get('DISPLAY'):
                raise ValueError('Keyboard control needs an X11 session '
                                 '(DISPLAY is not set; SSH without X forwarding and Wayland are unsupported)')
            from Xlib.display import Display
            display = Display()
        self.display = display
        self.root_id = display.screen().root.id
        self.codes = {}
        for key, name in KEYSYMS.items():
            code = display.keysym_to_keycode(XK.string_to_keysym(name))
            if not code:
                raise ValueError(f'No X11 keycode for key {name!r}')
            self.codes[key] = code
        self.window = self.focused()
        if self.window is None:
            raise ValueError('No focused X11 window; start from a focused terminal')

    def toplevel(self, window):
        while True:
            parent = window.query_tree().parent
            if not getattr(parent, 'id', 0) or parent.id == self.root_id:
                return window.id
            window = parent

    def focused(self):
        from Xlib.error import XError
        try:
            focus = self.display.get_input_focus().focus
            if isinstance(focus, int) or not getattr(focus, 'id', 0):  # None / PointerRoot
                return None
            return self.toplevel(focus)
        except XError:  # e.g. the focused window was destroyed while walking up
            return None

    def read(self):
        if self.focused() != self.window:
            return None
        keymap = self.display.query_keymap()
        return frozenset(key for key, code in self.codes.items() if keymap[code // 8] >> (code % 8) & 1)

    def close(self):
        self.display.close()


class JogTarget:
    """Commit only validated IK endpoints; rejection leaves the target unchanged."""
    def __init__(self, model, solver, q, settings):
        self.model, self.solver, self.settings = model, solver, settings
        self.q = q.copy()
        self.pose = model.fk(q)

    def candidate(self, displacement, feedback):
        """Target translated by a world-frame displacement [m], orientation kept."""
        p = self.settings
        target = self.pose.copy()
        target[:3, 3] += displacement
        result = self.solver.solve(target, self.q)
        if not result.success or not self.model.valid_joints(result.q):
            raise ValueError(f'IK rejected: {result.reason}')
        delta = np.abs(result.q - self.q)
        if np.any(delta > p['max_joint_step']):
            raise ValueError('joint step limit')
        if np.any(delta * RATE > np.minimum(self.model.velocity, p['max_joint_velocity'])):
            raise ValueError('joint target velocity limit')
        if np.max(np.abs(result.q - feedback)) > p['tracking_tolerance']:
            raise ValueError('candidate exceeds tracking tolerance')
        return target, result.q.copy()


class KeyboardControl(Node):
    """read_keys() returns the set of held logical keys, or None without focus."""
    def __init__(self, read_keys, **kwargs):
        super().__init__('keyboard_control', **kwargs)
        self.settings = {k: self.declare_parameter(k, v).value for k, v in DEFAULTS.items()}
        if any(isinstance(v, bool) or not np.isfinite(v) or v <= 0 for v in self.settings.values()):
            raise ValueError('All jog limits must be finite and positive')
        if self.settings['speed_m_s'] > MAX_SPEED:
            raise ValueError(f'speed_m_s must not exceed {MAX_SPEED}')
        self.step = self.settings['speed_m_s'] / RATE
        self.read_keys = read_keys
        self.held = None  # keys already held at start or on focus return are not presses
        self.side, self.jog, self.finished = 'left', None, False
        self.models, self.solvers, self.positions, self.received = {}, {}, {}, {}
        self.description, self.model_fault = '', False
        self.target_clients = {s: JointTargetClient(self, arms=(s,)) for s in SIDES}
        self.method_client = AsyncParameterClient(self, INTERPOLATION_NODE)
        self.method_future = None
        self.method_checked = -float('inf')
        self.method_ready = False
        for side in SIDES:
            self.create_subscription(JointState, arm_topic(side, 'joint_states'),
                                     partial(self.feedback, side), qos_profile_sensor_data)
        self.create_subscription(String, ROBOT_DESCRIPTION_TOPIC, self.configure_message,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        description = self.declare_parameter('robot_description', '').value
        if description:
            self.configure(description)
        clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1., self.check_method, clock=clock)
        self.create_timer(1. / RATE, self.cycle, clock=clock)
        self.get_logger().info(
            f'DISARMED left | 1/2 select, e enable, hold w/s X, a/d Y, r/f Z '
            f'({1000 * self.settings["speed_m_s"]:g} mm/s), Space disarm, q exit')
        self.get_logger().warning('One command source only. Disarm/exit is NOT an emergency stop. '
                                  'Keys act only while this terminal window has focus.')

    def check_method(self):
        if self.method_future is not None and not self.method_future.done():
            return
        if self.method_client.services_are_ready():
            self.method_future = self.method_client.get_parameters(['method'])
            self.method_future.add_done_callback(self.method_result)

    def method_result(self, future):
        try:
            self.method_ready = future.result().values[0].string_value == REQUIRED_METHOD
        except Exception:
            self.method_ready = False
        self.method_checked = time.monotonic()

    def configure_message(self, message):
        try:
            self.configure(message.data)
        except (ValueError, KeyError, RuntimeError, SyntaxError, ExpatError) as exc:
            self.model_fault = True
            self.disarm(f'invalid robot_description: {exc}; restart required')

    def configure(self, description):
        if self.description:
            if description != self.description:
                self.model_fault = True
                self.disarm('robot_description changed; restart required')
            return
        with parseString(description) as robot:
            links = {link.getAttribute('name') for link in robot.getElementsByTagName('link')}
        models = {s: CRXKinematics(description, f'{s}_tcp')
                  for s in SIDES if f'{s}_tcp' in links}
        if not models:
            raise ValueError('Expected at least one CRX TCP in robot_description')
        if any(model.joint_names != JOINT_NAMES[s] for s, model in models.items()):
            raise ValueError('Expected left/right J1..J6 joint order')
        self.models = models
        self.solvers = {s: DampedLeastSquaresIK(m) for s, m in models.items()}
        self.description = description

    def feedback(self, side, message):
        if side not in self.models:
            return
        try:
            q = np.array(ordered_feedback(message, side), dtype=float)
            if not self.models[side].valid_joints(q):
                raise ValueError('invalid joint positions')
        except (ValueError, KeyError, TypeError):
            self.received.pop(side, None)
            if side == self.side and self.jog is not None:
                self.disarm('invalid feedback')
            return
        self.positions[side], self.received[side] = q, time.monotonic()

    def readiness_error(self):
        now = time.monotonic()
        if self.model_fault or not self.description:
            return 'robot description unavailable/invalid'
        if not self.method_ready or now - self.method_checked > 2.5:
            return f'waiting for {INTERPOLATION_NODE} with method={REQUIRED_METHOD}'
        if not self.target_clients[self.side].available():
            return 'interpolator missing or not ACTIVE'
        if now - self.received.get(self.side, -float('inf')) > self.settings['state_timeout']:
            return 'stale/missing feedback'
        if self.jog is not None and np.max(np.abs(self.jog.q - self.positions[self.side])) > self.settings['tracking_tolerance']:
            return 'tracking error exceeded tolerance'
        return None

    def disarm(self, reason):
        self.jog = None
        self.get_logger().info(f'DISARMED {self.side}: {reason}')

    def cycle(self):
        keys = self.read_keys()
        if keys is None:
            if self.jog is not None:
                self.disarm('terminal window lost focus')
            self.held = None
            return
        if self.held is None:
            self.held = keys
            return
        pressed, self.held = keys - self.held, keys
        if 'q' in pressed:
            self.disarm('exit; last accepted interpolation may still finish')
            self.finished = True
            return
        if pressed & {'1', '2', ' '}:
            selected = pressed & {'1', '2'}
            if len(selected) == 1:
                self.side = 'left' if selected == {'1'} else 'right'
            self.disarm('press e to enable; last accepted interpolation may still finish')
            return
        error = self.readiness_error()
        if error:
            if self.jog is not None or 'e' in pressed:
                self.disarm(error)
            return
        try:
            if 'e' in pressed:
                if self.jog is None:
                    if keys & set(MOVES):
                        self.get_logger().warning('Release movement keys before enabling')
                        return
                    self.jog = JogTarget(self.models[self.side], self.solvers[self.side],
                                         self.positions[self.side], self.settings)
                    self.get_logger().info(f'ENABLED {self.side}: TCP world XYZ {self.jog.pose[:3, 3].tolist()}')
                return
            move = direction(keys)
            if self.jog is None or not move.any():
                return
            pose, q = self.jog.candidate(move * self.step, self.positions[self.side])
            # IK may take time; do not send if feedback became stale during the solve.
            error = self.readiness_error()
            if error:
                self.disarm(error)
                return
            # Positions only (no velocities/accelerations): Ruckig plans each target to rest.
            self.target_clients[self.side].publish({self.side: q})
            self.jog.pose, self.jog.q = pose, q
            self.get_logger().info(f'{self.side} target XYZ {pose[:3, 3].round(5).tolist()}', throttle_duration_sec=.5)
        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
            self.get_logger().warning(f'Target rejected: {exc}', throttle_duration_sec=1.)


def main():
    node = keys = None
    try:
        with Terminal() as terminal:
            keys = X11Keys()

            def read_keys():
                terminal.flush()
                return keys.read()

            rclpy.init()
            try:
                node = KeyboardControl(read_keys)
                while rclpy.ok() and not node.finished:
                    rclpy.spin_once(node, timeout_sec=.02)
            finally:
                if node is not None:
                    node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ImportError as exc:
        raise SystemExit(f'{exc}; install python-xlib: sudo apt install python3-xlib') from exc
    except (ValueError, OSError) as exc:
        raise SystemExit(str(exc)) from exc
    finally:
        if keys is not None:
            keys.close()
