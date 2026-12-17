"""ROS-independent motion gate, tracking monitor and output guards for the interpolator.

The interpolator publishes only while the gate is open. Close reasons:

- A (software side not ready; hardware still follows commands): stale joint
  feedback, collision limiter not ARMED, joint limits unknown. The interpolator
  stops smoothly at its current reference, then waits.
- B (controller not controllable; hardware no longer follows commands): FANUC
  robot_status missing/stale, motion_possible false, in_error, e_stopped,
  tp_enabled, or the DCS contact stop in ESCP (push to escape: the controller moves
  the arm). The interpolator stops publishing at once and drops its state.
- C (DCS contact stop STOP while the controller still follows the stream): the
  controller reports STOP ~110-185 ms before motion_possible false. The reference
  leads the arm by the servo lag (~0.7 mm at 5 mm/s on hardware), so freezing it
  kept pressing; instead the interpolator brings the reference to rest at the
  measured joints within its limits, then waits. Kind B overrides C.

Every return to motion re-initializes from measured positions.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

FEEDBACK_TIMEOUT_SEC = 0.1
STATUS_TIMEOUT_SEC = 0.5
LIMIT_MARGIN_RAD = math.radians(1.0)
STEP_FACTOR = 1.5
DEVIATION_HOLD_SEC = 0.05
VELOCITY_WINDOW_SEC = 0.2
DEFAULT_TOLERANCE_DEG = 2.0
DEFAULT_TOLERANCE_LAG_SEC = 0.2

# fanuc_msgs/RobotStatus.contact_stop_mode values that close the gate at once.
CONTACT_STOP_STOP, CONTACT_STOP_ESCP = 2, 4

WAIT, ACTIVE, STOPPING, FAULT = 'WAIT', 'ACTIVE', 'STOPPING', 'FAULT'
SOFTWARE, CONTROLLER, CONTACT = 'A', 'B', 'C'


def parse_joint_limits(description, side):
    """Return (lower, upper) radians for side_J1..J6 from a URDF string."""
    root = ET.fromstring(description)
    lower, upper = [], []
    for i in range(1, 7):
        joint = root.find(f"joint[@name='{side}_J{i}']")
        limit = None if joint is None else joint.find('limit')
        if joint is None or joint.get('type') != 'revolute' or limit is None:
            raise ValueError(f'missing revolute joint limits for {side}_J{i}')
        lower.append(float(limit.get('lower', 'nan')))
        upper.append(float(limit.get('upper', 'nan')))
    lower, upper = np.array(lower), np.array(upper)
    if not np.isfinite([lower, upper]).all() or np.any(upper - lower <= 2 * LIMIT_MARGIN_RAD):
        raise ValueError(f'invalid joint limits for {side}')
    return lower, upper


def check_target_limits(commands, limits, margin=LIMIT_MARGIN_RAD):
    """Raise ValueError if any commanded joint is outside its limits minus margin."""
    for side, q in commands.items():
        lower, upper = limits[side]
        bad = np.flatnonzero((q < lower + margin) | (q > upper - margin))
        if bad.size:
            j = int(bad[0])
            raise ValueError(
                f'{side}_J{j + 1} target {math.degrees(q[j]):.2f} deg outside '
                f'[{math.degrees(lower[j] + margin):.2f}, {math.degrees(upper[j] - margin):.2f}] deg '
                f'(URDF limits minus {math.degrees(margin):g} deg)')


def check_stopping_limits(envelopes, limits, margin=LIMIT_MARGIN_RAD):
    """Raise ValueError if a target in motion could carry a joint past its limits minus margin.

    envelopes: {side: (lower, upper)} positions the reference covers when no further
    target arrives after this one (RuckigInterpolation.stopping_envelope()).
    """
    for side, (low, high) in envelopes.items():
        lower, upper = limits[side]
        low, high = np.asarray(low), np.asarray(high)
        bad = np.flatnonzero((low < lower + margin) | (high > upper - margin))
        if bad.size:
            j = int(bad[0])
            raise ValueError(
                f'{side}_J{j + 1} target in motion would reach [{math.degrees(low[j]):.2f}, '
                f'{math.degrees(high[j]):.2f}] deg if no further target came (timeout, then brake); '
                f'allowed [{math.degrees(lower[j] + margin):.2f}, {math.degrees(upper[j] - margin):.2f}] deg')


def clamp_step(previous, q, max_step):
    """Limit the per-tick output change; return (q_out, clamped)."""
    if previous is None:
        return q, False
    delta = q - previous
    limited = np.clip(delta, -max_step, max_step)
    return previous + limited, bool(np.any(limited != delta))


class MotionGate:
    """Track gate inputs; ``evaluate(now)`` returns (kind, reasons) with kind None when open."""

    def __init__(self, arms, *, require_status, require_limiter, require_controller=True):
        self.arms = tuple(arms)
        self.require_status, self.require_limiter = require_status, require_limiter
        self.require_controller = require_controller
        self.feedback_at, self.status = {}, {}
        self.controller_active = {}
        self.limiter_state = None
        self.limits = {}

    def feedback(self, side, now):
        self.feedback_at[side] = now

    def robot_status(self, side, now, *, motion_possible, in_error, e_stopped, tp_enabled,
                     contact_stop_mode=None):
        self.status[side] = (now, bool(motion_possible), bool(in_error), bool(e_stopped), bool(tp_enabled),
                             None if contact_stop_mode is None else int(contact_stop_mode))

    def limiter(self, state):
        self.limiter_state = state

    def command_controller(self, side, active):
        """Whether the arm's forward_position_controller is active (commands are not dropped)."""
        self.controller_active[side] = bool(active)

    def evaluate(self, now):
        controller, contact, software = [], [], []
        if self.require_status:
            for side in self.arms:
                entry = self.status.get(side)
                if entry is None or now - entry[0] > STATUS_TIMEOUT_SEC:
                    controller.append(f'{side} robot_status missing or stale')
                    continue
                _, possible, error, estop, tp, mode = entry
                if mode == CONTACT_STOP_STOP:
                    contact.append(f'{side} contact stop STOP')
                controller += [f'{side} {text}' for text, bad in (
                    ('contact stop ESCP (push to escape)', mode == CONTACT_STOP_ESCP),
                    ('motion_possible=false', not possible), ('in_error', error),
                    ('e_stopped', estop), ('tp_enabled', tp)) if bad]
        if self.require_controller:
            controller += [f'{side} forward_position_controller not active'
                           for side in self.arms if not self.controller_active.get(side)]
        for side in self.arms:
            at = self.feedback_at.get(side)
            if at is None or now - at > FEEDBACK_TIMEOUT_SEC:
                software.append(f'{side} joint feedback stale')
            if side not in self.limits:
                software.append(f'{side} joint limits unknown (no robot_description)')
        if self.require_limiter and self.limiter_state != 'ARMED':
            software.append(f'collision limiter {self.limiter_state or "unknown"}')
        if controller:
            return CONTROLLER, contact + controller + software
        if contact:
            return CONTACT, contact + software
        if software:
            return SOFTWARE, software
        return None, []


class TrackingMonitor:
    """Fault when |measured - commanded| > base + lag * recent |v_cmd| for longer than the hold time."""

    def __init__(self, *, tolerance_rad, lag_sec, hold_sec=DEVIATION_HOLD_SEC):
        if not (tolerance_rad > 0 and lag_sec >= 0 and hold_sec > 0):
            raise ValueError('tracking tolerance must be positive and lag non-negative')
        self.tolerance, self.lag, self.hold = tolerance_rad, lag_sec, hold_sec
        self.reset()

    def reset(self):
        self.commands = {}
        self.exceeded_since = {}

    def command(self, side, now, q):
        history = self.commands.setdefault(side, [])
        history.append((now, np.array(q, float)))
        while history and now - history[0][0] > VELOCITY_WINDOW_SEC:
            history.pop(0)

    def recent_speed(self, side):
        history = self.commands.get(side, [])
        speed = np.zeros(6)
        for (t0, q0), (t1, q1) in zip(history, history[1:]):
            if t1 > t0:
                speed = np.maximum(speed, np.abs(q1 - q0) / (t1 - t0))
        return speed

    def measure(self, side, now, q):
        """Return None, or a fault description once the deviation has persisted."""
        history = self.commands.get(side)
        if not history:
            return None
        error = np.abs(np.asarray(q, float) - history[-1][1])
        allowed = self.tolerance + self.lag * self.recent_speed(side)
        if not np.any(error > allowed):
            self.exceeded_since.pop(side, None)
            return None
        since = self.exceeded_since.setdefault(side, now)
        if now - since < self.hold:
            return None
        j = int(np.argmax(error - allowed))
        return (f'{side}_J{j + 1} tracking error {math.degrees(error[j]):.2f} deg > '
                f'{math.degrees(allowed[j]):.2f} deg for {1000 * (now - since):.0f} ms')
