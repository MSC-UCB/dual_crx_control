"""Time-synchronized Ruckig reference state for one or both arms."""
import math
import time

import numpy as np

from dual_crx_control._ruckig import Generator
from dual_crx_control.robot.joint_config import SIDES

# CRX-5iA model: fanuc_crx_description/urdf/crx5ia_urdf_macro.xacro.
MAX_VELOCITY = tuple(math.radians(v) for v in (150, 150, 180, 225, 225, 225))
# J519 Stream Motion allowable upper limits read from both CRX-5iA controllers
# on 2026-12-10 (identical): full payload, bin 19 = the most conservative bin
# (highest TCP speed). Exceeding them raises a Stream Motion alarm.
CONTROLLER_ACCELERATION_LIMIT_DEG = (937.5, 937.5, 1125.0, 1406.25, 1406.25, 1406.25)  # deg/s²
CONTROLLER_JERK_LIMIT_DEG = (11718.75, 11718.75, 14062.5, 17578.125, 17578.125, 17578.125)  # deg/s³
# MAX_* = the full controller limits in rad, rounded down to 1e-4 so they never exceed
# the table. Default fractions (user decisions 2026-12-12): acceleration 1.0; jerk 0.333,
# because jerk 0.45 and above excited ~10-14 Hz arm vibration on hardware (2 deg J1
# steps tripped the DCS contact stop at 150 N; 0.35 and 0.4 were clean, 0.333 has margin).
# See agents/journals/2026-12-12/02-contact-stop-step-sweep.md.
# Kept as literals because test/ruckig_timing.py parses them with ast.literal_eval;
# test/test_controller_limits.py checks them against the controller values.
DEFAULT_ACCELERATION_LIMIT_FRACTION = 1.0
DEFAULT_JERK_LIMIT_FRACTION = 0.333
MAX_ACCELERATION = (16.3624, 16.3624, 19.6349, 24.5436, 24.5436, 24.5436)  # rad/s²
MAX_JERK = (204.5307, 204.5307, 245.4369, 306.7961, 306.7961, 306.7961)  # rad/s³
# Upper bound for both fraction parameters: the controller table itself, which is
# the Stream Motion alarm threshold.
MAX_LIMIT_FRACTION = 1.0


def planning_limits(acceleration_fraction=DEFAULT_ACCELERATION_LIMIT_FRACTION,
                    jerk_fraction=DEFAULT_JERK_LIMIT_FRACTION):
    """(velocity, acceleration, jerk) planning limits as fractions of the controller table.

    `acceleration_fraction` scales only the acceleration limit and `jerk_fraction`
    only the jerk limit. Both are rounded down to 1e-4 like the literals above, so
    fractions of 1.0 reproduce MAX_ACCELERATION / MAX_JERK exactly (the defaults are
    1.0 and 0.333). Velocity is the model limit and does not scale.
    """
    def checked(name, value):
        value = float(value)
        if not math.isfinite(value) or not 0 < value <= MAX_LIMIT_FRACTION:
            raise ValueError(f'{name} must be in (0, {MAX_LIMIT_FRACTION}], got {value}')
        return value
    acceleration_fraction = checked('acceleration_limit_fraction', acceleration_fraction)
    jerk_fraction = checked('jerk_limit_fraction', jerk_fraction)
    def scaled(limits_deg, f):
        return tuple(math.floor(math.radians(x) * f * 1e4 + 1e-6) / 1e4 for x in limits_deg)
    return (MAX_VELOCITY, scaled(CONTROLLER_ACCELERATION_LIMIT_DEG, acceleration_fraction),
            scaled(CONTROLLER_JERK_LIMIT_DEG, jerk_fraction))


class RuckigInterpolation:
    def __init__(self, dt, *, mode='waypoint', input_period=None, target_timeout=None,
                 minimum_duration=None, limits=None):
        if mode not in ('waypoint', 'stream'):
            raise ValueError('Ruckig target mode must be waypoint or stream')
        if mode == 'stream' and (
                input_period is None or not math.isfinite(input_period) or input_period <= 0):
            raise ValueError('stream mode requires a positive input period')
        if target_timeout is not None and (
                not math.isfinite(target_timeout) or target_timeout <= 0):
            raise ValueError('Ruckig target timeout must be positive')
        if minimum_duration is not None and (
                not math.isfinite(minimum_duration) or minimum_duration < 0):
            raise ValueError('Ruckig minimum duration must be finite and non-negative')
        self.max_velocity, self.max_acceleration, self.max_jerk = (
            (MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK) if limits is None else limits)
        self.generator = Generator(dt, self.max_velocity, self.max_acceleration, self.max_jerk)
        # Each new target arrives no earlier than this after it is planned (the
        # 'reach it one input period later' semantics); stops ignore it.
        self.minimum_duration = minimum_duration or 0.
        self.active = set()
        self.mode = mode
        self.input_period = input_period
        self.target_timeout = target_timeout
        self.stream_state = {}
        self.targets = {}
        self.last_step_time = None
        self.positions = {}
        self.velocity = {}
        self.acceleration = {}

    def target(self, commands, positions, velocities, timestamp=None, target_velocities=None):
        """Plan to the new targets.

        target_velocities (optional, per arm, rad/s) are the upstream trajectory's own
        velocities. Stream mode passes them through (clipped to the limits) instead of
        estimating the velocity from consecutive targets; waypoint mode ignores them.
        """
        timestamp = time.monotonic() if timestamp is None else float(timestamp)
        if not math.isfinite(timestamp):
            raise ValueError('Ruckig target timestamp must be finite')
        for side, q in commands.items():
            q = np.asarray(q, dtype=float)
            if q.shape != (6,) or not np.isfinite(q).all():
                raise ValueError('Ruckig targets must be finite six-joint vectors')
            target_velocity = np.zeros(6)
            # Stream mode passes no target acceleration: a second difference of
            # sampled targets lags by a period and makes Ruckig overshoot.
            target_acceleration = np.zeros(6)
            given = None if target_velocities is None else target_velocities.get(side)
            if given is not None:
                given = np.asarray(given, dtype=float)
                if given.shape != (6,) or not np.isfinite(given).all():
                    raise ValueError('Ruckig target velocities must be finite six-joint vectors')
            if self.mode == 'stream' and given is not None:
                target_velocity = np.clip(given, -np.asarray(self.max_velocity), np.asarray(self.max_velocity))
                self.stream_state[side] = {
                    'target': q.copy(), 'timestamp': timestamp, 'holding': False,
                }
            elif self.mode == 'stream':
                state = self.stream_state.get(side)
                if state is not None:
                    # Arrival times jitter by a few ms (callbacks wait for the
                    # 500 Hz tick); dividing by them turned that into velocity
                    # noise, overshoot and ~200 ms lag at 100 Hz on hardware.
                    # Publishers run on a fixed-rate timer, so count whole input
                    # periods instead: at least one, a dropped sample counts two.
                    periods = max(1, round((timestamp - state['timestamp']) / self.input_period))
                    target_velocity = np.clip(
                        (q - state['target']) / (periods * self.input_period),
                        -np.asarray(self.max_velocity), np.asarray(self.max_velocity))
                self.stream_state[side] = {
                    'target': q.copy(), 'timestamp': timestamp, 'holding': False,
                }
            self.generator.set_minimum_duration(self.minimum_duration)
            self.generator.target(
                SIDES.index(side), q, positions[side], velocities[side],
                target_velocity, target_acceleration)
            self.targets[side] = q.copy()
            self.active.add(side)

    def stop(self):
        """Target the current reference position with zero velocity/acceleration."""
        zeros = np.zeros(6)
        self.generator.set_minimum_duration(0.)
        for side in self.active:
            if side in self.positions:
                self.generator.target(SIDES.index(side), self.positions[side], zeros, zeros, zeros, zeros)
                self.targets[side] = self.positions[side].copy()
            if side in self.stream_state:
                self.stream_state[side]['holding'] = True

    def hold_at(self, positions):
        """Plan from the current reference state to rest at `positions` (e.g. the measured joints).

        Used on a DCS contact stop: the reference leads the arm by the servo lag, so resting
        at the last reference would keep pressing; resting at the measured joints does not.
        Arms without a given position rest at their current reference.
        """
        zeros = np.zeros(6)
        self.generator.set_minimum_duration(0.)
        for side in self.active:
            q = positions.get(side, self.positions.get(side))
            if q is None:
                continue
            q = np.asarray(q, dtype=float)
            if q.shape != (6,) or not np.isfinite(q).all():
                raise ValueError('Ruckig hold positions must be finite six-joint vectors')
            self.generator.target(SIDES.index(side), q, zeros, zeros, zeros, zeros)
            self.targets[side] = q.copy()
            if side in self.stream_state:
                self.stream_state[side]['holding'] = True

    def finished(self):
        return all(side in self.velocity
                   and not np.any(np.abs(self.velocity[side]) > 1e-9)
                   and not np.any(np.abs(self.acceleration[side]) > 1e-9) for side in self.active)

    def step(self, timestamp=None):
        timestamp = time.monotonic() if timestamp is None else float(timestamp)
        if not math.isfinite(timestamp):
            raise ValueError('Ruckig step timestamp must be finite')
        if self.mode == 'stream' and self.target_timeout is not None:
            for side in tuple(self.active):
                state = self.stream_state.get(side)
                if state is None or state['holding']:
                    continue
                if timestamp - state['timestamp'] >= self.target_timeout:
                    zeros = np.zeros(6)
                    self.generator.set_minimum_duration(0.)
                    self.generator.target(
                        SIDES.index(side), state['target'], zeros, zeros,
                        zeros, zeros)
                    state['holding'] = True
        positions, velocities, accelerations = self.generator.step()
        self.last_step_time = timestamp
        q = np.asarray(positions).reshape(2, 6)
        v = np.asarray(velocities).reshape(2, 6)
        a = np.asarray(accelerations).reshape(2, 6)
        # At rest on the target, report the target itself: planning relative to the
        # start pose and rounding the displacement leave ~1e-12 rad, and callers
        # (e.g. the Cartesian scripts) test "holding the last target" exactly.
        for i, side in enumerate(SIDES):
            goal = self.targets.get(side)
            if (side in self.active and goal is not None and not np.any(np.abs(v[i]) > 1e-9)
                    and not np.any(np.abs(a[i]) > 1e-9) and np.all(np.abs(q[i] - goal) <= 1e-9)):
                q[i] = goal
        self.positions = {s: q[i].copy() for i, s in enumerate(SIDES) if s in self.active}
        self.velocity = {s: v[i].copy() for i, s in enumerate(SIDES) if s in self.active}
        self.acceleration = {s: a[i].copy() for i, s in enumerate(SIDES) if s in self.active}
        return {s: q[i].copy() for i, s in enumerate(SIDES) if s in self.active}
