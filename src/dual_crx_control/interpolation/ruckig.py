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
# Planning limits = 1/3 of the controller limits, in rad, rounded down to 1e-4.
# Kept as literals because tools/ruckig_timing.py parses them with ast.literal_eval;
# tools/test_controller_limits.py checks them against the controller values.
CONTROLLER_LIMIT_FRACTION = 1 / 3
MAX_ACCELERATION = (5.4541, 5.4541, 6.5449, 8.1812, 8.1812, 8.1812)  # rad/s²
MAX_JERK = (68.1769, 68.1769, 81.8123, 102.2653, 102.2653, 102.2653)  # rad/s³
# Upper bound for the limit_fraction parameter (user decision 2026-12-11; was 0.5).
# The controller table is an alarm threshold, so keep a margin below it.
MAX_LIMIT_FRACTION = 0.8


def planning_limits(fraction=CONTROLLER_LIMIT_FRACTION, jerk_fraction=None):
    """(velocity, acceleration, jerk) planning limits for a fraction of the controller table.

    `fraction` scales acceleration, and jerk too unless `jerk_fraction` is given.
    Acceleration and jerk are rounded down to 1e-4 like the literals above, so the
    default fraction reproduces MAX_ACCELERATION / MAX_JERK exactly. Velocity is the
    model limit and does not scale.
    """
    def checked(value):
        value = float(value)
        if not math.isfinite(value) or not 0 < value <= MAX_LIMIT_FRACTION:
            raise ValueError(f'limit fraction must be in (0, {MAX_LIMIT_FRACTION}]')
        return value
    fraction = checked(fraction)
    jerk_fraction = fraction if jerk_fraction is None else checked(jerk_fraction)
    def scaled(limits_deg, f):
        return tuple(math.floor(math.radians(x) * f * 1e4 + 1e-6) / 1e4 for x in limits_deg)
    return (MAX_VELOCITY, scaled(CONTROLLER_ACCELERATION_LIMIT_DEG, fraction),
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

    def target(self, commands, positions, velocities, timestamp=None):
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
            if self.mode == 'stream':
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
