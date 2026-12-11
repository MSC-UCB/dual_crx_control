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


class RuckigInterpolation:
    def __init__(self, dt, *, mode='waypoint', input_period=None, target_timeout=None):
        if mode not in ('waypoint', 'stream'):
            raise ValueError('Ruckig target mode must be waypoint or stream')
        if mode == 'stream' and (
                input_period is None or not math.isfinite(input_period) or input_period <= 0):
            raise ValueError('stream mode requires a positive input period')
        if target_timeout is not None and (
                not math.isfinite(target_timeout) or target_timeout <= 0):
            raise ValueError('Ruckig target timeout must be positive')
        self.generator = Generator(dt, MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)
        self.active = set()
        self.mode = mode
        self.input_period = input_period
        self.target_timeout = target_timeout
        self.stream_state = {}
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
                        -np.asarray(MAX_VELOCITY), np.asarray(MAX_VELOCITY))
                self.stream_state[side] = {
                    'target': q.copy(), 'timestamp': timestamp, 'holding': False,
                }
            self.generator.target(
                SIDES.index(side), q, positions[side], velocities[side],
                target_velocity, target_acceleration)
            self.active.add(side)

    def stop(self):
        """Target the current reference position with zero velocity/acceleration."""
        zeros = np.zeros(6)
        for side in self.active:
            if side in self.positions:
                self.generator.target(SIDES.index(side), self.positions[side], zeros, zeros, zeros, zeros)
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
                    self.generator.target(
                        SIDES.index(side), state['target'], zeros, zeros,
                        zeros, zeros)
                    state['holding'] = True
        positions, velocities, accelerations = self.generator.step()
        self.last_step_time = timestamp
        q = np.asarray(positions).reshape(2, 6)
        v = np.asarray(velocities).reshape(2, 6)
        a = np.asarray(accelerations).reshape(2, 6)
        self.positions = {s: q[i].copy() for i, s in enumerate(SIDES) if s in self.active}
        self.velocity = {s: v[i].copy() for i, s in enumerate(SIDES) if s in self.active}
        self.acceleration = {s: a[i].copy() for i, s in enumerate(SIDES) if s in self.active}
        return {s: q[i].copy() for i, s in enumerate(SIDES) if s in self.active}
