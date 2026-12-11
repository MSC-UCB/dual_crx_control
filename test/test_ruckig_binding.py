"""Ruckig binding: disabled DOFs (the arm that is never targeted) stay finite.

ruckig 0.9.2 (calculator_target.hpp) copies the step-1 profile of every DOF into
the trajectory when the whole trajectory has zero duration (target == current
state); for disabled DOFs that profile is never computed, so the output is
whatever the reused heap memory held. The tests first fill and free heap
memory with 0xFF bytes (a NaN bit pattern) to make that deterministic.
"""
import math

import numpy as np

from dual_crx_control._ruckig import Generator
from dual_crx_control.interpolation.ruckig import (
    MAX_ACCELERATION, MAX_JERK, MAX_VELOCITY, RuckigInterpolation)

ZERO = np.zeros(6)


def poison_heap():
    junk = [bytearray(b'\xff' * (64 << 10)) for _ in range(8)]
    del junk


def test_disabled_dofs_report_their_held_state():
    for _ in range(3):
        poison_heap()
        generator = Generator(.002, MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)
        generator.target(0, ZERO, ZERO, ZERO, ZERO, ZERO)  # zero-duration plan, right arm disabled
        for _ in range(3):
            q, v, a = generator.step()
            assert np.isfinite(q).all() and np.isfinite(v).all() and np.isfinite(a).all()
            assert np.allclose(q[6:], 0) and np.allclose(v[6:], 0) and np.allclose(a[6:], 0)


def test_one_arm_planner_holds_then_moves():
    start = np.array([.1, .5, -.5, 0., 1., 0.])
    for mode in ('stream', 'waypoint'):
        poison_heap()
        planner = RuckigInterpolation(.002, mode=mode, input_period=.01, target_timeout=.02)
        for k in range(150):
            q = start.copy()
            if k >= 50:  # hold the start pose first, as clients do
                q[0] += math.radians(5) * math.sin(2 * math.pi * (k - 50) * .01 / 1.2)
            planner.target({'left': q}, {'left': start}, {'left': ZERO}, timestamp=k * .01)
            for s in range(5):
                out = planner.step(timestamp=k * .01 + (s + 1) * .002)
                assert set(out) == {'left'} and np.isfinite(out['left']).all()
        assert abs(out['left'][0] - start[0]) > 1e-3  # it really moved
