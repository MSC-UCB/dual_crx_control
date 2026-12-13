"""Ruckig binding: disabled DOFs stay finite; join(), brake() and stopping_envelope().

ruckig 0.9.2 (calculator_target.hpp) copies the step-1 profile of every DOF into
the trajectory when the whole trajectory has zero duration (target == current
state); for disabled DOFs that profile is never computed, so the output is
whatever the reused heap memory held. The tests first fill and free heap
memory with 0xFF bytes (a NaN bit pattern) to make that deterministic.
"""
import math

import numpy as np
import pytest

from dual_crx_control._ruckig import Generator, stopping_envelope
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
    for velocities in (False, True):
        poison_heap()
        planner = RuckigInterpolation(.002, target_timeout=.02)
        w = 2 * math.pi / 1.2
        for k in range(150):
            q, v = start.copy(), np.zeros(6)
            if k >= 50:  # hold the start pose first, as clients do
                q[0] += math.radians(5) * math.sin(w * (k - 50) * .01)
                v[0] = math.radians(5) * w * math.cos(w * (k - 50) * .01)
            planner.target({'left': q}, {'left': start}, {'left': ZERO}, timestamp=k * .01,
                           target_velocities={'left': v} if velocities else None)
            for s in range(5):
                out = planner.step(timestamp=k * .01 + (s + 1) * .002)
                assert set(out) == {'left'} and np.isfinite(out['left']).all()
        assert abs(out['left'][0] - start[0]) > 1e-3  # it really moved


def test_brake_stops_one_arm_from_motion_and_target_resumes_position_control():
    generator = Generator(.002, MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)
    target = np.array([1., -.5, 0., 0., 0., 0.])
    generator.target(0, target, ZERO, ZERO, ZERO, ZERO)
    generator.target(1, target, ZERO, ZERO, ZERO, ZERO)
    for _ in range(80):                       # both arms accelerating
        q, v, a = (np.asarray(x) for x in generator.step())
    lower, upper = stopping_envelope(q[6:], v[6:], a[6:], 0., MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)
    generator.brake(1)
    right = []
    for _ in range(400):
        q, v, a = (np.asarray(x) for x in generator.step())
        right.append((q[6:], v[6:]))
    positions = np.array([p for p, _ in right])
    velocities = np.array([w for _, w in right])
    np.testing.assert_allclose(velocities[-1], 0., atol=1e-12)
    assert np.all(velocities[:, 0] >= -1e-12) and np.all(velocities[:, 1] <= 1e-12), 'no reversal'
    # The envelope is the brake's own position range (J1 moves up, J2 down); the right arm
    # stops short of its target.
    assert positions[:, 0].max() == pytest.approx(upper[0], abs=1e-9)
    assert positions[:, 1].min() == pytest.approx(lower[1], abs=1e-9)
    assert positions[-1, 0] < target[0] - .1
    np.testing.assert_allclose(q[:6], target, atol=1e-12)        # the left arm went on to its target
    generator.target(1, target, ZERO, ZERO, ZERO, ZERO)
    for _ in range(600):
        q, v, a = (np.asarray(x) for x in generator.step())
    np.testing.assert_allclose(q[6:], target, atol=1e-9)


def test_stopping_envelope_extrapolates_then_brakes():
    v_max, a_max, j_max = MAX_VELOCITY[0], MAX_ACCELERATION[0], MAX_JERK[0]
    # From full speed with jerk-limited deceleration (triangular when a_max is not reached).
    v = np.array([v_max, 0., 0., 0., 0., 0.])
    _, upper = stopping_envelope(ZERO, v, ZERO, 0., MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)
    a_peak = min(a_max, math.sqrt(v_max * j_max))
    t_ramp = a_peak / j_max
    t_flat = max(0., v_max / a_peak - t_ramp)
    expected = v_max * (2 * t_ramp + t_flat) / 2
    assert upper[0] == pytest.approx(expected, rel=1e-6)
    # Extrapolation first: tau seconds at constant velocity add v * tau.
    _, later = stopping_envelope(ZERO, v, ZERO, .04, MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)
    assert later[0] == pytest.approx(expected + v_max * .04, rel=1e-6)
    # A reversing extrapolation covers the turning point too.
    lower, upper = (np.asarray(x) for x in stopping_envelope(
        ZERO, np.full(6, .1), np.full(6, -10.), .1, MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK))
    np.testing.assert_allclose(upper, .1**2 / (2 * 10.), rtol=1e-9)   # turning point v²/(2|a|)
    assert np.all(lower < -.03)
    with pytest.raises(ValueError):
        stopping_envelope(ZERO, np.full(6, np.nan), ZERO, 0., MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)


def _on_trajectory(generator, arm, q, v, a, due, steps, dt=.002):
    """Step the generator; return (times, reference minus the trajectory through (q, v, a) at `due`)."""
    times, errors = [], []
    for k in range(1, steps + 1):
        t = k * dt
        position = np.asarray(generator.step()[0])[arm * 6:arm * 6 + 6]
        d = t - due
        times.append(t)
        errors.append(position - (q + v * d + a * d * d / 2))
    return np.array(times), np.array(errors)


@pytest.mark.parametrize('shift', [-.004, 0., .004])
def test_join_lands_exactly_on_the_trajectory_from_behind_on_or_ahead(shift):
    """Each joint joins the target's trajectory at the earliest on-time point >= its due time.

    The arm first follows one trajectory, then gets the same trajectory with its time base
    moved by `shift` (as arrival jitter does): the reference must end up exactly on the new
    one within a fraction of a second, never stretched for ~0.2 s as a time-synchronized
    plan to a target in motion can be (journal 2026-12-14/01, section 9).
    """
    generator = Generator(.002, MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)
    q = np.array([.01, -.02, .005, 0., .03, -.01])
    v = np.array([.3, -.2, .1, 0., .4, -.25])
    a = np.array([.5, .8, -.6, 0., -1., .2])
    generator.join(0, q, ZERO, ZERO, v, a, .014, .25)
    times, errors = _on_trajectory(generator, 0, q, v, a, .014, 150)
    joined = np.abs(errors).max(axis=1) < 1e-9
    assert joined[-1] and times[np.argmax(joined)] < .2
    # The same trajectory, due `shift` later: the reference is now ahead (shift > 0) or behind.
    d = times[-1]  # the first trajectory's state at (now + .014), the second target's due time
    q_now, v_now = q + v * d + a * d * d / 2, v + a * d
    generator.join(0, q_now, ZERO, ZERO, v_now, a, .014 + shift, .25)
    times, errors = _on_trajectory(generator, 0, q_now, v_now, a, .014 + shift, 150)
    joined = np.abs(errors).max(axis=1) < 1e-9
    assert joined[-1] and times[np.argmax(joined)] < .2
    if shift == 0.:
        assert times[np.argmax(joined)] == pytest.approx(.014, abs=.002)


def test_join_falls_back_to_a_synchronized_plan_beyond_the_horizon():
    """A target in motion too far away to join within the horizon is planned to as a state."""
    generator = Generator(.002, MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)
    q = np.array([1., 0., 0., 0., 0., 0.])
    v = np.array([.1, 0., 0., 0., 0., 0.])
    generator.join(0, q, ZERO, ZERO, v, ZERO, .01, .05)
    positions = [np.asarray(generator.step()[0])[:6] for _ in range(1000)]
    passed = np.argmax([p[0] >= 1. for p in positions])
    assert 0 < passed and positions[-1][0] > 1.  # reaches q, then continues at v
    with pytest.raises(ValueError):
        generator.join(0, q, ZERO, ZERO, v, ZERO, .01, -1.)

