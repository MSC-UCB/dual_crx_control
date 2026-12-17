"""Planning limits must stay derived from the controller's J519 allowable limits."""
import math

import pytest

from dual_crx_control.interpolation.ruckig import (
    CONTROLLER_ACCELERATION_LIMIT_DEG, CONTROLLER_JERK_LIMIT_DEG,
    DEFAULT_ACCELERATION_LIMIT_FRACTION, DEFAULT_JERK_LIMIT_FRACTION,
    MAX_ACCELERATION, MAX_JERK, MAX_LIMIT_FRACTION, MAX_VELOCITY, planning_limits)


@pytest.mark.parametrize('planning, controller_deg, fraction', [
    (MAX_ACCELERATION, CONTROLLER_ACCELERATION_LIMIT_DEG, 1.0),
    (MAX_JERK, CONTROLLER_JERK_LIMIT_DEG, 1.0),
])
def test_planning_limits_are_fraction_of_controller_limits(planning, controller_deg, fraction):
    assert len(planning) == len(controller_deg) == 6
    for value, limit_deg in zip(planning, controller_deg):
        expected = math.radians(limit_deg) * fraction
        # Rounded down to 1e-4: never above the fraction, at most 1e-4 below it.
        assert expected - 1e-4 <= value <= expected


def test_fractions_never_exceed_the_controller_table():
    # Defaults (decided 2026-12-12): full acceleration table, 0.333 of the jerk table
    # (higher jerk excited arm vibration on hardware); nothing may go above the table.
    assert DEFAULT_ACCELERATION_LIMIT_FRACTION == 1.0 and DEFAULT_JERK_LIMIT_FRACTION == 0.333
    assert MAX_LIMIT_FRACTION == 1.0


@pytest.mark.parametrize('args', [(1.0, 1.0), (1, 1)])
def test_full_fractions_reproduce_the_literals(args):
    assert planning_limits(*args) == (MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)


def test_defaults_are_full_acceleration_and_a_third_of_the_jerk_table():
    # "1.0" / "0.333" are the launch default strings.
    velocity, acceleration, jerk = planning_limits()
    assert (velocity, acceleration) == (MAX_VELOCITY, MAX_ACCELERATION)
    assert jerk == planning_limits(1.0, 0.333)[2]
    for value, limit_deg in zip(jerk, CONTROLLER_JERK_LIMIT_DEG):
        assert math.radians(limit_deg) * .333 - 1e-4 <= value <= math.radians(limit_deg) * .333


@pytest.mark.parametrize('fraction', [1 / 3, 0.5, 0.8])
def test_scaled_limits_follow_the_controller_table(fraction):
    velocity, acceleration, jerk = planning_limits(fraction, fraction)
    assert velocity == MAX_VELOCITY
    for planned, controller_deg in ((acceleration, CONTROLLER_ACCELERATION_LIMIT_DEG),
                                    (jerk, CONTROLLER_JERK_LIMIT_DEG)):
        for value, limit_deg in zip(planned, controller_deg):
            expected = math.radians(limit_deg) * fraction
            assert expected - 1e-4 <= value <= expected


def test_acceleration_and_jerk_fractions_are_independent():
    velocity, acceleration, jerk = planning_limits(acceleration_fraction=.5, jerk_fraction=1.0)
    assert (velocity, jerk) == (MAX_VELOCITY, MAX_JERK)
    assert acceleration == planning_limits(.5, .5)[1]
    velocity, acceleration, jerk = planning_limits(jerk_fraction=.5)
    assert (velocity, acceleration) == (MAX_VELOCITY, MAX_ACCELERATION)
    assert jerk == planning_limits(.5, .5)[2]


@pytest.mark.parametrize('fraction', [0., -0.1, 1.01, math.nan, math.inf])
def test_acceleration_fraction_outside_the_allowed_range_is_rejected(fraction):
    with pytest.raises(ValueError, match='acceleration_limit_fraction'):
        planning_limits(acceleration_fraction=fraction)


@pytest.mark.parametrize('fraction', [0., -0.1, 1.01, math.nan, math.inf])
def test_jerk_fraction_outside_the_allowed_range_is_rejected(fraction):
    with pytest.raises(ValueError, match='jerk_limit_fraction'):
        planning_limits(jerk_fraction=fraction)
