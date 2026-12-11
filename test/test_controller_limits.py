"""Planning limits must stay derived from the controller's J519 allowable limits."""
import math

import pytest

from dual_crx_control.interpolation.ruckig import (
    CONTROLLER_ACCELERATION_LIMIT_DEG, CONTROLLER_JERK_LIMIT_DEG, CONTROLLER_LIMIT_FRACTION,
    MAX_ACCELERATION, MAX_JERK, MAX_LIMIT_FRACTION, MAX_VELOCITY, planning_limits)


@pytest.mark.parametrize('planning, controller_deg', [
    (MAX_ACCELERATION, CONTROLLER_ACCELERATION_LIMIT_DEG),
    (MAX_JERK, CONTROLLER_JERK_LIMIT_DEG),
])
def test_planning_limits_are_fraction_of_controller_limits(planning, controller_deg):
    assert len(planning) == len(controller_deg) == 6
    for value, limit_deg in zip(planning, controller_deg):
        expected = math.radians(limit_deg) * CONTROLLER_LIMIT_FRACTION
        # Rounded down to 1e-4: never above the fraction, at most 1e-4 below it.
        assert expected - 1e-4 <= value <= expected


def test_fraction_leaves_margin_below_controller_alarm():
    # Default stays conservative; the launch argument may raise it up to 0.8
    # (decided 2026-12-11), never to the alarm threshold itself.
    assert 0 < CONTROLLER_LIMIT_FRACTION <= 0.5
    assert CONTROLLER_LIMIT_FRACTION < MAX_LIMIT_FRACTION == 0.8


@pytest.mark.parametrize('fraction', [CONTROLLER_LIMIT_FRACTION, 0.3333333333333333])
def test_default_fraction_reproduces_the_literals(fraction):
    # 0.3333333333333333 is the launch default string.
    assert planning_limits(fraction) == (MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK)


@pytest.mark.parametrize('fraction', [0.5, 0.8])
def test_scaled_limits_follow_the_controller_table(fraction):
    velocity, acceleration, jerk = planning_limits(fraction)
    assert velocity == MAX_VELOCITY
    for planned, controller_deg in ((acceleration, CONTROLLER_ACCELERATION_LIMIT_DEG),
                                    (jerk, CONTROLLER_JERK_LIMIT_DEG)):
        for value, limit_deg in zip(planned, controller_deg):
            expected = math.radians(limit_deg) * fraction
            assert expected - 1e-4 <= value <= expected


@pytest.mark.parametrize('fraction', [0., -0.1, 0.81, 1., math.nan, math.inf])
def test_fraction_outside_the_allowed_range_is_rejected(fraction):
    with pytest.raises(ValueError):
        planning_limits(fraction)


def test_jerk_fraction_scales_only_the_jerk_limit():
    velocity, acceleration, jerk = planning_limits(CONTROLLER_LIMIT_FRACTION, .8)
    assert (velocity, acceleration) == (MAX_VELOCITY, MAX_ACCELERATION)
    assert jerk == planning_limits(.8)[2]
    assert planning_limits(.5, .5) == planning_limits(.5)


@pytest.mark.parametrize('jerk_fraction', [0., -0.1, 0.81, math.nan])
def test_jerk_fraction_outside_the_allowed_range_is_rejected(jerk_fraction):
    with pytest.raises(ValueError):
        planning_limits(CONTROLLER_LIMIT_FRACTION, jerk_fraction)
