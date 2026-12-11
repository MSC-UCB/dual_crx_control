"""Planning limits must stay derived from the controller's J519 allowable limits."""
import math

import pytest

from dual_crx_control.interpolation.ruckig import (
    CONTROLLER_ACCELERATION_LIMIT_DEG, CONTROLLER_JERK_LIMIT_DEG, CONTROLLER_LIMIT_FRACTION,
    MAX_ACCELERATION, MAX_JERK)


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
    assert 0 < CONTROLLER_LIMIT_FRACTION <= 0.5
