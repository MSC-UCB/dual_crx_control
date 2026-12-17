"""Test trajectory profiles as pure functions of time (no ROS).

Every profile returns a joint offset in the unit of its amplitude. t is measured
from the start of the motion (after any initial hold); t < 0 returns 0.

Smooth profiles (sine) start and end with zero position offset, velocity and
acceleration, so a finite run ends exactly at its start pose. The step profile
is deliberately discontinuous: it exists to test sudden starts and stops.
"""

import math


def smootherstep(u):
    """Quintic 0 -> 1 blend with zero first and second derivatives at both ends."""
    u = min(max(u, 0.), 1.)
    return u**3 * (10. + u * (-15. + 6. * u))


def envelope(t, duration=math.inf, ramp=0.):
    """Symmetric amplitude envelope: ramp up over `ramp`, ramp down to 0 at `duration`.

    duration=inf has no ramp-down (continuous motion). ramp=0 switches instantly.
    Outside [0, duration] the envelope is 0.
    """
    if t < 0 or t > duration:
        return 0.
    up = smootherstep(t / ramp) if ramp > 0 else 1.
    if math.isinf(duration):
        return up
    down = smootherstep((duration - t) / ramp) if ramp > 0 else 1.
    return up * down


def sine_offset(t, amplitude, period, duration=math.inf, ramp=0.):
    """Enveloped sine with phase 0 at t = 0."""
    return envelope(t, duration, ramp) * amplitude * math.sin(2. * math.pi * t / period)


def soft_stop_scale(t, stop_at, ramp):
    """1 before `stop_at`, then a smootherstep ramp down to 0 over `ramp`."""
    if stop_at is None or t <= stop_at:
        return 1.
    return 1. - smootherstep((t - stop_at) / ramp) if ramp > 0 else 0.


def step_duration(hold, repeats):
    return 2. * hold * repeats


def step_offset(t, amplitude, hold, repeats):
    """0 -> +amplitude -> 0, `repeats` times, each level held for `hold` seconds.

    Ends at 0 after step_duration(hold, repeats).
    """
    if t < 0 or t >= step_duration(hold, repeats):
        return 0.
    return amplitude if int(t // hold) % 2 == 0 else 0.
