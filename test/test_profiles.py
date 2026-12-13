"""Test trajectory profiles: smooth ones start and end at rest, steps are exact."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from dual_crx_control.motion.profiles import (
    envelope, sine_offset, smootherstep, soft_stop_scale, step_duration, step_offset)

DT = 1e-4


def derivatives(fn, t):
    """Position, velocity and acceleration of fn at t by central differences."""
    q = [fn(t + k * DT) for k in (-1, 0, 1)]
    return q[1], (q[2] - q[0]) / (2 * DT), (q[2] - 2 * q[1] + q[0]) / DT**2


def test_smootherstep_endpoints():
    assert smootherstep(-1.) == smootherstep(0.) == 0.
    assert smootherstep(1.) == smootherstep(2.) == 1.
    assert smootherstep(.5) == pytest.approx(.5)


@pytest.mark.parametrize('amplitude,period,duration,ramp', [
    (math.radians(5), 1.2, 10., 1.), (math.radians(20), 4., 10., 1.), (math.radians(1), 4., 9.3, .5)])
def test_finite_sine_starts_and_ends_at_rest(amplitude, period, duration, ramp):
    def fn(t):
        return sine_offset(t, amplitude, period, duration, ramp)
    for t in (0., duration):
        q, v, a = derivatives(fn, t)
        assert abs(q) < 1e-12
        assert abs(v) < 1e-6
        assert abs(a) < 1e-3
    for t in (-1., duration + 1e-9, duration + 5.):
        assert fn(t) == 0.
    # Full amplitude between the ramps.
    t = period * math.ceil(ramp / period) + period / 4     # a crest after the ramp up
    assert t < duration - ramp
    assert fn(t) == pytest.approx(amplitude, rel=1e-9)


def test_sine_velocity_and_acceleration_are_continuous():
    amplitude, period, duration, ramp = math.radians(5), 1.2, 10., 1.
    t = np.arange(-.5, duration + .5, 1e-3)
    q = np.array([sine_offset(x, amplitude, period, duration, ramp) for x in t])
    v = np.gradient(q, 1e-3)
    a = np.gradient(v, 1e-3)
    peak_v, peak_a = 2 * math.pi / period * amplitude, (2 * math.pi / period) ** 2 * amplitude
    # No jumps: sample-to-sample changes stay far below the signal's own scale.
    assert np.abs(np.diff(v)).max() < .02 * peak_v
    assert np.abs(np.diff(a)).max() < .05 * peak_a


def test_continuous_sine_has_no_ramp_down():
    assert envelope(100., math.inf, 1.) == 1.
    assert sine_offset(100. + .3, 1., 1.2, math.inf, 1.) == pytest.approx(math.sin(2 * math.pi * 100.3 / 1.2))


def test_zero_ramp_switches_instantly():
    assert envelope(0., 5., 0.) == envelope(4.99, 5., 0.) == 1.
    assert envelope(5.01, 5., 0.) == 0.


def test_soft_stop_ramps_to_rest():
    stop, ramp = 3.7, 1.

    def fn(t):
        return sine_offset(t, 1., 1.2, math.inf, ramp) * soft_stop_scale(t, stop, ramp)
    q, v, a = derivatives(fn, stop + ramp + 1e-3)
    assert (q, v, a) == (0., 0., 0.)
    # Continuous at the stop request: scale and its first two derivatives are 1, 0, 0.
    s, ds, dds = derivatives(lambda t: soft_stop_scale(t, stop, ramp), stop)
    assert s == pytest.approx(1.) and abs(ds) < 1e-5 and abs(dds) < 1e-2
    assert soft_stop_scale(10., None, ramp) == 1.


def test_step_pattern_ends_at_zero():
    amplitude, hold, repeats = .1, 2., 3
    assert step_duration(hold, repeats) == 12.
    samples = [step_offset(t, amplitude, hold, repeats) for t in (-.1, 0., 1.9, 2., 3.9, 4., 8., 10., 11.9, 12., 20.)]
    assert samples == [0., .1, .1, 0., 0., .1, .1, 0., 0., 0., 0.]


def test_cartesian_sine_is_unchanged():
    pytest.importorskip('PyKDL')
    from dual_crx_control.motion.cartesian_controller import DualCartesianController

    def old(elapsed, p):  # formula before the shared envelope (2026-12-12)
        duration = p['cycles'] * p['period'] if p['cycles'] else math.inf
        blend = min(elapsed / p['ramp_time'], 1.) if p['ramp_time'] else 1.
        blend = blend**3 * (10. + blend * (-15. + 6. * blend))
        if p['cycles']:
            remaining = min(max((duration - elapsed) / p['ramp_time'], 0.), 1.)
            blend *= remaining**3 * (10. + remaining * (-15. + 6. * remaining))
        return p['amplitude'] * blend * math.sin(2. * math.pi * elapsed / p['period'])

    for settings in (dict(amplitude=.02, period=4., ramp_time=1., cycles=3),
                     dict(amplitude=.01, period=2., ramp_time=0., cycles=0),
                     dict(amplitude=.01, period=3., ramp_time=.7, cycles=0)):
        node = SimpleNamespace(settings=settings, axis=1)
        for t in np.linspace(0., 13., 1301):
            got = DualCartesianController.trajectory_offset(node, t)
            assert got[1] == pytest.approx(old(t, settings), abs=1e-15)
            assert got[0] == got[2] == 0.
