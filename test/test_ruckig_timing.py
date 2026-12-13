"""Current waypoint contract and meaningful checks on the measurement itself."""
from dataclasses import replace

import numpy as np
import pytest

from dual_crx_control.interpolation.ruckig import (
    RuckigInterpolation, MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, planning_limits)
from ruckig_timing import Case, DT, limits, schedule, simulate, summarize


@pytest.mark.parametrize('profile', ['head', 'worktree'])
@pytest.mark.parametrize('joint', [1, 4, 5])
@pytest.mark.parametrize('arms', ['left', 'right', 'both'])
def test_low_rate_waypoints_reproduce_hold_and_obey_limits(profile, joint, arms):
    result, trace = simulate(Case(joint=joint, arms=arms), limits(profile))
    assert np.isfinite(trace).all()
    assert result['native']['within_limits']
    for metrics in result['metrics'].values():
        assert metrics['mean_inter_target_hold_s'] > .025
        assert metrics['final_error_rad'] < 1e-10
        assert metrics['overshoot_rad'] < 1e-10
        assert all(t is not None and 0. < t < .1 for t in metrics['settle_duration_s'])


@pytest.mark.parametrize('timing', ['fixed', 'jitter', 'dropout', 'pause'])
@pytest.mark.parametrize('pattern', ['ramp', 'alternating', 'sine'])
def test_retarget_and_dropout_remain_finite_bounded_and_eventually_rest(timing, pattern):
    result, trace = simulate(Case(timing=timing, pattern=pattern), limits('worktree'))
    assert np.isfinite(trace).all()
    assert result['native']['within_limits']
    for m in result['metrics'].values():
        assert m['final_error_rad'] < 1e-10
        assert m['targets'][-1]['hold_s'] > .5
    np.testing.assert_allclose(trace[-100:, 3:], 0., atol=1e-10)


def test_wrapper_one_shot_holds_and_does_not_reset_to_feedback():
    wrapper = RuckigInterpolation(DT)
    initial = {'left': np.zeros(6), 'right': np.full(6, np.pi)}
    velocity = {s: np.zeros(6) for s in initial}
    target = {s: q+1e-4 for s, q in initial.items()}
    wrapper.target(target, initial, velocity)
    for _ in range(10):
        wrapper.step()
    before = wrapper.step()
    wrapper.target(target, {s: np.full(6, 99.) for s in initial}, velocity)
    after = wrapper.step()
    for side in initial:
        assert np.max(abs(after[side]-before[side])) < 1e-4
    for _ in range(500):
        output = wrapper.step()
    for _ in range(100):
        output = wrapper.step()
        for side in initial:
            np.testing.assert_allclose(output[side], target[side], atol=1e-12, rtol=0)


def test_stream_mode_preserves_motion_between_reference_samples_and_times_out_to_hold():
    period = .1
    generator = RuckigInterpolation(
        DT, mode='stream', input_period=period, target_timeout=2.5 * period)
    initial = {'left': np.zeros(6)}
    velocity = {'left': np.zeros(6)}
    samples = []
    for tick in range(500):
        timestamp = tick * DT
        if tick % 50 == 0 and tick < 350:
            target = np.zeros(6)
            target[0] = (tick // 50 + 1) * 1e-4
            generator.target({'left': target}, initial, velocity, timestamp=timestamp)
        samples.append(generator.step(timestamp=timestamp)['left'][0])
        assert np.isfinite(samples[-1])
        assert np.all(np.abs(generator.velocity['left']) <= np.array(MAX_VELOCITY) + 1e-9)
        assert np.all(np.abs(generator.acceleration['left']) <= np.array(MAX_ACCELERATION) + 1e-8)
    differences = np.diff(samples) / DT
    # The first waypoint starts from rest. Subsequent 100 ms stream windows
    # remain active instead of repeating a rest-to-rest plateau.
    assert all(np.count_nonzero(np.abs(differences[start:start+50]) < 1e-8) == 0
               for start in (50, 100, 150, 200, 250, 300))
    np.testing.assert_allclose(samples[-1], 7e-4, atol=1e-10)
    assert np.count_nonzero(np.abs(differences[350:]) < 1e-8) > 30


@pytest.mark.parametrize('rate', [50., 100.])
def test_stream_mode_tracks_a_sine_despite_arrival_jitter(rate):
    """Targets published on a fixed timer arrive 0-2 ms late (500 Hz executor).

    Dividing by raw arrival times gave ~3.5 deg deviation and 46 deg/s peaks for
    this 26 deg/s sine at 100 Hz (hardware: 200 ms lag); whole input periods do not.
    """
    rng = np.random.default_rng(0)
    amplitude, period = np.radians(5), 1.2
    published = np.arange(int(3.6 * rate)) / rate
    arrival = np.maximum.accumulate(published + rng.uniform(0, .002, published.size))
    reference = amplitude * np.sin(2 * np.pi * published / period) * np.clip(published / .6, 0, 1)
    generator = RuckigInterpolation(DT, mode='stream', input_period=1 / rate, target_timeout=2 / rate)
    zero = {'left': np.zeros(6)}
    times, samples, k = [], [], 0
    for tick in range(1, int(published[-1] / DT)):
        now = tick * DT
        while k < published.size and arrival[k] <= now:
            target = np.zeros(6)
            target[0] = reference[k]
            generator.target({'left': target}, zero, zero, timestamp=arrival[k])
            k += 1
        times.append(now)
        samples.append(generator.step(timestamp=now)['left'][0])
    times, samples = np.array(times), np.array(samples)
    steady = times > 1.
    lag = min(np.arange(0, .2, .002), key=lambda d: np.mean(
        (np.interp(times[steady] - d, published, reference) - samples[steady]) ** 2))
    deviation = samples[steady] - np.interp(times[steady] - lag, published, reference)
    speed = np.abs(np.gradient(samples, times))[steady]
    assert lag < .08
    assert np.degrees(np.abs(deviation).max()) < .6
    assert speed.max() < 1.15 * amplitude * 2 * np.pi / period


def test_stream_mode_rejects_invalid_configuration_and_timestamp():
    with pytest.raises(ValueError):
        RuckigInterpolation(DT, mode='stream')
    with pytest.raises(ValueError):
        RuckigInterpolation(DT, mode='invalid', input_period=.1)
    generator = RuckigInterpolation(DT, mode='stream', input_period=.1)
    with pytest.raises(ValueError):
        generator.target({'left': np.zeros(6)}, {'left': np.zeros(6)},
                         {'left': np.zeros(6)}, timestamp=float('nan'))


def test_measurement_separates_first_crossing_from_settle_and_final_hold():
    t = np.arange(11)*.1
    q = np.array([0., .5, 1., 1.2, 1., 1., 1., 1.5, 2., 2., 2.])
    metrics = summarize(t, q, [(0, 0., 1.), (1, .6, 2.)])
    first = metrics['targets'][0]
    assert first['first_arrival_s'] == pytest.approx(.2)
    assert first['settle_s'] == pytest.approx(.5)
    assert first['overshoot_rad'] == pytest.approx(.2)
    assert metrics['mean_inter_target_hold_s'] == pytest.approx(.1)
    assert metrics['peak_velocity_estimate'] == pytest.approx(5.)


def test_crossing_superseded_target_does_not_count_as_settle():
    metrics = summarize(np.arange(8)*.1, np.arange(8)*.1, [(0, 0., .2), (1, .4, .7)])
    assert metrics['targets'][0]['first_arrival_s'] == pytest.approx(.2)
    assert metrics['targets'][0]['settle_s'] is None
    assert metrics['mean_inter_target_hold_s'] == 0.


def test_deterministic_schedule_accounts_for_intentional_loss_and_pause():
    case = Case()
    events = schedule(case)
    assert events == schedule(case)
    assert len(schedule(replace(case, timing='dropout'))) == len(events)-1
    jitter = np.diff([t for _, t, _ in schedule(replace(case, timing='jitter'))])
    assert set(np.round(jitter, 2)) == {.09, .11}
    pause = np.diff([t for _, t, _ in schedule(replace(case, timing='pause'))])
    assert max(pause) == pytest.approx(.6)


@pytest.mark.parametrize('method', ['linear', 'cubic'])
def test_comparison_methods_finish_and_hold(method):
    result, _ = simulate(Case(method=method), limits('worktree'))
    for metrics in result['metrics'].values():
        assert metrics['final_error_rad'] < 1e-10
        assert metrics['mean_inter_target_hold_s'] < .005


def _arrival(planner, q, retarget_every=None, horizon=2.):
    """Seconds until the left arm rests at q after targeting it at t=0 (optionally re-sent)."""
    zero = {'left': np.zeros(6)}
    planner.target({'left': q}, zero, zero)
    t = 0.
    while t < horizon:
        t += DT
        if retarget_every and abs(t / retarget_every - round(t / retarget_every)) < 1e-9:
            planner.target({'left': q}, zero, zero)
        position = planner.step()['left']
        if planner.finished() and np.allclose(position, q, atol=1e-12):
            return t
    raise AssertionError('did not arrive')


@pytest.mark.parametrize('mode', ['waypoint', 'stream'])
def test_minimum_duration_keeps_small_moves_from_arriving_early(mode):
    q = np.zeros(6); q[0] = 1e-6  # Ruckig alone would arrive in a few ms
    kwargs = dict(mode=mode, input_period=.02) if mode == 'stream' else dict(mode=mode)
    assert _arrival(RuckigInterpolation(DT, **kwargs), q) < .012
    arrival = _arrival(RuckigInterpolation(DT, minimum_duration=.02, **kwargs), q)
    assert .02 - 1e-9 <= arrival <= .02 + 2 * DT


def test_minimum_duration_does_not_slow_moves_the_limits_already_make_longer():
    q = np.zeros(6); q[0] = .2
    assert _arrival(RuckigInterpolation(DT, minimum_duration=.02), q) == pytest.approx(
        _arrival(RuckigInterpolation(DT), q), abs=1e-9)


def test_resending_the_same_target_does_not_restart_the_minimum_duration():
    q = np.zeros(6); q[0] = 1e-6
    once = _arrival(RuckigInterpolation(DT, minimum_duration=.05), q)
    resent = _arrival(RuckigInterpolation(DT, minimum_duration=.05), q, retarget_every=.01)
    assert resent == pytest.approx(once, abs=1e-9)


def test_stop_and_stream_timeout_ignore_the_minimum_duration():
    zero = {'left': np.zeros(6)}
    q = np.zeros(6); q[0] = 1e-3
    planner = RuckigInterpolation(DT, minimum_duration=1.)
    planner.target({'left': q}, zero, zero)
    for _ in range(10):
        planner.step()
    planner.stop()
    steps = 0
    while not planner.finished():
        planner.step(); steps += 1
        assert steps * DT < .2, 'stop must not wait for the minimum duration'

    stream = RuckigInterpolation(DT, mode='stream', input_period=.01, target_timeout=.02,
                                 minimum_duration=1.)
    t = 0.
    for k in range(3):
        q = np.zeros(6); q[0] = 1e-3 * k
        stream.target({'left': q}, zero, zero, timestamp=t)
        for _ in range(5):
            t += DT; stream.step(timestamp=t)
    start = t
    while not stream.finished():
        t += DT; stream.step(timestamp=t)
        assert t - start < .3, 'the timeout hold must not wait for the minimum duration'


def test_limits_argument_lowers_the_acceleration_bound():
    limits = planning_limits(.5, .5)
    planner = RuckigInterpolation(DT, limits=limits)
    zero = {'left': np.zeros(6)}
    q = np.zeros(6); q[0] = .5
    planner.target({'left': q}, zero, zero)
    peak = 0.
    while True:
        planner.step()
        peak = max(peak, abs(planner.acceleration['left'][0]))
        if planner.finished():
            break
    assert .99 * limits[1][0] < peak <= limits[1][0] + 1e-9
    assert peak < MAX_ACCELERATION[0]


def test_split_limits_bound_acceleration_and_jerk_separately():
    limits = planning_limits(acceleration_fraction=1 / 3, jerk_fraction=.8)
    planner = RuckigInterpolation(DT, limits=limits)
    zero = {'left': np.zeros(6)}
    q = np.zeros(6); q[0] = .5
    planner.target({'left': q}, zero, zero)
    peak_a = peak_j = 0.
    previous = 0.
    while True:
        planner.step()
        a = planner.acceleration['left'][0]
        peak_a = max(peak_a, abs(a)); peak_j = max(peak_j, abs(a - previous) / DT)
        previous = a
        if planner.finished():
            break
    # Each derivative reaches its own bound and stays below the default (full) limits.
    assert .99 * limits[1][0] < peak_a <= limits[1][0] + 1e-9 < MAX_ACCELERATION[0]
    assert .99 * limits[2][0] < peak_j <= limits[2][0] * (1 + 1e-6)
    assert peak_j < MAX_JERK[0]


@pytest.mark.parametrize('mode', ['waypoint', 'stream'])
def test_resting_output_equals_the_target_exactly(mode):
    # Arbitrary start/target bits: planning relative to the start pose and rounding
    # the displacement to 1e-12 leaves the raw output off by ~1e-13..1e-12 rad.
    rng = np.random.default_rng(1)
    start = rng.uniform(-3, 3, 6)
    zero = {'left': start}
    q = start + rng.uniform(-.02, .02, 6)
    kwargs = dict(mode=mode, input_period=.01, minimum_duration=.01) if mode == 'stream' else dict(mode=mode)
    planner = RuckigInterpolation(DT, **kwargs)
    planner.target({'left': q}, zero, {'left': np.zeros(6)}, timestamp=0.)
    t = 0.
    while not planner.finished():
        t += DT
        out = planner.step(timestamp=t)['left']
    out = planner.step(timestamp=t + DT)['left']
    assert np.array_equal(out, q)


def _stream_sine_lag(send_velocity, rate=100, jerk_fraction=1.):
    """Lag [s] and peak deviation [rad] of the stream-mode output behind a 5 deg / 1.2 s sine."""
    from dual_crx_control.interpolation.ruckig import planning_limits
    amplitude, period = np.radians(5), 1.2
    w = 2 * np.pi / period
    published = np.arange(int(3.6 * rate)) / rate
    ramp = np.clip(published / .6, 0, 1)
    reference = amplitude * np.sin(w * published) * ramp
    speed = amplitude * (w * np.cos(w * published) * ramp + np.sin(w * published) * (published < .6) / .6)
    generator = RuckigInterpolation(DT, mode='stream', input_period=1 / rate, target_timeout=2 / rate,
                                    limits=planning_limits(jerk_fraction=jerk_fraction))
    zero = {'left': np.zeros(6)}
    times, samples, k = [], [], 0
    for tick in range(1, int(published[-1] / DT)):
        now = tick * DT
        while k < published.size and published[k] <= now:
            target, velocity = np.zeros(6), np.zeros(6)
            target[0], velocity[0] = reference[k], speed[k]
            generator.target({'left': target}, zero, zero, timestamp=published[k],
                             target_velocities={'left': velocity} if send_velocity else None)
            k += 1
        times.append(now)
        samples.append(generator.step(timestamp=now)['left'][0])
    times, samples = np.array(times), np.array(samples)
    steady = times > 1.
    lag = min(np.arange(0, .2, .001), key=lambda d: np.mean(
        (np.interp(times[steady] - d, published, reference) - samples[steady]) ** 2))
    deviation = samples[steady] - np.interp(times[steady] - lag, published, reference)
    return lag, np.abs(deviation).max()


def test_stream_mode_uses_given_target_velocities():
    # Full jerk: the exact velocity removes the half-period lag of the difference estimate.
    estimated, given = _stream_sine_lag(False), _stream_sine_lag(True)
    assert given[0] < estimated[0] and given[0] < .02 and np.degrees(given[1]) < .15
    # Jerk 1/3: the zero target acceleration at every target dominates; both are ~50 ms.
    estimated, given = _stream_sine_lag(False, jerk_fraction=1 / 3), _stream_sine_lag(True, jerk_fraction=1 / 3)
    assert abs(given[0] - estimated[0]) < .005 and given[0] < .06


def test_waypoint_mode_ignores_target_velocities_and_bad_velocities_are_rejected():
    zero = {'left': np.zeros(6)}
    target = np.zeros(6)
    target[0] = .01
    runs = []
    for velocities in (None, {'left': np.full(6, .5)}):
        generator = RuckigInterpolation(DT, mode='waypoint')
        generator.target({'left': target}, zero, zero, timestamp=0., target_velocities=velocities)
        runs.append([generator.step(timestamp=i * DT)['left'][0] for i in range(1, 50)])
    assert runs[0] == runs[1]
    generator = RuckigInterpolation(DT, mode='stream', input_period=.01)
    with pytest.raises(ValueError):
        generator.target({'left': target}, zero, zero, timestamp=0., target_velocities={'left': np.full(6, np.nan)})


def test_target_message_velocities_are_optional_and_validated():
    from sensor_msgs.msg import JointState
    from dual_crx_control.interpolation.node import joint_target_velocities, joint_targets
    from dual_crx_control.robot.joint_config import JOINT_NAMES
    names = JOINT_NAMES['left']
    message = JointState(name=names, position=[0.] * 6)
    assert joint_target_velocities(message) is None
    message.velocity = [.1, 0., 0., 0., 0., -.2]
    assert set(joint_targets(message)) == {'left'}
    assert joint_target_velocities(message)['left'].tolist() == [.1, 0., 0., 0., 0., -.2]
    for bad in ([.1] * 5, [float('nan')] * 6):
        message.velocity = bad
        with pytest.raises(ValueError):
            joint_target_velocities(message)
