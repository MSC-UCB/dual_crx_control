"""Ruckig target-state contract (q, optional v and a) and checks on the measurement itself."""
from dataclasses import replace

import numpy as np
import pytest

from dual_crx_control.interpolation.ruckig import (
    RuckigInterpolation, MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK, feasible_target_state, planning_limits)
from dual_crx_control.motion.profiles import sine_offset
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


def test_minimum_duration_keeps_small_moves_from_arriving_early():
    q = np.zeros(6); q[0] = 1e-6  # Ruckig alone would arrive in a few ms
    assert _arrival(RuckigInterpolation(DT), q) < .012
    arrival = _arrival(RuckigInterpolation(DT, minimum_duration=.02), q)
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


def test_resting_output_equals_the_target_exactly():
    # Arbitrary start/target bits: planning relative to the start pose and rounding
    # the displacement to 1e-12 leaves the raw output off by ~1e-13..1e-12 rad.
    rng = np.random.default_rng(1)
    start = rng.uniform(-3, 3, 6)
    zero = {'left': start}
    q = start + rng.uniform(-.02, .02, 6)
    planner = RuckigInterpolation(DT, minimum_duration=.01)
    planner.target({'left': q}, zero, {'left': np.zeros(6)}, timestamp=0.)
    t = 0.
    while not planner.finished():
        t += DT
        out = planner.step(timestamp=t)['left']
    out = planner.step(timestamp=t + DT)['left']
    assert np.array_equal(out, q)


# ----- targets in motion (velocity / acceleration given) ---------------------

def _left(x):
    return {'left': np.asarray(x, dtype=float)}


def _joint1(value):
    x = np.zeros(6)
    x[0] = value
    return x


def _sine_tracking(order, rate, jerk_fraction=1 / 3, jitter=0., amplitude_deg=5., period=1.2):
    """(lag [s], peak deviation [rad] after removing the lag) of J1 behind an enveloped sine.

    order 0 sends positions, 1 adds the exact velocity, 2 the exact acceleration.
    Targets are published every 1/rate s and arrive up to `jitter` s late.
    """
    duration, ramp = 4., 1.
    f = lambda t: sine_offset(t, np.radians(amplitude_deg), period, duration, ramp)
    published = np.arange(int(duration * rate)) / rate
    arrival = np.maximum.accumulate(published + np.random.default_rng(0).uniform(0, jitter, published.size))
    planner = RuckigInterpolation(DT, target_timeout=2 / rate, minimum_duration=1 / rate,
                                  limits=planning_limits(jerk_fraction=jerk_fraction))
    zero = _left(np.zeros(6))
    times, samples, k = [], [], 0
    for tick in range(1, int(duration / DT)):
        now = tick * DT
        while k < published.size and arrival[k] <= now:
            t = published[k]
            v = (f(t + 1e-5) - f(t - 1e-5)) / 2e-5
            a = (f(t + 1e-4) - 2 * f(t) + f(t - 1e-4)) / 1e-8
            planner.target(_left(_joint1(f(t))), zero, zero, timestamp=arrival[k],
                           target_velocities=_left(_joint1(v)) if order >= 1 else None,
                           target_accelerations=_left(_joint1(a)) if order >= 2 else None)
            k += 1
        times.append(now)
        samples.append(planner.step(timestamp=now)['left'][0])
    times, samples = np.array(times), np.array(samples)
    reference = np.array([f(t) for t in times])
    lag = min(np.arange(0, .2, .001), key=lambda d: np.mean(
        (np.array([f(t - d) for t in times]) - samples) ** 2))
    deviation = samples - np.array([f(t - lag) for t in times])
    assert np.isfinite(reference).all()
    return lag, np.abs(deviation).max()


@pytest.mark.parametrize('rate', [50., 100.])
@pytest.mark.parametrize('jerk_fraction', [1., 1 / 3])
def test_each_given_derivative_reduces_sine_lag(rate, jerk_fraction):
    """With q+v+a of a smooth profile the reference replays it one input period late.

    Positions only stop at every target. With velocities the reference joins each target's
    straight-line trajectory on time, so the lag is gone but the zero target acceleration
    leaves a deviation; with accelerations as well the replay is exact.
    """
    (lag0, _), (lag1, deviation1), (lag2, deviation2) = (
        _sine_tracking(order, rate, jerk_fraction) for order in (0, 1, 2))
    assert lag2 == pytest.approx(1 / rate, abs=1e-3)
    assert lag1 <= 1 / rate + 1e-3 < lag0
    assert np.degrees(deviation2) < .001 and deviation2 < deviation1
    # Arrival jitter (no send stamps) shifts each target's time base by up to 2 ms.
    full_lag, full_deviation = _sine_tracking(2, rate, jerk_fraction, jitter=.002)
    assert full_lag <= 1 / rate + .002
    assert np.degrees(full_deviation) < .05


def test_targets_in_motion_pass_through_then_brake_without_returning():
    rate, speed = 50., .05
    planner = RuckigInterpolation(DT, target_timeout=2 / rate, minimum_duration=1 / rate)
    zero = _left(np.zeros(6))
    t, last, samples = 0., None, []
    for k in range(25):
        last = _joint1(speed * k / rate)
        planner.target(_left(last), zero, zero, timestamp=k / rate, target_velocities=_left(_joint1(speed)))
        for _ in range(int(round(1 / rate / DT))):
            t += DT
            samples.append((planner.step(timestamp=t)['left'][0], planner.velocity['left'][0]))
    streaming = np.array(samples)
    # The first target asks for speed at the start pose (a jump from rest); once that has
    # settled the reference moves at the target speed and never stops between targets.
    assert np.all(streaming[len(streaming) // 2:, 1] > .9 * speed)
    np.testing.assert_allclose(streaming[-len(streaming) // 4:, 1], speed, atol=1e-9)
    lower, upper = planner.stopping_envelope(last, _joint1(speed), np.zeros(6))
    braking = []
    while not planner.finished():
        t += DT
        braking.append((planner.step(timestamp=t)['left'][0], planner.velocity['left'][0]))
        assert t < 5.
    braking = np.array(braking)
    assert np.all(braking[:, 1] >= -1e-12), 'the brake must not reverse'
    assert np.all(np.diff(braking[braking[:, 1] < .99 * speed, 1]) <= 1e-12)
    assert braking[-1, 0] > last[0], 'the brake must not return to the last target'
    assert braking[:, 0].max() <= upper[0] + 1e-9


def test_stop_brakes_from_motion_without_reversing_and_ignores_the_minimum_duration():
    zero = _left(np.zeros(6))
    planner = RuckigInterpolation(DT, minimum_duration=1.)
    planner.target(_left(_joint1(.5)), zero, zero)
    for _ in range(300):
        planner.step()
    assert planner.velocity['left'][0] > .05
    stopped_at = planner.positions['left'][0]
    planner.stop()
    v, steps = [], 0
    while not planner.finished():
        planner.step(); steps += 1
        v.append(planner.velocity['left'][0])
        assert steps * DT < .5, 'stop must not wait for the minimum duration'
    assert min(v) >= -1e-12 and planner.positions['left'][0] > stopped_at


def test_brake_on_timeout_ignores_the_minimum_duration():
    zero = _left(np.zeros(6))
    planner = RuckigInterpolation(DT, target_timeout=.02, minimum_duration=1.)
    t = 0.
    for k in range(3):
        planner.target(_left(_joint1(1e-3 * k)), zero, zero, timestamp=t, target_velocities=_left(_joint1(.1)))
        for _ in range(5):
            t += DT; planner.step(timestamp=t)
    start = t
    while not planner.finished():
        t += DT; planner.step(timestamp=t)
        assert t - start < .3, 'the timeout brake must not wait for the minimum duration'


def test_zero_derivatives_plan_like_positions_only_and_need_no_timeout():
    zero = _left(np.zeros(6))
    runs = []
    for derivatives in ({}, {'target_velocities': zero, 'target_accelerations': zero}):
        planner = RuckigInterpolation(DT)
        planner.target(_left(_joint1(.01)), zero, zero, timestamp=0., **derivatives)
        runs.append([planner.step(timestamp=i * DT)['left'][0] for i in range(1, 50)])
    assert runs[0] == runs[1]


def test_invalid_target_states_are_rejected_without_planning():
    zero = _left(np.zeros(6))
    q = _left(_joint1(.01))
    planner = RuckigInterpolation(DT, target_timeout=.04)
    for kwargs in (dict(target_accelerations=zero),                          # a without v
                   dict(target_velocities=_left(np.full(6, np.nan))),
                   dict(target_velocities=_left(np.zeros(5))),
                   dict(target_velocities={'right': np.zeros(6)}),            # misses the targeted arm
                   dict(timestamp=float('nan'))):
        with pytest.raises(ValueError):
            planner.target(q, zero, zero, **kwargs)
    assert not planner.active
    with pytest.raises(ValueError, match='timeout'):
        RuckigInterpolation(DT).target(q, zero, zero, target_velocities=_left(_joint1(.1)))


@pytest.mark.parametrize('jerk_fraction', [1., 1 / 3])
def test_projected_target_states_are_accepted_by_ruckig(jerk_fraction):
    limits = planning_limits(jerk_fraction=jerk_fraction)
    vmax, amax, jmax = (np.asarray(x) for x in limits)
    rng = np.random.default_rng(2)
    planner = RuckigInterpolation(DT, target_timeout=.04, limits=limits)
    zero = _left(np.zeros(6))
    for _ in range(200):
        v_given = rng.uniform(-1.5, 1.5, 6) * vmax
        a_given = rng.uniform(-1.5, 1.5, 6) * amax
        v, a = feasible_target_state(v_given, a_given, *limits)
        # Leaving or arriving, a reaches zero without exceeding the velocity limit.
        assert np.all(np.abs(v) + a**2 / (2 * jmax) <= vmax)
        assert np.all(np.abs(a) <= amax) and np.all(np.abs(a) <= np.abs(a_given))
        keep = np.abs(v_given) < vmax * (1 - 1e-6)
        np.testing.assert_array_equal(v[keep], v_given[keep])           # velocity is kept when valid
        prepared = planner.target(_left(rng.uniform(-.1, .1, 6)), zero, zero, timestamp=0.,
                                  target_velocities=_left(v_given), target_accelerations=_left(a_given))
        assert prepared['left'][3], 'out-of-range states are reported'
        for _ in range(3):
            assert np.isfinite(planner.step(timestamp=0.)['left']).all()


def test_feasible_states_pass_unchanged():
    limits = planning_limits()
    v = np.array([.1, -.2, .3, 0., .5, -.5])
    a = np.array([1., -1., 0., 2., -2., .5])
    v_out, a_out = feasible_target_state(v, a, *limits)
    np.testing.assert_array_equal(v_out, v)
    np.testing.assert_array_equal(a_out, a)
    prepared = RuckigInterpolation(DT).prepare(_left(np.zeros(6)), _left(v), _left(a))
    assert prepared['left'][3] == []


def test_target_message_is_one_trajectory_point_with_optional_derivatives():
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from dual_crx_control.interpolation.node import joint_target_state
    from dual_crx_control.robot.joint_config import JOINT_NAMES

    def message(**point):
        return JointTrajectory(joint_names=JOINT_NAMES['left'], points=[JointTrajectoryPoint(**point)])

    q = [0.] * 6
    positions, velocities, accelerations = joint_target_state(message(positions=q))
    assert set(positions) == {'left'} and velocities is None and accelerations is None
    _, velocities, accelerations = joint_target_state(message(positions=q, velocities=[.1, 0., 0., 0., 0., -.2]))
    assert velocities['left'].tolist() == [.1, 0., 0., 0., 0., -.2] and accelerations is None
    _, _, accelerations = joint_target_state(message(positions=q, velocities=q, accelerations=[1.] * 6))
    assert accelerations['left'].tolist() == [1.] * 6
    for bad in (message(positions=q, accelerations=q),                 # a without v
                message(positions=q, velocities=[.1] * 5),
                message(positions=q, velocities=[float('nan')] * 6),
                message(positions=q, effort=q),
                message(positions=[0.] * 5),
                JointTrajectory(joint_names=JOINT_NAMES['left'],
                                points=[JointTrajectoryPoint(positions=q)] * 2),
                JointTrajectory(joint_names=JOINT_NAMES['left'])):
        with pytest.raises(ValueError):
            joint_target_state(bad)


def _jittered_sine_acceleration(use_stamps, latency_max, tick_phase=.0007, rate=100.):
    """Peak / RMS commanded acceleration [rad/s²] for a q+v+a sine whose targets are sent on a
    slightly irregular timer and arrive with random latency, planned on a 2 ms tick grid."""
    rng = np.random.default_rng(3)
    period = 1 / rate
    sent = np.cumsum(np.full(400, period) + rng.uniform(-.0005, .0005, 400))
    arrival = np.maximum.accumulate(sent + rng.uniform(0, latency_max, sent.size))
    f = lambda t: sine_offset(t, np.radians(5), 4., 4., 1.)
    planner = RuckigInterpolation(DT, target_timeout=3 * period, minimum_duration=period)
    zero = _left(np.zeros(6))
    out, k, tick = [], 0, sent[0] + tick_phase
    while tick < arrival[-1] + .1:
        while k < sent.size and arrival[k] <= tick:
            s = sent[k] - sent[0]
            v = (f(s + 1e-5) - f(s - 1e-5)) / 2e-5
            a = (f(s + 1e-4) - 2 * f(s) + f(s - 1e-4)) / 1e-8
            planner.target(_left(_joint1(f(s))), zero, zero, timestamp=tick,
                           target_velocities=_left(_joint1(v)), target_accelerations=_left(_joint1(a)),
                           due=sent[k] + period + .004 if use_stamps else None)
            k += 1
        if planner.active:
            out.append(planner.step(timestamp=tick)['left'][0])
        tick += DT
    acceleration = np.diff(out, 2) / DT**2
    return np.abs(acceleration).max(), np.sqrt(np.mean(acceleration**2))


def test_send_time_due_removes_the_arrival_jitter_ripple():
    """Hardware 2026-12-13: q+v+a targets timed from their arrival reached 148 deg/s² on a
    sine whose own acceleration peaks near 40 deg/s²; timed from the send time they do not.

    This profile peaks at 36 deg/s². Timed from the send time the reference replays it
    (micro-corrections of ~1e-6 rad, shaped by full-jerk pulses, keep the command near 60)
    whatever the latency; timed from the arrival, sub-millisecond send jitter alone shifts
    each target's time base and gives more than twice that.
    """
    for latency in (0., .002, .004):
        arrival_peak, _ = _jittered_sine_acceleration(False, latency)
        stamped_peak, _ = _jittered_sine_acceleration(True, latency)
        assert stamped_peak < np.radians(70)
        assert arrival_peak > 2 * stamped_peak


def test_multi_joint_velocity_stream_is_not_stretched():
    """q+v sines on several joints with different phases track one period late.

    One time-synchronized plan per target would have to give every joint the same duration,
    and for targets in motion some joints then fall into a gap of feasible durations and are
    stretched to ~0.2 s. Joined per joint, every joint replays its own sine.
    """
    rate, period = 100., 1.2
    planner = RuckigInterpolation(DT, target_timeout=3 / rate, minimum_duration=1 / rate)
    zero = _left(np.zeros(6))
    amplitude = np.radians([5., 3., 4., 6., 2., 5.])
    phase = np.array([0., .7, 1.9, 2.8, 4., 5.1])
    w = 2 * np.pi / period
    f = lambda t: amplitude * (np.sin(w * t + phase) - np.sin(phase)) * min(1., t)
    df = lambda t: (f(t + 1e-6) - f(t - 1e-6)) / 2e-6
    out, k = [], 0
    for tick in range(1, int(3 / DT)):
        now = tick * DT
        if k / rate <= now:
            planner.target(_left(f(k / rate)), zero, zero, timestamp=k / rate,
                           target_velocities=_left(df(k / rate)))
            k += 1
        out.append((now, planner.step(timestamp=now)['left']))
    deviation = max(np.abs(q - f(t - 1 / rate)).max() for t, q in out if t > 1.5)
    assert np.degrees(deviation) < .05


def test_target_in_motion_does_not_restretch_the_other_arm():
    """The shared minimum duration only applies to targets at rest: streaming the right arm
    does not keep re-planning the left arm's move, which would then never arrive."""
    planner = RuckigInterpolation(DT, target_timeout=.03, minimum_duration=.01)
    zero = np.zeros(6)
    goal = _joint1(.02)
    planner.target({'left': goal}, {'left': zero}, {'left': zero}, timestamp=0.)
    t, k = 0., 0
    while t < .5:
        if k * .01 <= t:
            q = _joint1(.1 * k * .01)
            planner.target({'right': q}, {'right': zero}, {'right': zero}, timestamp=k * .01,
                           target_velocities={'right': _joint1(.1)})
            k += 1
        t += DT
        out = planner.step(timestamp=t)
    np.testing.assert_array_equal(out['left'], goal)
    assert not np.any(planner.velocity['left'])


def test_due_time_sets_the_arrival_and_a_past_due_time_plans_at_once():
    zero = _left(np.zeros(6))
    q = _joint1(1e-6)
    planner = RuckigInterpolation(DT, minimum_duration=.01)
    planner.target(_left(q), zero, zero, timestamp=0., due=.03)
    t = 0.
    while True:
        t += DT
        out = planner.step(timestamp=t)['left']
        if planner.finished() and np.allclose(out, q, atol=1e-12):
            break
    assert t == pytest.approx(.03, abs=DT + 1e-9)
    late = RuckigInterpolation(DT, minimum_duration=.01)
    late.target(_left(q), zero, zero, timestamp=1., due=.5)          # already past
    for k in range(1, 10):
        out = late.step(timestamp=1. + k * DT)['left']
    np.testing.assert_allclose(out, q, atol=1e-12)
    with pytest.raises(ValueError):
        late.target(_left(q), zero, zero, timestamp=1., due=float('nan'))


# ----- the reference follows the tick clock (issue #10) ------------------------

def _stamped_sine_deviation(amplitude_deg, period, ticks, rate=100., window=(2.6, 3.6), duration=4.):
    """Max |command - target sine one input period + 4 ms late| [deg] within `window`.

    Stamped q+v+a targets of J1 (sent every 1/rate s, arriving 0.3 ms later, due at
    stamp + 1/rate + 4 ms like the node) are planned at the given tick times.
    """
    f = lambda t: sine_offset(t, np.radians(amplitude_deg), period, duration, 1.)
    planner = RuckigInterpolation(DT, target_timeout=3 / rate, minimum_duration=1 / rate,
                                  limits=planning_limits())
    zero = _left(np.zeros(6))
    sent = np.arange(int(duration * rate)) / rate + .0003
    k, deviation = 0, 0.
    for tick in ticks:
        while k < sent.size and sent[k] + .0003 <= tick:
            s = sent[k]
            v = (f(s + 1e-5) - f(s - 1e-5)) / 2e-5
            a = (f(s + 1e-4) - 2 * f(s) + f(s - 1e-4)) / 1e-8
            planner.target(_left(_joint1(f(s))), zero, zero, timestamp=tick, target_velocities=_left(_joint1(v)),
                           target_accelerations=_left(_joint1(a)), due=s + 1 / rate + .004)
            k += 1
        q = planner.step(timestamp=tick)['left'][0]
        if window[0] < tick < window[1]:
            deviation = max(deviation, abs(q - f(tick - 1 / rate - .004)))
    return np.degrees(deviation)


def _jerk_use(amplitude_deg, period):
    return np.radians(amplitude_deg) * (2 * np.pi / period) ** 3 / planning_limits()[2][0]


@pytest.mark.parametrize('frequency, amplitude_deg', [(6, .0553), (6, .0583), (6, .07), (8, .0246)])
def test_a_stalled_tick_does_not_leave_the_reference_behind(frequency, amplitude_deg):
    """Hardware 2026-12-13 (#10): one 10.8 ms gap between ticks, at 0.76-0.96 of the jerk limit,
    left the reference ~9 ms behind; joining back along the targets' constant-acceleration
    extrapolation then locked into a 1.6x overshoot. The reference now catches up the gap."""
    assert .75 < _jerk_use(amplitude_deg, 1 / frequency) < 1.
    ticks = np.arange(DT, 4., DT)
    ticks = ticks[(ticks < 2.) | (ticks >= 2.0108)]
    assert _stamped_sine_deviation(amplitude_deg, 1 / frequency, ticks) < 1e-3


def test_tick_jitter_and_skipped_ticks_keep_the_reference_on_time():
    """Ticks 0-0.8 ms late and 2 % of them skipped: the reference stays on the wall clock
    (the remaining deviation is the sample time itself, speed x up to 1 ms)."""
    rng = np.random.default_rng(0)
    ticks = np.arange(DT, 4., DT) + rng.uniform(0, .0008, int(round(4. / DT)) - 1)
    ticks = ticks[rng.uniform(size=ticks.size) > .02]
    assert _jerk_use(.07, 1 / 6) > .95
    assert _stamped_sine_deviation(.07, 1 / 6, ticks) < .01
    # 20 deg / 1.2 s: only its steady part (its 1 s envelope needs more than the jerk limit).
    assert _stamped_sine_deviation(20., 1.2, ticks, window=(2.5, 3.)) < .1


def test_catch_up_is_limited_and_an_early_tick_repeats_the_output():
    zero = _left(np.zeros(6))
    speed = .2
    planner = RuckigInterpolation(DT, target_timeout=.1, minimum_duration=.01)
    t = 0.
    for k in range(200):  # 50 Hz ramp at constant speed
        if k % 10 == 0:
            planner.target(_left(_joint1(speed * t)), zero, zero, timestamp=t, due=t + .01,
                           target_velocities=_left(_joint1(speed)))
        t += DT
        before = planner.step(timestamp=t)['left'][0]
    assert planner.velocity['left'][0] == pytest.approx(speed, rel=1e-6)
    # A 10 ms gap is caught up: five steps at once, the clock stays on the tick time.
    t += .010
    jump = planner.step(timestamp=t)['left'][0] - before
    assert jump == pytest.approx(speed * .010, rel=1e-6) and planner.stall == 0.
    assert planner.clock == pytest.approx(t, abs=1e-12)
    # An early tick (less than half a step) repeats the output.
    same = planner.step(timestamp=t + .0009)['left'][0]
    assert same == before + jump and planner.clock == pytest.approx(t, abs=1e-12)
    # A gap beyond MAX_CATCH_UP_SEC advances one step only and restarts the clock.
    t += .050
    one = planner.step(timestamp=t)['left'][0] - same
    assert one == pytest.approx(speed * DT, rel=1e-6)
    assert planner.stall == pytest.approx(.050 - DT, abs=1e-9) and planner.clock == t
    t += DT
    planner.step(timestamp=t)
    assert planner.stall == 0. and planner.clock == pytest.approx(t, abs=1e-12)


def test_unstamped_steps_advance_one_step_each():
    """Without a timestamp every step() is one dt, however fast the calls come (D4)."""
    zero = _left(np.zeros(6))
    planner = RuckigInterpolation(DT)
    planner.target(_left(_joint1(1.)), zero, zero)
    positions = [planner.step()['left'][0] for _ in range(50)]
    assert np.all(np.diff(positions) > 0)


@pytest.mark.parametrize('step', [1e-4, 1e-3, 1e-2])
@pytest.mark.parametrize('due_offset', [.004, .0043])
def test_exactly_periodic_velocity_stream_never_reverses(step, due_offset):
    """Issue #9: 10 Hz q+v targets with exactly periodic stamps made one period swing the
    velocity between -15x and +17x nominal (Ruckig's exact-duration profile from nearly on
    the trajectory). After the first period the velocity stays near nominal."""
    period = .1
    planner = RuckigInterpolation(DT, target_timeout=3 * period, minimum_duration=period,
                                  limits=planning_limits())
    zero = _left(np.zeros(6))
    nominal = step / period
    velocities = []
    for k in range(60 * 50):
        t = k * DT
        if k % 50 == 0:
            planner.target(_left(_joint1((k // 50 + 1) * step)), planner.positions or zero,
                           planner.velocity or zero, timestamp=t,
                           target_velocities=_left(_joint1(nominal)), due=t + period + due_offset)
        planner.step(t)
        velocities.append(planner.velocity['left'][0])
    assert np.min(velocities[50:]) > .9 * nominal


def _first_lagging(amplitude_deg, period, order=2, lost=(), rate=100., duration=5.):
    """Tick time at which lagging() first reports the left arm (None if never), for a stamped
    J1 sine of q+v (order 1) or q+v+a (order 2) targets; targets with an index in `lost` are dropped."""
    f = lambda t: sine_offset(t, np.radians(amplitude_deg), period, duration, 1.)
    planner = RuckigInterpolation(DT, target_timeout=3 / rate, minimum_duration=1 / rate,
                                  limits=planning_limits())
    zero = _left(np.zeros(6))
    sent = np.arange(int(duration * rate)) / rate + .0003
    k = 0
    for tick in np.arange(DT, duration, DT):
        while k < sent.size and sent[k] + .0003 <= tick:
            s = sent[k]
            if k not in lost:
                v = (f(s + 1e-5) - f(s - 1e-5)) / 2e-5
                a = (f(s + 1e-4) - 2 * f(s) + f(s - 1e-4)) / 1e-8
                planner.target(_left(_joint1(f(s))), zero, zero, timestamp=tick,
                               target_velocities=_left(_joint1(v)),
                               target_accelerations=_left(_joint1(a)) if order == 2 else None,
                               due=s + 1 / rate + .004)
            k += 1
        planner.step(timestamp=tick)
        if planner.lagging(tick):
            return tick
    return None


def test_a_stream_locked_into_late_joins_is_reported():
    """Two lost targets at 0.8 of the jerk limit still lock the join (issue #10, not fixed):
    lagging() reports it once every target has been late for LATE_JOIN_WARN_SEC."""
    from dual_crx_control.interpolation.ruckig import LATE_JOIN_WARN_SEC
    assert _jerk_use(.0583, 1 / 6) == pytest.approx(.8, abs=.01)
    reported = _first_lagging(.0583, 1 / 6, lost=(250, 251))
    assert reported is not None and 2.5 + LATE_JOIN_WARN_SEC < reported < 3.5


@pytest.mark.parametrize('amplitude_deg, period, order', [
    (.0583, 1 / 6, 2),   # 0.8 of the jerk limit, nothing lost
    (5., 1.2, 2),        # start from rest
    (5., 1.2, 1),        # q+v at 100 Hz: every join is late by design (a = 0), not reported
])
def test_streams_on_their_trajectory_are_not_reported(amplitude_deg, period, order):
    assert _first_lagging(amplitude_deg, period, order) is None
