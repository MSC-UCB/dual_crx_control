"""Time-synchronized Ruckig reference state for one or both arms."""
import math
import time

import numpy as np

from dual_crx_control._ruckig import Generator, stopping_envelope
from dual_crx_control.robot.joint_config import SIDES

# CRX-5iA model: fanuc_crx_description/urdf/crx5ia_urdf_macro.xacro.
MAX_VELOCITY = tuple(math.radians(v) for v in (150, 150, 180, 225, 225, 225))
# J519 Stream Motion allowable upper limits read from both CRX-5iA controllers
# on 2026-12-10 (identical): full payload, bin 19 = the most conservative bin
# (highest TCP speed). Exceeding them raises a Stream Motion alarm.
CONTROLLER_ACCELERATION_LIMIT_DEG = (937.5, 937.5, 1125.0, 1406.25, 1406.25, 1406.25)  # deg/s²
CONTROLLER_JERK_LIMIT_DEG = (11718.75, 11718.75, 14062.5, 17578.125, 17578.125, 17578.125)  # deg/s³
# MAX_* = the full controller limits in rad, rounded down to 1e-4 so they never exceed
# the table. Default fractions (user decisions 2026-12-12): acceleration 1.0; jerk 0.333,
# because jerk 0.45 and above excited ~10-14 Hz arm vibration on hardware (2 deg J1
# steps tripped the DCS contact stop at 150 N; 0.35 and 0.4 were clean, 0.333 has margin).
# See agents/journals/2026-12-12/02-contact-stop-step-sweep.md.
# Kept as literals because test/ruckig_timing.py parses them with ast.literal_eval;
# test/test_controller_limits.py checks them against the controller values.
DEFAULT_ACCELERATION_LIMIT_FRACTION = 1.0
DEFAULT_JERK_LIMIT_FRACTION = 0.333
MAX_ACCELERATION = (16.3624, 16.3624, 19.6349, 24.5436, 24.5436, 24.5436)  # rad/s²
MAX_JERK = (204.5307, 204.5307, 245.4369, 306.7961, 306.7961, 306.7961)  # rad/s³
# Upper bound for both fraction parameters: the controller table itself, which is
# the Stream Motion alarm threshold.
MAX_LIMIT_FRACTION = 1.0


def planning_limits(acceleration_fraction=DEFAULT_ACCELERATION_LIMIT_FRACTION,
                    jerk_fraction=DEFAULT_JERK_LIMIT_FRACTION):
    """(velocity, acceleration, jerk) planning limits as fractions of the controller table.

    `acceleration_fraction` scales only the acceleration limit and `jerk_fraction`
    only the jerk limit. Both are rounded down to 1e-4 like the literals above, so
    fractions of 1.0 reproduce MAX_ACCELERATION / MAX_JERK exactly (the defaults are
    1.0 and 0.333). Velocity is the model limit and does not scale.
    """
    def checked(name, value):
        value = float(value)
        if not math.isfinite(value) or not 0 < value <= MAX_LIMIT_FRACTION:
            raise ValueError(f'{name} must be in (0, {MAX_LIMIT_FRACTION}], got {value}')
        return value
    acceleration_fraction = checked('acceleration_limit_fraction', acceleration_fraction)
    jerk_fraction = checked('jerk_limit_fraction', jerk_fraction)
    def scaled(limits_deg, f):
        return tuple(math.floor(math.radians(x) * f * 1e4 + 1e-6) / 1e4 for x in limits_deg)
    return (MAX_VELOCITY, scaled(CONTROLLER_ACCELERATION_LIMIT_DEG, acceleration_fraction),
            scaled(CONTROLLER_JERK_LIMIT_DEG, jerk_fraction))


# Relative margin below the velocity limit when projecting target states, so that
# floating-point rounding never puts a projected state outside Ruckig's check.
FEASIBILITY_MARGIN = 1e-6
# A target in motion is joined on its trajectory within this time after its due time;
# otherwise the arm plans time-synchronized to the target state (Generator.join()).
# Correcting a 2 ms time-base jitter at 0.5 rad/s with jerk 1/3 takes ~0.1 s.
JOIN_HORIZON_SEC = .25
# A stamped step() that comes late advances the reference by the whole elapsed time (in
# steps of dt), so the reference keeps to the wall clock and the targets' due times
# (issue #10). Up to this much: a longer stall would jump the output by speed x stall,
# and past the target timeout it would skip part of the brake. Beyond it the reference
# advances one step and resumes from the new time (the reference then lags by the stall).
MAX_CATCH_UP_SEC = .02
# An arm whose stamped q+v+a targets have all been joined late (or by the synchronized
# fallback) for longer than this is reported by lagging(): its reference is not on the
# targets' trajectory. That happens when the targets need more than the limits, or when
# a stream that uses most of the jerk limit locks into late joins after lost targets
# (issue #10, not fixed). Starting from rest takes up to ~0.3 s of late joins. Only
# stamped targets with accelerations count: a q+v target (a = 0) is joined late by
# design, and unstamped targets shift with their arrival jitter.
LATE_JOIN_WARN_SEC = .5


def feasible_target_state(velocity, acceleration, max_velocity, max_acceleration, max_jerk):
    """Project a target (v, a) per joint into the states Ruckig can plan to and leave.

    Velocity is clipped to the limit first and kept; only acceleration is reduced.
    |a| <= max_acceleration and |v| + a²/(2·jerk) <= max_velocity: with jerk-limited
    acceleration, a joint at v with acceleration a moves a²/(2·jerk) faster before
    a reaches zero. Ruckig checks this only for arriving (decelerating into the
    target); leaving with the same sign exceeds the limit just the same.
    """
    vmax = np.asarray(max_velocity, dtype=float) * (1. - FEASIBILITY_MARGIN)
    v = np.clip(np.asarray(velocity, dtype=float), -vmax, vmax)
    cap = np.minimum(np.asarray(max_acceleration, dtype=float),
                     np.sqrt(2. * np.asarray(max_jerk, dtype=float) * np.maximum(0., vmax - np.abs(v))))
    return v, np.clip(np.asarray(acceleration, dtype=float), -cap, cap)


class RuckigInterpolation:
    """Plan each arm to the latest target state (q, v, a) within the limits.

    A target with only positions ends at rest (v = a = 0), time-synchronized across
    the arm's joints. Target velocities and accelerations, when given, are projected
    with feasible_target_state(); such a target in motion stands for the trajectory
    q + v·t + a·t²/2 around its due time, and each joint joins that trajectory as
    soon as it can on time (Generator.join(); the quintic through both states when it
    is within the limits, so a joint already on the trajectory stays on it). Past the
    end of a plan the reference keeps the final acceleration, so a target in motion
    needs a successor within `target_timeout`; otherwise the arm brakes to rest from
    its current state.

    Plans start from the time of the current reference state (`clock`). With stamped
    step() calls that clock follows the step timestamps (see step()), so a late tick
    does not leave the reference behind its targets' due times.
    """

    def __init__(self, dt, *, target_timeout=None, minimum_duration=None, limits=None):
        if target_timeout is not None and (
                not math.isfinite(target_timeout) or target_timeout <= 0):
            raise ValueError('Ruckig target timeout must be positive')
        if minimum_duration is not None and (
                not math.isfinite(minimum_duration) or minimum_duration < 0):
            raise ValueError('Ruckig minimum duration must be finite and non-negative')
        self.max_velocity, self.max_acceleration, self.max_jerk = (
            (MAX_VELOCITY, MAX_ACCELERATION, MAX_JERK) if limits is None else limits)
        self.generator = Generator(dt, self.max_velocity, self.max_acceleration, self.max_jerk)
        self.dt = float(dt)
        # Time of the generator's current reference state; plans start from it. Stamped
        # steps advance it in whole steps of dt to the step timestamp (MAX_CATCH_UP_SEC).
        self.clock = None
        # Time the last step() did not catch up after a stall beyond MAX_CATCH_UP_SEC (s).
        self.stall = 0.
        # Each new target arrives no earlier than this after it is planned (the
        # 'reach it one input period later' semantics); stops ignore it.
        self.minimum_duration = minimum_duration or 0.
        self.target_timeout = target_timeout
        self.active = set()
        self.targets = {}
        # Per arm: (time of the last target, whether that target ends in motion).
        self.last_target = {}
        # Per arm: time of the first of the consecutive targets joined late (lagging()).
        self.late_since = {}
        self.last_step_time = None
        self.positions = {}
        self.velocity = {}
        self.acceleration = {}

    def prepare(self, commands, target_velocities=None, target_accelerations=None):
        """Validate and project targets: {side: (q, v, a, clipped)} without planning.

        `clipped` lists (joint index, given v, used v, given a, used a) for joints whose
        state was outside the feasible set. Accelerations require velocities.
        """
        if target_accelerations is not None and target_velocities is None:
            raise ValueError('target accelerations require target velocities')
        prepared = {}
        for side, q in commands.items():
            q = np.asarray(q, dtype=float)
            if q.shape != (6,) or not np.isfinite(q).all():
                raise ValueError('Ruckig targets must be finite six-joint vectors')
            given = []
            for name, values in (('velocities', target_velocities), ('accelerations', target_accelerations)):
                value = None if values is None else values.get(side)
                if values is not None and value is None:
                    raise ValueError(f'target {name} must cover every targeted arm')
                value = np.zeros(6) if value is None else np.asarray(value, dtype=float)
                if value.shape != (6,) or not np.isfinite(value).all():
                    raise ValueError(f'Ruckig target {name} must be finite six-joint vectors')
                given.append(value)
            v, a = feasible_target_state(*given, self.max_velocity, self.max_acceleration, self.max_jerk)
            clipped = [(j, given[0][j], v[j], given[1][j], a[j]) for j in range(6)
                       if v[j] != given[0][j] or a[j] != given[1][j]]
            prepared[side] = (q, v, a, clipped)
        return prepared

    def stopping_envelope(self, q, v, a):
        """(lower, upper) joint positions reached if the arm leaves target state (q, v, a) and
        no further target arrives: constant acceleration until the timeout, then a brake."""
        try:
            return stopping_envelope(q, v, a, self.target_timeout or 0., self.max_velocity,
                                     self.max_acceleration, self.max_jerk)
        except RuntimeError as exc:  # Ruckig failed: reject the target rather than the node
            raise ValueError(f'stop distance of the target state not computable: {exc}') from exc

    def target(self, commands, positions, velocities, timestamp=None, target_velocities=None,
               target_accelerations=None, due=None):
        """Plan to the new target states; returns prepare()'s result.

        positions/velocities are the measured joints, used only for an arm's first target.
        target_velocities/target_accelerations (optional, per arm, rad/s and rad/s²)
        are the upstream trajectory's own derivatives; without them the target is a rest.
        due (optional, same clock as the step timestamps) is when the target state should
        be reached, e.g. its send time plus a fixed delay; default `timestamp +
        minimum_duration`. Stamped due times remove arrival jitter: arrival-based timing on
        the 2 ms output grid gives each plan 8 or 12 ms for 10 ms of trajectory, and exact
        (v, a) targets then force a jerk-limited correction at every target. A target at
        rest is reached no earlier than its due time (minimum duration); a target in motion
        is joined on its trajectory (see the class docstring), early or late.
        """
        timestamp = time.monotonic() if timestamp is None else float(timestamp)
        if not math.isfinite(timestamp):
            raise ValueError('Ruckig target timestamp must be finite')
        prepared = self.prepare(commands, target_velocities, target_accelerations)
        if self.target_timeout is None and any(
                np.any(v) or np.any(a) for _, v, a, _ in prepared.values()):
            raise ValueError('targets in motion require a target timeout')
        # A plan computed at the next step starts from the current reference state.
        start = timestamp if self.clock is None else self.clock
        stamped = due is not None
        if due is None:
            minimum_duration = self.minimum_duration
            due = timestamp + self.minimum_duration
        else:
            due = float(due)
            if not math.isfinite(due):
                raise ValueError('Ruckig target due time must be finite')
            minimum_duration = max(0., due - start)
        for side, (q, v, a, _) in prepared.items():
            moving = bool(np.any(v) or np.any(a))
            if moving:
                late = self.generator.join(SIDES.index(side), q, positions[side], velocities[side], v, a,
                                           due - start, JOIN_HORIZON_SEC)
                if late > 0. and stamped and np.any(a):
                    self.late_since.setdefault(side, timestamp)
                else:
                    self.late_since.pop(side, None)
            else:
                self.late_since.pop(side, None)
                # Only targets at rest use the (shared) minimum duration; setting it for a
                # target in motion would re-stretch the other arm's running plan.
                self.generator.set_minimum_duration(minimum_duration)
                self.generator.target(SIDES.index(side), q, positions[side], velocities[side], v, a)
            self.targets[side] = q.copy()
            self.last_target[side] = (timestamp, moving)
            self.active.add(side)
        return prepared

    def brake(self, sides=None):
        """Bring arms to rest from their current reference state (no return to a target)."""
        self.generator.set_minimum_duration(0.)
        for side in self.active if sides is None else sides:
            self.generator.brake(SIDES.index(side))
            self.targets[side] = None
            self.late_since.pop(side, None)
            if side in self.last_target:
                self.last_target[side] = (self.last_target[side][0], False)

    def stop(self):
        """Brake every active arm to rest from its current reference state."""
        self.brake()

    def hold_at(self, positions):
        """Plan from the current reference state to rest at `positions` (e.g. the measured joints).

        Used on a DCS contact stop: the reference leads the arm by the servo lag, so resting
        at the last reference would keep pressing; resting at the measured joints does not.
        Arms without a given position rest at their current reference.
        """
        zeros = np.zeros(6)
        self.generator.set_minimum_duration(0.)
        for side in self.active:
            q = positions.get(side, self.positions.get(side))
            if q is None:
                continue
            q = np.asarray(q, dtype=float)
            if q.shape != (6,) or not np.isfinite(q).all():
                raise ValueError('Ruckig hold positions must be finite six-joint vectors')
            self.generator.target(SIDES.index(side), q, zeros, zeros, zeros, zeros)
            self.targets[side] = q.copy()
            self.late_since.pop(side, None)
            if side in self.last_target:
                self.last_target[side] = (self.last_target[side][0], False)

    def lagging(self, now):
        """{side: seconds} for arms whose stamped q+v+a targets have all been joined late for
        longer than LATE_JOIN_WARN_SEC (now on the target timestamps' clock)."""
        return {side: now - since for side, since in self.late_since.items()
                if now - since > LATE_JOIN_WARN_SEC}

    def finished(self):
        return all(side in self.velocity
                   and not np.any(np.abs(self.velocity[side]) > 1e-9)
                   and not np.any(np.abs(self.acceleration[side]) > 1e-9) for side in self.active)

    def step(self, timestamp=None):
        """Advance the reference and return {side: q} for the active arms.

        With a timestamp (the node passes its tick time) the reference follows that
        clock: a tick that comes 1 ms or more late advances it by the elapsed whole steps
        of dt, up to MAX_CATCH_UP_SEC, and one that comes early repeats the last output.
        Without one, every call advances exactly one dt.
        """
        stamped = timestamp is not None
        timestamp = time.monotonic() if timestamp is None else float(timestamp)
        if not math.isfinite(timestamp):
            raise ValueError('Ruckig step timestamp must be finite')
        if self.target_timeout is not None:
            expired = [side for side, (received, moving) in self.last_target.items()
                       if moving and timestamp - received >= self.target_timeout]
            if expired:
                self.brake(expired)
        self.stall = 0.
        if not stamped or self.clock is None:
            steps, clock = 1, timestamp
        else:
            steps = round((timestamp - self.clock) / self.dt)
            if steps > round(MAX_CATCH_UP_SEC / self.dt):
                # Too long to catch up: one step, and the reference lags by the rest.
                self.stall = timestamp - self.clock - self.dt
                steps, clock = 1, timestamp
            elif steps <= 0 and self.active.issubset(self.positions):
                self.last_step_time = timestamp  # early tick: the reference is already here
                return {s: q.copy() for s, q in self.positions.items()}
            else:
                steps = max(1, steps)
                clock = self.clock + steps * self.dt
        for _ in range(steps):
            positions, velocities, accelerations = self.generator.step()
        self.clock = clock
        self.last_step_time = timestamp
        q = np.asarray(positions).reshape(2, 6)
        v = np.asarray(velocities).reshape(2, 6)
        a = np.asarray(accelerations).reshape(2, 6)
        # At rest on the target, report the target itself: planning relative to the
        # start pose and rounding the displacement leave ~1e-12 rad, and callers
        # (e.g. the Cartesian scripts) test "holding the last target" exactly.
        for i, side in enumerate(SIDES):
            goal = self.targets.get(side)
            if (side in self.active and goal is not None and not np.any(np.abs(v[i]) > 1e-9)
                    and not np.any(np.abs(a[i]) > 1e-9) and np.all(np.abs(q[i] - goal) <= 1e-9)):
                q[i] = goal
        self.positions = {s: q[i].copy() for i, s in enumerate(SIDES) if s in self.active}
        self.velocity = {s: v[i].copy() for i, s in enumerate(SIDES) if s in self.active}
        self.acceleration = {s: a[i].copy() for i, s in enumerate(SIDES) if s in self.active}
        return {s: q[i].copy() for i, s in enumerate(SIDES) if s in self.active}
