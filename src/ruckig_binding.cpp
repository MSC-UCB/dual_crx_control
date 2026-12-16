// Small stateful bridge to the system Ruckig library; ROS remains in Python.
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <ruckig/ruckig.hpp>

using Arm = std::array<double, 6>;
using Joints = std::array<double, 12>;

class Generator {
public:
  Generator(double dt, const Arm &velocity, const Arm &acceleration, const Arm &jerk) : dt_(dt) {
    if (!std::isfinite(dt) || dt <= 0.) {
      throw std::invalid_argument("Ruckig timestep must be finite and positive");
    }
    input_.current_position.fill(0.);
    input_.current_velocity.fill(0.);
    input_.current_acceleration.fill(0.);
    input_.target_position.fill(0.);
    input_.target_velocity.fill(0.);
    input_.target_acceleration.fill(0.);
    input_.enabled.fill(false);
    input_.synchronization = ruckig::Synchronization::Time;
    // Per-DOF so that brake() can switch one arm to velocity control without
    // time synchronization; target() switches it back.
    input_.per_dof_control_interface = std::array<ruckig::ControlInterface, 12> {};
    input_.per_dof_control_interface->fill(ruckig::ControlInterface::Position);
    input_.per_dof_synchronization = std::array<ruckig::Synchronization, 12> {};
    input_.per_dof_synchronization->fill(ruckig::Synchronization::Time);
    for (size_t i = 0; i < 12; ++i) {
      for (double limit : {velocity[i % 6], acceleration[i % 6], jerk[i % 6]}) {
        if (!std::isfinite(limit) || limit <= 0.) {
          throw std::invalid_argument("Ruckig limits must be finite and positive");
        }
      }
      input_.max_velocity[i] = velocity[i % 6];
      input_.max_acceleration[i] = acceleration[i % 6];
      input_.max_jerk[i] = jerk[i % 6];
    }
  }

  // Plan one arm to the target state (q, v, a), time-synchronized with every other
  // joint planned this way (both arms when both are targeted).
  void target(size_t arm, const Arm &q, const Arm &start, const Arm &velocity,
              const Arm &target_velocity, const Arm &target_acceleration) {
    check(arm, q, start, velocity, target_velocity, target_acceleration);
    for (size_t j = 0; j < 6; ++j) {
      const size_t i = arm * 6 + j;
      initialize(i, start[j], velocity[j]);
      joins_[i].reset();
      input_.enabled[i] = true;
      input_.target_position[i] = rounded(q[j] - origins_[i]);
      input_.target_velocity[i] = target_velocity[j];
      input_.target_acceleration[i] = target_acceleration[j];
      (*input_.per_dof_control_interface)[i] = ruckig::ControlInterface::Position;
      (*input_.per_dof_synchronization)[i] = ruckig::Synchronization::Time;
    }
  }

  // Follow the trajectory q + v·t + a·t²/2 of a target in motion (t = time since the
  // target is due, `due` seconds after the plan starts; negative when already past).
  // Each joint plans on its own to the first point of that trajectory, at or after the
  // due time, that it can reach exactly on time (join_plan()); past its plan the joint
  // keeps the trajectory's constant acceleration, i.e. stays on it. A joint on the
  // trajectory joins at the due time; one behind catches up, one ahead slows down. The
  // curve to the join point is the quintic when it is within the limits (on_time()). If
  // any joint cannot join within `horizon` after the due time, the arm falls back to
  // target() with the due state (time-synchronized, arriving whenever it can).
  // Returns how late the arm joins: the latest joint's join time minus max(due, 0) in s
  // (0 on time), or infinity after the fallback.
  // A single time-synchronized plan to the due state cannot do this: for a target in
  // motion the feasible durations have gaps, so asking for 1-2 ms more than the
  // optimum can stretch the plan to ~0.2 s (journal 2026-12-14/01, §9).
  double join(size_t arm, const Arm &q, const Arm &start, const Arm &velocity,
              const Arm &target_velocity, const Arm &target_acceleration, double due, double horizon) {
    check(arm, q, start, velocity, target_velocity, target_acceleration);
    if (!std::isfinite(due) || !std::isfinite(horizon) || horizon < 0.) {
      throw std::invalid_argument("Join due time must be finite and the horizon non-negative");
    }
    std::array<std::optional<Plan>, 6> plans;
    double late = 0.;
    for (size_t j = 0; j < 6; ++j) {
      const size_t i = arm * 6 + j;
      initialize(i, start[j], velocity[j]);
      double joint_late = 0.;
      plans[j] = join_plan(i, {q[j] - origins_[i], target_velocity[j], target_acceleration[j]}, due, horizon,
                           joint_late);
      if (!plans[j]) {
        target(arm, q, start, velocity, target_velocity, target_acceleration);
        return std::numeric_limits<double>::infinity();
      }
      late = std::max(late, joint_late);
    }
    for (size_t j = 0; j < 6; ++j) {
      const size_t i = arm * 6 + j;
      joins_[i] = Join {*plans[j], 0.};
      input_.enabled[i] = false;  // sampled from its own plan in step()
    }
    return late;
  }

  // Bring one arm to rest from its current reference state as fast as the limits
  // allow: velocity control to v = a = 0, each joint on its own (no time
  // synchronization), so the stop distance matches stopping_envelope(). The arm
  // keeps the position where it comes to rest; target() returns it to position
  // control. An arm that was never targeted is left alone.
  void brake(size_t arm) {
    if (arm > 1) {
      throw std::invalid_argument("Expected arm index 0 or 1");
    }
    for (size_t j = 0; j < 6; ++j) {
      const size_t i = arm * 6 + j;
      if (!initialized_[i]) {
        continue;
      }
      joins_[i].reset();
      input_.enabled[i] = true;
      input_.target_velocity[i] = 0.;
      input_.target_acceleration[i] = 0.;
      (*input_.per_dof_control_interface)[i] = ruckig::ControlInterface::Velocity;
      (*input_.per_dof_synchronization)[i] = ruckig::Synchronization::None;
    }
  }

  // Earliest arrival for the next time-synchronized plan, counted from the cycle that
  // replans; <= 0 clears it. Changing it replans those joints, while re-sending an
  // identical target keeps the running plan.
  void set_minimum_duration(double seconds) {
    if (!std::isfinite(seconds)) {
      throw std::invalid_argument("Ruckig minimum duration must be finite");
    }
    if (seconds > 0.) {
      input_.minimum_duration = seconds;
    } else {
      input_.minimum_duration.reset();
    }
  }

  std::tuple<Joints, Joints, Joints> step() {
    const bool any_enabled = std::any_of(input_.enabled.begin(), input_.enabled.end(), [](bool e) { return e; });
    // Replan the synchronized joints from their current state when what defines their
    // plan changed (Ruckig's own update() also compares the current state, which
    // joined joints change every cycle).
    if (any_enabled && (!planned_ || changed(*planned_, input_))) {
      const auto result = otg_.calculate(input_, trajectory_);
      if (result != ruckig::Result::Working) {
        throw std::runtime_error("Ruckig update failed: " + std::to_string(static_cast<int>(result)));
      }
      planned_ = input_;
      time_ = 0.;
    }
    Joints position = input_.current_position, velocity = input_.current_velocity,
           acceleration = input_.current_acceleration;
    if (any_enabled) {
      time_ += dt_;
      Joints p, v, a;
      size_t section;
      trajectory_.at_time(time_, p, v, a, section);
      for (size_t i = 0; i < 12; ++i) {
        if (input_.enabled[i]) {
          position[i] = p[i];
          velocity[i] = v[i];
          acceleration[i] = a[i];
        }
      }
    }
    for (size_t i = 0; i < 12; ++i) {
      if (joins_[i]) {
        joins_[i]->time += dt_;
        joins_[i]->plan.at(joins_[i]->time, position[i], velocity[i], acceleration[i]);
      }
    }
    // Joints that are neither planned nor joined (never targeted) hold their state.
    for (size_t i = 0; i < 12; ++i) {
      if (!std::isfinite(position[i]) || !std::isfinite(velocity[i]) || !std::isfinite(acceleration[i])) {
        throw std::runtime_error("Ruckig returned a nonfinite reference state");
      }
    }
    input_.current_position = position;
    input_.current_velocity = velocity;
    input_.current_acceleration = acceleration;
    for (size_t i = 0; i < 12; ++i) {
      position[i] += origins_[i];
    }
    return {position, velocity, acceleration};
  }

private:
  struct State {
    double p, v, a;
  };

  // One joint's plan to a state `duration` s ahead: the quintic through both boundary
  // states, or (where that exceeds a limit) a Ruckig profile. Past its end it keeps the
  // final acceleration, like a Ruckig trajectory.
  struct Plan {
    std::optional<ruckig::Trajectory<1>> profile;
    std::array<double, 6> c {};  // quintic coefficients, position = sum c[k] t^k
    double duration {0.};

    void at(double t, double &p, double &v, double &a) const {
      if (profile) {
        std::array<double, 1> pp, vv, aa;
        size_t section;
        profile->at_time(t, pp, vv, aa, section);
        p = pp[0];
        v = vv[0];
        a = aa[0];
        return;
      }
      const double s = std::min(t, duration), past = t - s;
      p = c[0] + s * (c[1] + s * (c[2] + s * (c[3] + s * (c[4] + s * c[5]))));
      v = c[1] + s * (2. * c[2] + s * (3. * c[3] + s * (4. * c[4] + s * 5. * c[5])));
      a = 2. * c[2] + s * (6. * c[3] + s * (12. * c[4] + s * 20. * c[5]));
      p += past * (v + past * a / 2.);
      v += past * a;
    }
  };

  struct Join {
    Plan plan;
    double time;
  };

  static void check(size_t arm, const Arm &q, const Arm &start, const Arm &velocity,
                    const Arm &target_velocity, const Arm &target_acceleration) {
    if (arm > 1) {
      throw std::invalid_argument("Expected arm index 0 or 1");
    }
    for (size_t j = 0; j < 6; ++j) {
      if (!std::isfinite(q[j]) || !std::isfinite(start[j]) || !std::isfinite(velocity[j]) ||
          !std::isfinite(target_velocity[j]) || !std::isfinite(target_acceleration[j])) {
        throw std::invalid_argument("Ruckig joint state must be finite");
      }
    }
  }

  // The first target of a joint starts it from the measured state; later targets
  // keep the reference q/v/a.
  void initialize(size_t i, double start, double velocity) {
    if (initialized_[i]) {
      return;
    }
    // Plan relative to the initial pose to avoid cancellation on tiny moves
    // around large absolute joint angles (notably near pi on the right arm).
    origins_[i] = start;
    input_.current_position[i] = 0.;
    input_.current_velocity[i] = velocity;
    input_.current_acceleration[i] = 0.;
    initialized_[i] = true;
  }

  // Subtraction such as 1.02 - 1.0 leaves ~1e-17 rad noise that can destabilize
  // Ruckig's boundary-case root solver. Normalize only target displacements to
  // 1e-12 rad; never reset/round reference v or a.
  static double rounded(double relative) {
    return std::abs(relative) < 1e6 ? std::round(relative * 1e12) / 1e12 : relative;
  }

  static bool changed(const ruckig::InputParameter<12> &a, const ruckig::InputParameter<12> &b) {
    return a.enabled != b.enabled || a.target_position != b.target_position ||
           a.target_velocity != b.target_velocity || a.target_acceleration != b.target_acceleration ||
           a.per_dof_control_interface != b.per_dof_control_interface ||
           a.per_dof_synchronization != b.per_dof_synchronization || a.minimum_duration != b.minimum_duration;
  }

  // State of the constant-acceleration trajectory through `goal` t seconds later,
  // projected like ruckig.py's feasible_target_state() (same margin).
  State along(size_t i, const State &goal, double t) const {
    const double vmax = input_.max_velocity[i] * (1. - 1e-6);
    const double v = std::clamp(goal.v + goal.a * t, -vmax, vmax);
    const double cap = std::min(input_.max_acceleration[i],
                                std::sqrt(2. * input_.max_jerk[i] * std::max(0., vmax - std::abs(v))));
    return {rounded(goal.p + goal.v * t + goal.a * t * t / 2.), v, std::clamp(goal.a, -cap, cap)};
  }

  // The quintic from joint i's current reference state to `goal` in `duration` s;
  // nullopt if it exceeds the velocity, acceleration or jerk limit. With both boundary
  // states fixed it is unique, and its correction is proportional to how far `goal` is
  // from the current state's constant-acceleration extrapolation: a joint already on
  // the target's trajectory stays exactly on it. Ruckig's profile for an exact duration
  // is only one of the feasible ones; from (nearly) on the trajectory it can be a
  // full-jerk loop that reverses the velocity (issue #9).
  std::optional<Plan> quintic(size_t i, const State &goal, double duration) const {
    const double T = duration, p0 = input_.current_position[i], v0 = input_.current_velocity[i],
                 a0 = input_.current_acceleration[i];
    const double dp = goal.p - (p0 + T * (v0 + T * a0 / 2.)), dv = goal.v - (v0 + T * a0), da = goal.a - a0;
    Plan plan;
    plan.duration = T;
    plan.c = {p0, v0, a0 / 2., (10. * dp - 4. * dv * T + da * T * T / 2.) / (T * T * T),
              (-15. * dp + 7. * dv * T - da * T * T) / (T * T * T * T),
              (6. * dp - 3. * dv * T + da * T * T / 2.) / (T * T * T * T * T)};
    const auto &c = plan.c;
    if (!std::all_of(c.begin(), c.end(), [](double x) { return std::isfinite(x); })) {
      return std::nullopt;
    }
    // Jerk is quadratic in t: its extremes are at the ends or the vertex.
    const auto jerk = [&](double t) { return 6. * c[3] + t * (24. * c[4] + t * 60. * c[5]); };
    double peak_jerk = std::max(std::abs(jerk(0.)), std::abs(jerk(T)));
    if (c[5] != 0.) {
      const double vertex = -c[4] / (5. * c[5]);
      if (vertex > 0. && vertex < T) {
        peak_jerk = std::max(peak_jerk, std::abs(jerk(vertex)));
      }
    }
    if (peak_jerk > input_.max_jerk[i]) {
      return std::nullopt;
    }
    // Acceleration and velocity at samples h apart: between two samples each can exceed
    // the larger of them by at most (bound on its rate of change)·h/2.
    constexpr int samples = 32;
    const double h = T / samples;
    for (int k = 0; k <= samples; ++k) {
      double p, v, a;
      plan.at(k * h, p, v, a);
      if (std::abs(a) > input_.max_acceleration[i] - input_.max_jerk[i] * h / 2. ||
          std::abs(v) > input_.max_velocity[i] - input_.max_acceleration[i] * h / 2.) {
        return std::nullopt;
      }
    }
    return plan;
  }

  // Plan joint i on its own from its current reference state to `goal`, arriving
  // exactly `duration` s later (quintic() when it stays within the limits, else Ruckig);
  // nullopt if that duration is infeasible (too short, or in a gap of the feasible
  // durations).
  std::optional<Plan> on_time(size_t i, const State &goal, double duration) {
    if (duration > 0.) {
      if (auto plan = quintic(i, goal, duration)) {
        return plan;
      }
    }
    ruckig::InputParameter<1> in;
    in.current_position[0] = input_.current_position[i];
    in.current_velocity[0] = input_.current_velocity[i];
    in.current_acceleration[0] = input_.current_acceleration[i];
    in.target_position[0] = goal.p;
    in.target_velocity[0] = goal.v;
    in.target_acceleration[0] = goal.a;
    in.max_velocity[0] = input_.max_velocity[i];
    in.max_acceleration[0] = input_.max_acceleration[i];
    in.max_jerk[0] = input_.max_jerk[i];
    if (duration > 0.) {
      in.minimum_duration = duration;
    }
    ruckig::Trajectory<1> trajectory;
    if (single_.calculate(in, trajectory) != ruckig::Result::Working ||
        trajectory.get_duration() > duration + 1e-9) {
      return std::nullopt;
    }
    Plan plan;
    plan.profile = trajectory;
    plan.duration = trajectory.get_duration();
    return plan;
  }

  // Plan for the earliest s in [first, first + horizon], first = max(due, 0), (to
  // within 1 µs) at which joint i reaches the trajectory through `goal` (due at `due`)
  // exactly at s; `late` = s - first.
  std::optional<Plan> join_plan(size_t i, const State &goal, double due, double horizon, double &late) {
    const auto at = [&](double s) { return on_time(i, along(i, goal, s - due), s); };
    const double first = std::max(0., due);
    auto plan = at(first);
    late = 0.;
    if (plan) {
      return plan;
    }
    // Coarse scan for the first on-time point, then bisection back towards the switch.
    constexpr int scan = 16;
    double lo = first, hi = first;
    for (int k = 1; k <= scan && !plan; ++k) {
      lo = hi;
      hi = first + horizon * k / scan;
      plan = at(hi);
    }
    if (!plan) {
      return std::nullopt;
    }
    while (hi - lo > 1e-6) {
      const double mid = (lo + hi) / 2.;
      if (auto shorter = at(mid)) {
        hi = mid;
        plan = std::move(shorter);
      } else {
        lo = mid;
      }
    }
    late = hi - first;
    return plan;
  }

  double dt_;
  ruckig::Ruckig<12> otg_;
  ruckig::Ruckig<1> single_;
  ruckig::InputParameter<12> input_;
  std::optional<ruckig::InputParameter<12>> planned_;
  ruckig::Trajectory<12> trajectory_;
  double time_ {0.};
  Joints origins_ {};
  std::array<bool, 12> initialized_ {};
  std::array<std::optional<Join>, 12> joins_;
};

// Widen [lower, upper] by the positions of one constant-jerk step: its ends and any
// turning point (v = 0) inside it.
void cover_step(double t, double p, double v, double a, double j, double &lower, double &upper) {
  const auto at = [&](double s) { return p + s * (v + s * (a / 2. + s * j / 6.)); };
  const auto cover = [&](double s) {
    if (s >= 0. && s <= t) {
      lower = std::min(lower, at(s));
      upper = std::max(upper, at(s));
    }
  };
  cover(0.);
  cover(t);
  if (std::abs(j) > 0.) {
    const double disc = a * a - 2. * j * v;  // roots of v + a·s + j·s²/2
    if (disc >= 0.) {
      cover((-a + std::sqrt(disc)) / j);
      cover((-a - std::sqrt(disc)) / j);
    }
  } else if (std::abs(a) > 0.) {
    cover(-v / a);
  }
}

// Position range [min, max] per joint covered by a target state (q, v, a) that is
// extrapolated at constant acceleration for `tau` seconds (what Ruckig does past
// the end of a plan) and then braked to rest like Generator::brake().
std::tuple<Arm, Arm> stopping_envelope(const Arm &q, const Arm &v, const Arm &a, double tau,
                                       const Arm &velocity, const Arm &acceleration, const Arm &jerk) {
  if (!std::isfinite(tau) || tau < 0.) {
    throw std::invalid_argument("Extrapolation time must be finite and non-negative");
  }
  ruckig::Ruckig<6> otg;
  ruckig::InputParameter<6> input;
  input.control_interface = ruckig::ControlInterface::Velocity;
  input.synchronization = ruckig::Synchronization::None;
  Arm lower {}, upper {};
  for (size_t j = 0; j < 6; ++j) {
    for (double value : {q[j], v[j], a[j]}) {
      if (!std::isfinite(value)) {
        throw std::invalid_argument("Stopping state must be finite");
      }
    }
    for (double limit : {velocity[j], acceleration[j], jerk[j]}) {
      if (!std::isfinite(limit) || limit <= 0.) {
        throw std::invalid_argument("Ruckig limits must be finite and positive");
      }
    }
    // Relative to q, like Generator, so tiny envelopes keep their precision.
    const auto at = [&](double t) { return v[j] * t + a[j] * t * t / 2.; };
    lower[j] = std::min(0., at(tau));
    upper[j] = std::max(0., at(tau));
    if (a[j] != 0.) {
      const double turn = -v[j] / a[j];
      if (turn > 0. && turn < tau) {
        lower[j] = std::min(lower[j], at(turn));
        upper[j] = std::max(upper[j], at(turn));
      }
    }
    input.current_position[j] = at(tau);
    input.current_velocity[j] = v[j] + a[j] * tau;
    input.current_acceleration[j] = a[j];
    input.target_position[j] = 0.;
    input.target_velocity[j] = 0.;
    input.target_acceleration[j] = 0.;
    input.max_velocity[j] = velocity[j];
    input.max_acceleration[j] = acceleration[j];
    input.max_jerk[j] = jerk[j];
  }
  ruckig::Trajectory<6> trajectory;
  const auto result = otg.calculate(input, trajectory);
  if (result != ruckig::Result::Working && result != ruckig::Result::Finished) {
    throw std::runtime_error("Ruckig stop calculation failed: " + std::to_string(static_cast<int>(result)));
  }
  // Not trajectory.get_position_extrema(): in ruckig 0.9.2 it includes Profile::pf,
  // which velocity-control profiles never set (reused heap memory gave 12 rad).
  // A copy: ruckig 0.9.2's get_profiles() returns by value, so a reference into it dangles
  // (the -O2 build then reads freed memory and gets wrong envelopes).
  const auto profiles = trajectory.get_profiles()[0];
  for (size_t j = 0; j < 6; ++j) {
    const auto &profile = profiles[j];
    for (size_t k = 0; k < 2 && profile.brake.duration > 0.; ++k) {
      cover_step(profile.brake.t[k], profile.brake.p[k], profile.brake.v[k], profile.brake.a[k],
                 profile.brake.j[k], lower[j], upper[j]);
    }
    for (size_t k = 0; k < 7; ++k) {
      cover_step(profile.t[k], profile.p[k], profile.v[k], profile.a[k], profile.j[k], lower[j], upper[j]);
    }
    lower[j] += q[j];
    upper[j] += q[j];
  }
  return {lower, upper};
}

PYBIND11_MODULE(_ruckig, module) {
  pybind11::class_<Generator>(module, "Generator")
      .def(pybind11::init<double, const Arm &, const Arm &, const Arm &>())
      .def("target", &Generator::target)
      .def("join", &Generator::join)
      .def("step", &Generator::step)
      .def("brake", &Generator::brake)
      .def("set_minimum_duration", &Generator::set_minimum_duration);
  module.def("stopping_envelope", &stopping_envelope);
}
