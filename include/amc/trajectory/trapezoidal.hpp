#pragma once
// Baseline for the M5 comparison: per-segment trapezoidal velocity profiles.
//
// The arm moves along the straight joint-space line between consecutive waypoints and stops at
// every waypoint (what a "move to each waypoint" joint command does). Each segment q0 -> q1 with
// D = q1 - q0 is q(t) = q0 + p(t) D, where p goes 0 -> 1 with a scalar trapezoidal (or triangular)
// rest-to-rest profile whose limits are the tightest over the joints:
//   p'max = min_j v_j / |D_j|,   p''max = min_j a_j / |D_j|
// so every joint stays within its velocity and acceleration limit and all joints arrive together.
// Segment time: T = 1/p'max + p'max/p''max if p'max^2 / p''max < 1, else 2 / sqrt(p''max).
// Torque limits are NOT considered (the baseline is kinematic, as such moves usually are);
// bench/m5_acceptance reports how far its torques go over the limits.

#include <span>
#include <vector>

#include <amc/core/types.hpp>
#include <amc/trajectory/toppra.hpp>

namespace amc::trajectory {

class TrapezoidalTrajectory {
 public:
  /// Throws std::invalid_argument for fewer than two waypoints or non-positive limits.
  /// Consecutive identical waypoints give zero-length segments (skipped).
  TrapezoidalTrajectory(std::span<const JointVector> waypoints, const KinematicLimits& limits);

  [[nodiscard]] double duration() const noexcept { return start_times_.back(); }
  [[nodiscard]] const std::vector<double>& segmentDurations() const noexcept { return durations_; }

  /// q, qd, qdd at time t (clamped to [0, duration]). noexcept, allocation-free.
  void evaluate(double t, JointVector& q, JointVector& qd, JointVector& qdd) const noexcept;

 private:
  struct Segment {
    JointVector q0;
    JointVector delta;
    double v = 0;        // p'max reached (peak of the profile)
    double a = 0;        // p''max
    double t_acc = 0;    // duration of the acceleration (and deceleration) phase
    double t_total = 0;  // segment duration
  };
  std::vector<Segment> segments_;
  std::vector<double> durations_;
  std::vector<double> start_times_;  // segments_.size() + 1 entries
};

}  // namespace amc::trajectory
