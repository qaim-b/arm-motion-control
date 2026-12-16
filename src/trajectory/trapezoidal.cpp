#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <amc/trajectory/trapezoidal.hpp>

namespace amc::trajectory {

TrapezoidalTrajectory::TrapezoidalTrajectory(std::span<const JointVector> waypoints,
                                             const KinematicLimits& limits) {
  if (waypoints.size() < 2) throw std::invalid_argument("TrapezoidalTrajectory: < 2 waypoints");
  for (int j = 0; j < kNumJoints; ++j) {
    if (!(limits.velocity[j] > 0.0) || !(limits.acceleration[j] > 0.0)) {
      throw std::invalid_argument("TrapezoidalTrajectory: limits must be > 0");
    }
  }
  start_times_.push_back(0.0);
  for (std::size_t k = 0; k + 1 < waypoints.size(); ++k) {
    Segment seg;
    seg.q0 = waypoints[k];
    seg.delta = waypoints[k + 1] - waypoints[k];
    double v = std::numeric_limits<double>::infinity();
    double a = std::numeric_limits<double>::infinity();
    for (int j = 0; j < kNumJoints; ++j) {
      const double d = std::abs(seg.delta[j]);
      if (d == 0.0) continue;
      v = std::min(v, limits.velocity[j] / d);
      a = std::min(a, limits.acceleration[j] / d);
    }
    if (!std::isfinite(a)) continue;  // zero-length segment
    if (v * v / a < 1.0) {            // trapezoid: reaches p'max
      seg.t_acc = v / a;
      seg.t_total = 1.0 / v + v / a;
    } else {  // triangle: p' peaks at sqrt(a) halfway
      v = std::sqrt(a);
      seg.t_acc = 1.0 / v;
      seg.t_total = 2.0 / v;
    }
    seg.v = v;
    seg.a = a;
    segments_.push_back(seg);
    durations_.push_back(seg.t_total);
    start_times_.push_back(start_times_.back() + seg.t_total);
  }
  if (segments_.empty()) throw std::invalid_argument("TrapezoidalTrajectory: all waypoints equal");
}

void TrapezoidalTrajectory::evaluate(double t, JointVector& q, JointVector& qd,
                                     JointVector& qdd) const noexcept {
  t = std::clamp(t, 0.0, duration());
  const auto it = std::upper_bound(start_times_.begin() + 1, start_times_.end() - 1, t);
  const auto k = static_cast<std::size_t>(it - (start_times_.begin() + 1));
  const Segment& seg = segments_[k];
  const double tau = std::min(t - start_times_[k], seg.t_total);
  double p = 0;
  double pd = 0;
  double pdd = 0;
  if (tau < seg.t_acc) {
    p = 0.5 * seg.a * tau * tau;
    pd = seg.a * tau;
    pdd = seg.a;
  } else if (tau < seg.t_total - seg.t_acc) {
    p = 0.5 * seg.a * seg.t_acc * seg.t_acc + seg.v * (tau - seg.t_acc);
    pd = seg.v;
  } else {
    const double r = seg.t_total - tau;  // time left
    p = 1.0 - 0.5 * seg.a * r * r;
    pd = seg.a * r;
    pdd = r > 0.0 ? -seg.a : 0.0;
  }
  q = seg.q0 + p * seg.delta;
  qd = pd * seg.delta;
  qdd = pdd * seg.delta;
}

}  // namespace amc::trajectory
