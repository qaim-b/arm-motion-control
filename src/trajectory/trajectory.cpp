#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

#include <amc/trajectory/trajectory.hpp>

namespace amc::trajectory {

TimedPath::TimedPath(const JointPath& path, PathParameterization parameterization)
    : path_(&path), p_(std::move(parameterization)) {
  if (!p_.ok()) throw std::invalid_argument("TimedPath: TOPP-RA failed: " + toString(p_.status));
  if (p_.s.size() < 2 || p_.x.size() != p_.s.size() || p_.t.size() != p_.s.size() ||
      p_.u.size() + 1 != p_.s.size() || p_.s.back() != path.sEnd()) {
    throw std::invalid_argument("TimedPath: parameterisation does not match the path");
  }
}

void TimedPath::evaluate(double t, TrajectoryPoint& out) const noexcept {
  const std::size_t N = p_.u.size();
  const double T = p_.t.back();
  out.t = t;
  if (t >= T) {
    out.s = p_.s[N];
    out.sd = std::sqrt(p_.x[N]);
    out.sdd = p_.x[N] > 0.0 ? p_.u[N - 1] : 0.0;  // at rest after the end
  } else {
    t = std::max(t, 0.0);
    // Stage i with t_i <= t < t_{i+1}.
    const auto it = std::upper_bound(p_.t.begin() + 1, p_.t.end() - 1, t);
    const auto i = static_cast<std::size_t>(it - (p_.t.begin() + 1));
    const double tau = t - p_.t[i];
    const double sd_i = std::sqrt(p_.x[i]);
    const double u = p_.u[i];
    out.s = std::min(p_.s[i] + sd_i * tau + 0.5 * u * tau * tau, p_.s[i + 1]);
    out.sd = std::max(sd_i + u * tau, 0.0);
    out.sdd = u;
  }
  JointVector dq;
  JointVector ddq;
  path_->evaluate(out.s, out.q, dq, ddq);
  out.qd = dq * out.sd;
  out.qdd = dq * out.sdd + ddq * (out.sd * out.sd);
}

SampledTrajectory sampleTrajectory(const TimedPath& timed, double dt,
                                   const dynamics::DynamicsModel* dynamics) {
  if (!(dt > 0.0)) throw std::invalid_argument("sampleTrajectory: dt must be > 0");
  SampledTrajectory out;
  out.dt = dt;
  out.duration = timed.duration();
  // K = ceil(duration / dt), robust to duration being an exact multiple of dt up to round-off.
  const double samples = std::ceil(out.duration / dt - 1e-9);
  if (!(samples <= kMaxTrajectorySamples)) {
    throw std::length_error("sampleTrajectory: more than 1e7 samples (duration " +
                            std::to_string(out.duration) + " s)");
  }
  const auto K = static_cast<std::size_t>(samples);
  out.points.resize(K + 1);
  for (std::size_t k = 0; k <= K; ++k) {
    TrajectoryPoint& p = out.points[k];
    timed.evaluate(static_cast<double>(k) * dt, p);
    p.tau = dynamics != nullptr ? dynamics->inverseDynamics(p.q, p.qd, p.qdd) : JointVector::Zero();
  }
  return out;
}

TrajectoryResult timeOptimalTrajectory(std::span<const JointVector> waypoints,
                                       const KinematicLimits& limits,
                                       const dynamics::DynamicsModel* dynamics,
                                       const ToppraOptions& options, double dt) {
  const SplinePath path(waypoints);
  const Toppra toppra =
      dynamics != nullptr ? Toppra(limits, *dynamics, options) : Toppra(limits, options);
  PathParameterization p = toppra.solve(path);
  TrajectoryResult result;
  result.status = p.status;
  if (!p.ok()) return result;
  const TimedPath timed(path, std::move(p));
  result.duration = timed.duration();
  result.samples = sampleTrajectory(timed, dt, dynamics);
  return result;
}

}  // namespace amc::trajectory
