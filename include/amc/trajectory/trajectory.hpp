#pragma once
// From a timed path to controller set-points: evaluate q, qd, qdd (and feed-forward torque) at
// any time, and sample the whole motion at 1 kHz.
//
// Within TOPP-RA stage i the path acceleration u_i is constant, so with tau = t - t_i:
//   s(t)  = s_i + s'_i tau + u_i tau^2 / 2,   s' = s'_i + u_i tau,   s'' = u_i      (s'_i = sqrt
//   x_i) q     = q(s),   qd = q'(s) s',   qdd = q'(s) s'' + q''(s) s'^2 tau_ff = RNEA(q, qd, qdd)
//   (DynamicsModel::inverseDynamics, payload included if set)
//
// Typical pipeline (what the pick-place sequencer and the job server call):
//   SplinePath path(waypoints);                                   // planner output
//   Toppra toppra(KinematicLimits::ur5e(), dynamics);             // dynamics: payload set
//   TimedPath timed(path, toppra.solve(path));                    // throws if TOPP-RA failed
//   SampledTrajectory traj = sampleTrajectory(timed, 1e-3, &dynamics);
// or timeOptimalTrajectory() below, which does exactly that.

#include <span>
#include <vector>

#include <amc/core/types.hpp>
#include <amc/dynamics/dynamics_model.hpp>
#include <amc/trajectory/joint_path.hpp>
#include <amc/trajectory/spline_path.hpp>
#include <amc/trajectory/toppra.hpp>

namespace amc::trajectory {

/// One set-point.
struct TrajectoryPoint {
  double t = 0;    ///< s, from the start of the motion
  double s = 0;    ///< path parameter
  double sd = 0;   ///< s'
  double sdd = 0;  ///< s''
  JointVector q = JointVector::Zero();
  JointVector qd = JointVector::Zero();
  JointVector qdd = JointVector::Zero();
  JointVector tau = JointVector::Zero();  ///< feed-forward torque (zero without a dynamics model)
};

/// A path with its TOPP-RA timing. Keeps a pointer to `path`, which must outlive it.
class TimedPath {
 public:
  /// Throws std::invalid_argument if `parameterization` is not ok() or its grid does not match.
  TimedPath(const JointPath& path, PathParameterization parameterization);

  [[nodiscard]] double duration() const noexcept { return p_.duration(); }
  [[nodiscard]] const JointPath& path() const noexcept { return *path_; }
  [[nodiscard]] const PathParameterization& parameterization() const noexcept { return p_; }

  /// State at time t (clamped to [0, duration]); fills t, s, sd, sdd, q, qd, qdd (not tau).
  /// noexcept and allocation-free (binary search over the stage times).
  void evaluate(double t, TrajectoryPoint& out) const noexcept;

 private:
  const JointPath* path_;
  PathParameterization p_;
};

/// Uniformly sampled trajectory: points[k].t = k dt for k = 0..K with K = ceil(duration / dt).
/// The last point is the end of the path (at rest), held at t = K dt >= duration.
struct SampledTrajectory {
  double dt = 1e-3;
  double duration = 0;  ///< TOPP-RA duration (s); points.back().t may exceed it by < dt
  std::vector<TrajectoryPoint> points;
};

/// Upper bound on the number of samples sampleTrajectory will allocate (2.8 hours at 1 kHz).
inline constexpr double kMaxTrajectorySamples = 1e7;

/// Sample `timed` every `dt` seconds; fills tau with dynamics->inverseDynamics if given.
/// Throws std::length_error if that needs more than kMaxTrajectorySamples samples.
[[nodiscard]] SampledTrajectory sampleTrajectory(const TimedPath& timed, double dt = 1e-3,
                                                 const dynamics::DynamicsModel* dynamics = nullptr);

/// Result of the whole waypoints -> samples pipeline.
struct TrajectoryResult {
  ToppraStatus status = ToppraStatus::kInvalidGrid;
  double duration = 0;        ///< s (0 if status != kSuccess)
  SampledTrajectory samples;  ///< empty if status != kSuccess
  [[nodiscard]] bool ok() const noexcept { return status == ToppraStatus::kSuccess; }
};

/// SplinePath through `waypoints` (natural, chord-length; see spline_path.hpp), TOPP-RA with
/// `limits` (+ torque limits if `dynamics` is given), sampled every `dt`. Throws
/// std::invalid_argument for invalid waypoints or limits; a TOPP-RA failure is reported in
/// TrajectoryResult::status.
[[nodiscard]] TrajectoryResult timeOptimalTrajectory(
    std::span<const JointVector> waypoints, const KinematicLimits& limits,
    const dynamics::DynamicsModel* dynamics = nullptr, const ToppraOptions& options = {},
    double dt = 1e-3);

}  // namespace amc::trajectory
