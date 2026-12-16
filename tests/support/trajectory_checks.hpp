#pragma once
// M5 helpers shared by tests/trajectory and bench/m5_acceptance: reference waypoint paths from
// random IK-valid configurations, and the 1 kHz limit check (with our RNEA).

#include <cstdint>
#include <string>
#include <vector>

#include <amc/core/types.hpp>
#include <amc/dynamics/dynamics_model.hpp>
#include <amc/model/robot_model.hpp>
#include <amc/trajectory/toppra.hpp>
#include <amc/trajectory/trajectory.hpp>

namespace amc::testing {

struct ReferencePathOptions {
  /// kViaPoints (default): a random start and goal tool pose, and intermediate waypoints that
  ///   progress from start to goal (angle about the base, radius, height and yaw interpolated)
  ///   with random detours: lifted 0.05-0.30 m and shifted +-0.1 m, as a planner's path around
  ///   an obstacle would be. Shortcutting removes any waypoint that is not needed, so planner
  ///   output does not double back.
  /// kUncorrelated: every waypoint an independent random pose (zig-zag; joints reverse between
  ///   waypoints). Kept as a stress case.
  enum class Style { kViaPoints, kUncorrelated };
  Style style = Style::kViaPoints;
  int min_waypoints = 3;
  int max_waypoints = 6;
  double min_radius = 0.35;  ///< m, tool distance from the joint-1 axis
  double max_radius = 0.75;
  double min_height = -0.25;  ///< m, tool height in the world (robot mount at z = 0)
  double max_height = 0.55;
  double max_tilt = 0.5;         ///< rad, tool z axis within this angle of straight down
  double min_singularity = 0.1;  ///< every UrSingularityMeasures value at least this
  double min_step = 0.3;         ///< rad, joint-space distance between consecutive waypoints
};

/// Waypoint lists for `count` reference paths. Waypoint = tool pose (position in an annulus
/// around the base, tool pointing down within max_tilt; see Style) solved with the analytic IK;
/// the in-limit, non-singular solution nearest to the previous waypoint is kept (the first is
/// nearest to sim::homeConfiguration()). Paths whose natural spline leaves the
/// joint limits are redrawn (`rejected_paths` counts them). Deterministic for a seed.
/// No collision checking (that is M2/M3's job).
[[nodiscard]] std::vector<std::vector<JointVector>> referencePaths(
    const RobotModel& robot, int count, std::uint64_t seed,
    const ReferencePathOptions& options = {}, int* rejected_paths = nullptr);

/// The payload demonstration path: a depalletising lift. The arm is stretched out with the tool
/// pointing down (shoulder 0.3 rad below horizontal, elbow bent 0.1 rad: tool 0.34 m below the
/// mount and 0.88 m from the base axis) and the shoulder lifts it through horizontal to 1.1 rad
/// above (tool 0.65 m above the mount, 0.52 m out), base fixed. Three joint-space waypoints, tool
/// pointing down throughout the waypoints. This is the worst case for the
/// shoulder torque (gravity and inertia both have the full lever arm), so a payload makes the
/// torque limit bind. Throws std::runtime_error if a waypoint is outside the model's limits.
[[nodiscard]] std::vector<JointVector> payloadDemoPath(const RobotModel& robot);

/// Largest ratio |value| / limit over every 1 kHz sample of a trajectory.
struct LimitCheck {
  int samples = 0;
  double max_velocity_ratio = 0;      ///< max |qd_j| / v_j
  double max_acceleration_ratio = 0;  ///< max |qdd_j| / a_j
  double max_torque_ratio = 0;        ///< max |RNEA_j(q, qd, qdd)| / tau_max_j (our RNEA)
  int worst_torque_joint = -1;
  double max_position_violation = 0;    ///< rad beyond the joint limits (0 if inside)
  double max_feedforward_mismatch = 0;  ///< max |tau stored in the sample - RNEA| (consistency)
  [[nodiscard]] double maxRatio() const;
  [[nodiscard]] bool pass(double tolerance = 0.01) const {
    return samples > 0 && maxRatio() <= 1.0 + tolerance && max_position_violation <= 0.0;
  }
};

/// Recompute every sample's torque with `dynamics` (our RNEA) and compare all limits.
/// `torque_limits` are the limits TOPP-RA used (infinite entries skipped).
[[nodiscard]] LimitCheck checkLimits(const trajectory::SampledTrajectory& trajectory,
                                     const RobotModel& robot,
                                     const trajectory::KinematicLimits& limits,
                                     const JointVector& torque_limits,
                                     const dynamics::DynamicsModel& dynamics);

[[nodiscard]] std::string toJson(const LimitCheck& c);

}  // namespace amc::testing
