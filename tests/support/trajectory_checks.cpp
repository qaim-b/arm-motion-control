#include "trajectory_checks.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>

#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/sim/simulation.hpp>
#include <amc/trajectory/spline_path.hpp>

namespace amc::testing {
namespace {

std::string num(double v) {
  std::ostringstream s;
  s << std::setprecision(6) << v;
  return s.str();
}

class Uniform {
 public:
  explicit Uniform(std::uint64_t seed) : engine_(seed) {}
  double unit() { return static_cast<double>(engine_() >> 11U) * 0x1.0p-53; }
  double in(double lo, double hi) { return lo + (hi - lo) * unit(); }

 private:
  std::mt19937_64 engine_;
};

struct PoseParams {
  double r = 0;
  double theta = 0;
  double z = 0;
  double yaw = 0;
};

PoseParams randomParams(Uniform& rng, const ReferencePathOptions& o) {
  // One statement per draw: argument evaluation order is unspecified.
  PoseParams p;
  p.r = rng.in(o.min_radius, o.max_radius);
  p.theta = rng.in(-kPi, kPi);
  p.z = rng.in(o.min_height, o.max_height);
  p.yaw = rng.in(-kPi, kPi);
  return p;
}

// Tool pose: position from (r, theta, z), z axis within max_tilt of straight down, given yaw.
Pose toolPose(Uniform& rng, const ReferencePathOptions& o, const PoseParams& p) {
  const double r = p.r;
  const double theta = p.theta;
  const double z = p.z;
  const double yaw = p.yaw;
  const double tilt = o.max_tilt * std::sqrt(rng.unit());
  const double tilt_dir = rng.in(-kPi, kPi);
  const Vector3 tilt_axis(std::cos(tilt_dir), std::sin(tilt_dir), 0.0);
  Pose T = Pose::Identity();
  // Tool z down (rotate pi about x), then yaw about the tool z, then tilt in the world.
  T.linear() = Eigen::AngleAxisd(tilt, tilt_axis).toRotationMatrix() *
               Eigen::AngleAxisd(kPi, Vector3::UnitX()).toRotationMatrix() *
               Eigen::AngleAxisd(yaw, Vector3::UnitZ()).toRotationMatrix();
  T.translation() = Vector3(r * std::cos(theta), r * std::sin(theta), z);
  return T;
}

bool splineWithinLimits(const RobotModel& robot, const std::vector<JointVector>& waypoints) {
  const trajectory::SplinePath path(waypoints);
  for (int k = 0; k <= 2000; ++k) {
    if (!robot.withinLimits(path.q(k / 2000.0))) return false;
  }
  return true;
}

}  // namespace

std::vector<std::vector<JointVector>> referencePaths(const RobotModel& robot, int count,
                                                     std::uint64_t seed,
                                                     const ReferencePathOptions& o,
                                                     int* rejected_paths) {
  const UrAnalyticIk ik(robot);
  Uniform rng(seed);
  std::vector<std::vector<JointVector>> paths;
  int rejected = 0;
  while (static_cast<int>(paths.size()) < count) {
    const int n =
        o.min_waypoints + static_cast<int>(paths.size()) % (o.max_waypoints - o.min_waypoints + 1);
    std::vector<JointVector> waypoints;
    JointVector previous = sim::homeConfiguration();
    // kViaPoints: start and goal, the goal 0.5..pi away about the base.
    const PoseParams start = randomParams(rng, o);
    PoseParams goal = randomParams(rng, o);
    const double sweep = rng.in(0.5, kPi);
    goal.theta = start.theta + (rng.unit() < 0.5 ? -sweep : sweep);
    goal.yaw = start.yaw + rng.in(-1.5, 1.5);
    int attempts = 0;
    while (static_cast<int>(waypoints.size()) < n && attempts < 10000) {
      ++attempts;
      PoseParams target;
      if (o.style == ReferencePathOptions::Style::kUncorrelated) {
        target = randomParams(rng, o);
      } else {
        const int k = static_cast<int>(waypoints.size());
        const double f = static_cast<double>(k) / (n - 1);
        target.r = start.r + f * (goal.r - start.r);
        target.theta = start.theta + f * (goal.theta - start.theta);
        target.z = start.z + f * (goal.z - start.z);
        target.yaw = start.yaw + f * (goal.yaw - start.yaw);
        if (k > 0 && k < n - 1) {  // via point: detour
          target.r = std::clamp(target.r + rng.in(-0.1, 0.1), o.min_radius, o.max_radius);
          target.theta += rng.in(-0.15, 0.15);
          target.z = std::min(target.z + rng.in(0.05, 0.3), o.max_height);
          target.yaw += rng.in(-0.3, 0.3);
        }
      }
      const IkSolutions solutions = ik.solve(toolPose(rng, o, target));
      double best = std::numeric_limits<double>::infinity();
      JointVector chosen = JointVector::Zero();
      for (const IkSolution& sol : solutions) {
        if (!sol.within_limits || sol.singular != 0) continue;
        const JointVector q = nearestEquivalent(robot, sol.q, previous);
        if (!robot.withinLimits(q)) continue;
        const UrSingularityMeasures m = ik.singularity(q);
        if (m.wrist < o.min_singularity || m.elbow < o.min_singularity ||
            m.shoulder < o.min_singularity * 0.5) {
          continue;
        }
        const double d = (q - previous).norm();
        if (d < best) {
          best = d;
          chosen = q;
        }
      }
      if (!std::isfinite(best)) continue;
      if (!waypoints.empty() && best < o.min_step) continue;
      waypoints.push_back(chosen);
      previous = chosen;
    }
    if (static_cast<int>(waypoints.size()) == n && splineWithinLimits(robot, waypoints)) {
      paths.push_back(std::move(waypoints));
    } else {
      ++rejected;
    }
  }
  if (rejected_paths != nullptr) *rejected_paths = rejected;
  return paths;
}

std::vector<JointVector> payloadDemoPath(const RobotModel& robot) {
  // Joint-space waypoints: base fixed, elbow almost straight (0.1 rad), the shoulder lifts the
  // arm from 0.3 rad below horizontal to 1.1 rad above, and joint 4 keeps the tool pointing down
  // (q2 + q3 + q4 = -pi/2, q5 = -pi/2 on the UR5e).
  const auto lift = [](double shoulder) {
    constexpr double kElbow = 0.1;
    JointVector q;
    q << 0.0, shoulder, kElbow, -kPi / 2 - shoulder - kElbow, -kPi / 2, 0.0;
    return q;
  };
  std::vector<JointVector> out{lift(0.3), lift(-0.4), lift(-1.1)};
  for (const JointVector& q : out) {
    if (!robot.withinLimits(q)) throw std::runtime_error("payloadDemoPath: outside joint limits");
  }
  return out;
}

double LimitCheck::maxRatio() const {
  return std::max({max_velocity_ratio, max_acceleration_ratio, max_torque_ratio});
}

LimitCheck checkLimits(const trajectory::SampledTrajectory& trajectory, const RobotModel& robot,
                       const trajectory::KinematicLimits& limits, const JointVector& torque_limits,
                       const dynamics::DynamicsModel& dynamics) {
  LimitCheck c;
  c.samples = static_cast<int>(trajectory.points.size());
  const JointVector lower = robot.lowerLimits();
  const JointVector upper = robot.upperLimits();
  for (const trajectory::TrajectoryPoint& p : trajectory.points) {
    const JointVector tau = dynamics.inverseDynamics(p.q, p.qd, p.qdd);
    c.max_feedforward_mismatch =
        std::max(c.max_feedforward_mismatch, (tau - p.tau).cwiseAbs().maxCoeff());
    for (int j = 0; j < kNumJoints; ++j) {
      c.max_velocity_ratio = std::max(c.max_velocity_ratio, std::abs(p.qd[j]) / limits.velocity[j]);
      c.max_acceleration_ratio =
          std::max(c.max_acceleration_ratio, std::abs(p.qdd[j]) / limits.acceleration[j]);
      if (std::isfinite(torque_limits[j])) {
        const double r = std::abs(tau[j]) / torque_limits[j];
        if (r > c.max_torque_ratio) {
          c.max_torque_ratio = r;
          c.worst_torque_joint = j;
        }
      }
      c.max_position_violation =
          std::max({c.max_position_violation, lower[j] - p.q[j], p.q[j] - upper[j]});
    }
  }
  return c;
}

std::string toJson(const LimitCheck& c) {
  std::ostringstream s;
  s << "{\"samples\": " << c.samples << ", \"max_velocity_ratio\": " << num(c.max_velocity_ratio)
    << ", \"max_acceleration_ratio\": " << num(c.max_acceleration_ratio)
    << ", \"max_torque_ratio\": " << num(c.max_torque_ratio)
    << ", \"worst_torque_joint\": " << c.worst_torque_joint
    << ", \"max_position_violation_rad\": " << num(c.max_position_violation)
    << ", \"max_feedforward_mismatch_Nm\": " << num(c.max_feedforward_mismatch)
    << ", \"pass\": " << (c.pass() ? "true" : "false") << "}";
  return s.str();
}

}  // namespace amc::testing
