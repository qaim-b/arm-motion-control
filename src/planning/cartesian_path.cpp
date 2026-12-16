#include <algorithm>
#include <cmath>

#include <amc/collision/path_check.hpp>
#include <amc/core/so3.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/planning/cartesian_path.hpp>

namespace amc::planning {
namespace {

Pose interpolate(const Pose& a, const Pose& b, double t) {
  Pose out = Pose::Identity();
  out.translation() = a.translation() + t * (b.translation() - a.translation());
  const Vector3 w = logSO3(a.linear().transpose() * b.linear());  // body-frame rotation vector
  const double angle = w.norm();
  Matrix3 step = Matrix3::Identity();
  if (angle > 0.0) step = Eigen::AngleAxisd(t * angle, w / angle).toRotationMatrix();
  out.linear() = a.linear() * step;
  return out;
}

}  // namespace

const char* toString(CartesianStatus status) noexcept {
  switch (status) {
    case CartesianStatus::kSuccess:
      return "success";
    case CartesianStatus::kNoIkOnBranch:
      return "no IK on branch";
    case CartesianStatus::kDiscontinuous:
      return "discontinuous";
    case CartesianStatus::kNearSingular:
      return "near singular";
    case CartesianStatus::kOffLine:
      return "off the line";
    case CartesianStatus::kOutsideLimits:
      return "outside limits";
    case CartesianStatus::kCollision:
      return "collision";
  }
  return "?";
}

CartesianPath planCartesianLine(const collision::CollisionChecker& checker, const UrAnalyticIk& ik,
                                const JointVector& q_start, const Pose& world_T_tool_goal,
                                const CartesianOptions& options) {
  const RobotModel& robot = checker.robot();
  CartesianPath out;
  out.branch = ik.branchOf(q_start);
  out.waypoints.push_back(q_start);
  const auto fail = [&](CartesianStatus status, int step) {
    out.status = status;
    out.failed_step = step;
    return out;
  };
  const auto singular = [&](const JointVector& q) {
    const UrSingularityMeasures m = ik.singularity(q);
    return std::min({m.wrist, m.elbow, m.shoulder}) < options.min_singularity;
  };
  if (!robot.withinLimits(q_start)) return fail(CartesianStatus::kOutsideLimits, 0);
  if (singular(q_start)) return fail(CartesianStatus::kNearSingular, 0);

  const Pose start = toolPose(robot, q_start);
  const double distance = (world_T_tool_goal.translation() - start.translation()).norm();
  const double angle = logSO3(start.linear().transpose() * world_T_tool_goal.linear()).norm();
  const int steps =
      std::max(1, static_cast<int>(std::ceil(std::max(distance / options.max_linear_step,
                                                      angle / options.max_angular_step))));

  JointVector previous = q_start;
  for (int k = 1; k <= steps; ++k) {
    const double t = static_cast<double>(k) / steps;
    const Pose target = interpolate(start, world_T_tool_goal, t);
    const IkSolutions solutions = ik.solve(target);
    const IkSolution* match = nullptr;
    for (const IkSolution& s : solutions) {
      if (s.branch == out.branch && s.singular == 0) {
        match = &s;
        break;
      }
    }
    if (match == nullptr) return fail(CartesianStatus::kNoIkOnBranch, k);
    const JointVector q = nearestEquivalent(robot, match->q, previous);
    if (!robot.withinLimits(q)) return fail(CartesianStatus::kOutsideLimits, k);
    if ((q - previous).cwiseAbs().maxCoeff() > options.max_joint_step) {
      return fail(CartesianStatus::kDiscontinuous, k);
    }
    if (singular(q)) return fail(CartesianStatus::kNearSingular, k);
    // The robot moves linearly in joint space between samples: check the tool stays on the line.
    const Pose mid_target = interpolate(start, world_T_tool_goal, (k - 0.5) / steps);
    const Pose mid = toolPose(robot, JointVector(0.5 * (previous + q)));
    const double deviation = (mid.translation() - mid_target.translation()).norm();
    out.max_deviation = std::max(out.max_deviation, deviation);
    if (deviation > options.max_deviation) return fail(CartesianStatus::kOffLine, k);
    if (!collision::isEdgeCollisionFree(checker, previous, q, options.margin, k == 1)) {
      return fail(CartesianStatus::kCollision, k);
    }
    out.waypoints.push_back(q);
    previous = q;
  }
  out.status = CartesianStatus::kSuccess;
  return out;
}

}  // namespace amc::planning
