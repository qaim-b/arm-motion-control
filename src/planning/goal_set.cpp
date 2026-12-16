#include <algorithm>

#include <amc/planning/goal_set.hpp>

namespace amc::planning {

std::vector<GoalCandidate> goalSet(const collision::CollisionChecker& checker,
                                   const UrAnalyticIk& ik, std::span<const Pose> world_T_tool,
                                   const JointVector& reference, const GoalSetOptions& options) {
  const RobotModel& robot = checker.robot();
  std::vector<GoalCandidate> out;
  for (std::size_t p = 0; p < world_T_tool.size(); ++p) {
    for (const IkSolution& s : ik.solve(world_T_tool[p])) {
      if (s.singular != 0) continue;
      const JointVector q = nearestEquivalent(robot, s.q, reference);
      if (!robot.withinLimits(q)) continue;
      const UrSingularityMeasures m = ik.singularity(q);
      if (std::min({m.wrist, m.elbow, m.shoulder}) < options.min_singularity) continue;
      if (options.margin >= 0.0 && !checker.isCollisionFree(q, options.margin)) continue;
      out.push_back({q, s.branch, static_cast<int>(p), (q - reference).norm()});
    }
  }
  std::stable_sort(out.begin(), out.end(), [](const GoalCandidate& a, const GoalCandidate& b) {
    return a.distance < b.distance;
  });
  return out;
}

std::vector<Pose> yawSymmetricTopDownGrasps(const sim::BoxSpec& box, int n, double clearance) {
  std::vector<Pose> out;
  const Pose base = box.topDownGrasp(clearance);
  for (int k = 0; k < n; ++k) {
    // Rotating about the tool z axis (= -box z) by -yaw equals rotating about box z by +yaw.
    const double yaw = kTwoPi * static_cast<double>(k) / static_cast<double>(n);
    Pose g = base;
    g.linear() = base.linear() * Eigen::AngleAxisd(-yaw, Vector3::UnitZ()).toRotationMatrix();
    out.push_back(g);
  }
  return out;
}

}  // namespace amc::planning
