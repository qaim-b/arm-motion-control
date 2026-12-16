#pragma once
// Goal sets from analytic IK (M3).
//
// A tool pose has up to 8 IK solutions (shoulder x elbow x wrist branches), and a box can be
// grasped from the top at several yaw angles (a rectangular top face looks the same after a
// half turn, and a round suction cup does not care about yaw at all, so quarter turns are all
// valid grasps). Each (pose, branch) pair that is inside the joint limits, away from
// singularities and collision-free is one goal configuration; the planner plans to the whole set.

#include <span>
#include <vector>

#include <amc/collision/collision_checker.hpp>
#include <amc/core/types.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/sim/scenario.hpp>

namespace amc::planning {

struct GoalCandidate {
  JointVector q = JointVector::Zero();
  IkBranch branch;
  int pose_index = 0;     ///< index into the pose list (e.g. which yaw)
  double distance = 0.0;  ///< |q - reference| (rad)
};

struct GoalSetOptions {
  double min_singularity = 0.02;  ///< all three UrSingularityMeasures at least this
  double margin = 0.01;           ///< m, clearance the goal must have (< 0: skip the check)
};

/// All IK solutions of the poses that are inside the limits, non-singular and collision-free,
/// each as the 2 pi copy nearest to `reference`, sorted by distance to `reference`.
[[nodiscard]] std::vector<GoalCandidate> goalSet(const collision::CollisionChecker& checker,
                                                 const UrAnalyticIk& ik,
                                                 std::span<const Pose> world_T_tool,
                                                 const JointVector& reference,
                                                 const GoalSetOptions& options = {});

/// `n` top-down suction grasps of a box, rotated by k * 2 pi / n (k = 0..n-1) about the box's
/// z axis: tool z points down, tool x = box x rotated by the yaw. `clearance` lifts the TCP
/// above the top face.
[[nodiscard]] std::vector<Pose> yawSymmetricTopDownGrasps(const sim::BoxSpec& box, int n = 4,
                                                          double clearance = 0.0);

}  // namespace amc::planning
