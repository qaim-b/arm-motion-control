#pragma once
// Straight-line Cartesian moves on one IK branch (M3): approach, descend, lift, retreat.
//
// The tool moves on the straight line from its pose at q_start to a target pose (position
// linear, orientation along the geodesic R(t) = R0 exp(t log(R0^T R1))), sampled every
// max_linear_step / max_angular_step. At every sample the analytic IK solution on the branch of
// q_start (UrAnalyticIk::branchOf) is taken, as the 2 pi copy nearest the previous sample. The
// branch label changes only through a singularity, so a fixed label plus these checks keeps the
// motion on one continuous solution:
//   continuity   every joint moves at most max_joint_step between samples;
//   singularity  all three singularity measures stay >= min_singularity (no branch switch);
//   straightness the tool at the joint-space midpoint of each step is within max_deviation of
//                the line (the robot moves linearly in joint space between samples);
//   limits       every sample is inside the joint limits;
//   collision    every step passes isEdgeCollisionFree(margin).
// Consecutive waypoints are therefore guaranteed collision-free edges, like planner edges.

#include <cstdint>
#include <vector>

#include <amc/collision/collision_checker.hpp>
#include <amc/core/types.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>

namespace amc::planning {

struct CartesianOptions {
  double max_linear_step = 0.005;  ///< m between IK samples
  double max_angular_step = 0.02;  ///< rad between IK samples
  double max_joint_step = 0.1;     ///< rad, continuity check
  double min_singularity = 0.02;   ///< |sin q5|, |sin elbow| and shoulder |x1(W)| (m)
  double max_deviation = 1e-3;     ///< m, tool position off the line at step midpoints
  double margin = 0.003;           ///< m, edge-check margin
};

enum class CartesianStatus : std::uint8_t {
  kSuccess = 0,
  kNoIkOnBranch,   ///< some sample has no IK solution on the start branch
  kDiscontinuous,  ///< a joint jumps more than max_joint_step
  kNearSingular,
  kOffLine,  ///< deviation from the straight line above max_deviation
  kOutsideLimits,
  kCollision,
};
[[nodiscard]] const char* toString(CartesianStatus status) noexcept;

struct CartesianPath {
  CartesianStatus status = CartesianStatus::kSuccess;
  std::vector<JointVector> waypoints;  ///< q_start, ..., q at the target (on success)
  IkBranch branch;
  double max_deviation = 0.0;  ///< m, largest midpoint deviation seen
  int failed_step = -1;        ///< sample index that failed
  [[nodiscard]] bool success() const noexcept { return status == CartesianStatus::kSuccess; }
};

/// Straight line from the tool pose at q_start to world_T_tool_goal.
[[nodiscard]] CartesianPath planCartesianLine(const collision::CollisionChecker& checker,
                                              const UrAnalyticIk& ik, const JointVector& q_start,
                                              const Pose& world_T_tool_goal,
                                              const CartesianOptions& options = {});

}  // namespace amc::planning
