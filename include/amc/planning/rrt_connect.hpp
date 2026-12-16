#pragma once
// RRT-Connect in joint space (M3): Kuffner and LaValle, "RRT-Connect: An efficient approach to
// single-query path planning", ICRA 2000.
//
// Two trees grow towards each other: one from the start, one from the goal set (every valid goal
// is a root of the goal tree, so the planner plans to the set, not to one goal). Each iteration
//   1. samples q_rand uniformly inside the joint limits,
//   2. EXTENDs tree A one step (at most `step` rad, Euclidean) from its nearest node towards it,
//   3. CONNECTs tree B greedily towards the new node (repeated EXTENDs until blocked or reached),
//   4. swaps A and B.
// A path is found when CONNECT reaches the node. Every tree edge is accepted only if
// collision::isEdgeCollisionFree(margin) holds, so every returned edge is collision-free with the
// guarantee of path_check.hpp, and every waypoint has clearance > margin.
//
// Preference for the goal closest to the start: before growing trees the planner tries the
// straight edge start -> goal for each goal in order of increasing joint-space distance and
// returns the first one that is free.
//
// Determinism: all randomness comes from Random(seed) (random.hpp); nearest-neighbour ties go to
// the lower index. The same inputs and seed give the same path, unless the wall-clock time limit
// stops the run (then the result is a timeout, never a different path).

#include <cstdint>
#include <span>
#include <vector>

#include <amc/collision/collision_checker.hpp>
#include <amc/core/types.hpp>

namespace amc::planning {

struct RrtConnectOptions {
  double step = 0.4;        ///< rad, max joint-space (Euclidean) length of one extension
  double margin = 0.01;     ///< m, required clearance at edge samples (path_check.hpp)
  double time_limit = 1.0;  ///< s, wall clock
  int max_iterations = 1'000'000;
  std::uint64_t seed = 0;
  bool try_direct_first = true;  ///< straight start -> goal edges, nearest goal first
  bool record_tree = false;      ///< copy both trees' edges into PlanResult::tree (visualisation)
};

enum class PlanStatus : std::uint8_t {
  kSuccess = 0,
  kInvalidStart,  ///< start outside the limits or within `margin` of a collision
  kNoValidGoal,   ///< every goal is outside the limits or within `margin` of a collision
  kTimeout,
  kIterationLimit,
};
[[nodiscard]] const char* toString(PlanStatus status) noexcept;

/// One tree edge, parent -> child (record_tree).
struct TreeEdge {
  int tree = 0;  ///< 0 = start tree, 1 = goal tree
  JointVector parent = JointVector::Zero();
  JointVector child = JointVector::Zero();
};

struct PlanResult {
  PlanStatus status = PlanStatus::kTimeout;
  std::vector<JointVector> path;  ///< start, ..., goal; consecutive waypoints = checked edges
  int goal_index = -1;            ///< index into `goals` of the goal reached
  int iterations = 0;
  int tree_nodes = 0;          ///< nodes in both trees together
  bool direct = false;         ///< solved by a straight start -> goal edge
  double planning_time = 0.0;  ///< s
  std::vector<TreeEdge> tree;  ///< both trees' edges when options.record_tree (else empty)
  [[nodiscard]] bool success() const noexcept { return status == PlanStatus::kSuccess; }
};

[[nodiscard]] PlanResult planRrtConnect(const collision::CollisionChecker& checker,
                                        const JointVector& start,
                                        std::span<const JointVector> goals,
                                        const RrtConnectOptions& options = {});

/// Sum of Euclidean joint-space edge lengths (rad).
[[nodiscard]] double pathLength(std::span<const JointVector> path) noexcept;

}  // namespace amc::planning
