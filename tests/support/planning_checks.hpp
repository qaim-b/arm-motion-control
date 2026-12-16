#pragma once
// M3 acceptance helpers, shared by the GoogleTest suite and bench/m3_*:
//   * random collision-free start/goal queries in the cell;
//   * the dense 1 mm path check of a plan, segment by segment, each with its own scene.

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <amc/collision/collision_checker.hpp>
#include <amc/collision/path_check.hpp>
#include <amc/planning/pick_place.hpp>
#include <amc/sim/scenario.hpp>

namespace amc::testing {

struct Query {
  JointVector start;
  JointVector goal;
};

/// `n` queries with start and goal uniform inside the joint limits and clearance > margin
/// (rejection sampling; portable random stream).
[[nodiscard]] std::vector<Query> randomQueries(const collision::CollisionChecker& checker, int n,
                                               std::uint64_t seed, double margin);

/// Dense check of a waypoint path: samples every `resolution` metres of displacement bound,
/// margin 0, with clearance tracking.
[[nodiscard]] collision::PathCheckResult densePathCheck(const collision::CollisionChecker& checker,
                                                        std::span<const JointVector> path,
                                                        double resolution = 1e-3);

struct PlanCheck {
  int segments = 0;
  long waypoints = 0;
  long dense_samples = 0;
  int colliding_segments = 0;        ///< segments failing the dense 1 mm check (margin 0)
  double min_clearance = 1e9;        ///< m, over all dense samples
  int cartesian_branch_changes = 0;  ///< Cartesian segments whose waypoints change IK branch
  double max_cartesian_step = 0;     ///< rad, largest joint change between Cartesian waypoints
  int structure_errors = 0;          ///< wrong segment order / actions / missing items
  int placement_errors = 0;  ///< item off its board, too tall for it, in a taken spot, too close
  std::string first_error;
  [[nodiscard]] bool pass() const {
    return colliding_segments == 0 && cartesian_branch_changes == 0 && structure_errors == 0 &&
           placement_errors == 0;
  }
};

/// Re-check a pick-place plan: every segment densely with sceneChecker(...), Cartesian segments
/// on one branch, the segment structure (approach, descend+grasp, lift, transfer,
/// place+release, retreat per item, every item exactly once), and where the items end up: each
/// on a shelf level it fits (headroom), within its board, upright, 0-1 cm above it, one item per
/// spot and at least kShelfSpotGap from its neighbours.
[[nodiscard]] PlanCheck checkPickPlacePlan(const planning::PickPlacePlan& plan,
                                           const collision::CollisionChecker& cell,
                                           std::span<const int> box_ids,
                                           const sim::Scenario& scenario);

}  // namespace amc::testing
