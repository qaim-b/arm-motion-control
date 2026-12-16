#pragma once
// Path shortcutting (M3): random shortcuts and partial-joint shortcuts.
//
// Random shortcut: pick two points p(u) < p(v) on the path (by joint-space arc length). If the
// straight edge p(u) -> p(v) is collision-free (isEdgeCollisionFree, same margin as the planner)
// replace the part of the path between them by that edge. The result is never longer.
//
// Partial shortcut (Geraerts and Overmars, "Creating high-quality paths for motion planning",
// IJRR 2007): pick u < v and one joint j. Between u and v, joint j is replaced by the linear
// interpolation (in arc length) from p(u)_j to p(v)_j; the other joints keep their old motion.
// Accepted if every new edge is collision-free and the section gets shorter. This removes the
// detours of a single joint that a full shortcut cannot remove because other joints still need
// them.
//
// Deterministic for a seed (random.hpp).

#include <cstdint>
#include <limits>
#include <vector>

#include <amc/collision/collision_checker.hpp>
#include <amc/core/types.hpp>

namespace amc::planning {

struct ShortcutOptions {
  int iterations = 150;              ///< shortcut attempts
  double partial_probability = 0.3;  ///< share of attempts that are partial-joint shortcuts
  double margin = 0.01;              ///< m, edge-check margin (same meaning as RrtConnectOptions)
  double time_limit = std::numeric_limits<double>::infinity();  ///< s
  std::uint64_t seed = 0;
};

struct ShortcutStats {
  int attempts = 0;
  int accepted_full = 0;
  int accepted_partial = 0;
  double length_before = 0.0;  ///< rad (pathLength)
  double length_after = 0.0;
  double time = 0.0;  ///< s
};

/// Shortcut a collision-free waypoint path (first and last waypoints are kept).
[[nodiscard]] std::vector<JointVector> shortcutPath(const collision::CollisionChecker& checker,
                                                    std::vector<JointVector> path,
                                                    const ShortcutOptions& options = {},
                                                    ShortcutStats* stats = nullptr);

}  // namespace amc::planning
