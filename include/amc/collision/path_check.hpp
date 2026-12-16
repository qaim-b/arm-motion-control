#pragma once
// Collision checking of motions (M2 edges, M3 paths).
//
// Edge check with a guarantee (isEdgeCollisionFree). Let D(dq) = sum_i R_i |dq_i| be the
// checker's displacement bound (collision_checker.hpp). The straight edge a -> b is split into
// n = ceil(D(b - a) / (2 margin)) equal steps, and each of the n + 1 samples must have every
// checked pair farther apart than `margin`. Any configuration on the edge is within half a step
// of a sample, i.e. no point (and no point relative to another robot part) has moved more than
// D(b - a) / (2n) <= margin from where it was at that sample, so every distance stays > 0 along
// the whole edge (proof in docs/notes/M2-collision.md). Samples are visited coarse to fine
// (midpoint first) so that colliding edges are rejected early.
//
// Path check (checkPath / isPathCollisionFree): samples a path so that D between consecutive
// samples is at most `resolution` (the "dense 1 mm check" uses 1e-3 m) and requires distance
// > margin at every sample.
//   * Waypoint list: each straight segment is sampled uniformly; with margin >= resolution / 2
//     this is the same guarantee as above, with margin 0 it is a dense check.
//   * Function q(s): adaptive steps so that D(q(s_{k+1}) - q(s_k)) <= resolution (chord). For a
//     curved q(s) the motion between samples is longer than the chord by a second-order term,
//     so this is a dense check, not a proof, unless the margin covers that term.

#include <functional>
#include <limits>
#include <span>

#include <amc/collision/collision_checker.hpp>
#include <amc/core/types.hpp>

namespace amc::collision {

/// Number of equal steps used for edge a -> b at this margin (>= 1).
[[nodiscard]] int edgeStepCount(const CollisionChecker& checker, const JointVector& a,
                                const JointVector& b, double margin) noexcept;

/// Guaranteed edge check (see above). margin must be > 0. If check_start is false the sample at
/// `a` is assumed valid (e.g. it is already a tree node).
[[nodiscard]] bool isEdgeCollisionFree(const CollisionChecker& checker, const JointVector& a,
                                       const JointVector& b, double margin,
                                       bool check_start = true) noexcept;

struct PathCheckOptions {
  double resolution = 1e-3;        ///< m, max displacement bound between consecutive samples
  double margin = 0.0;             ///< m, required clearance at every sample
  bool compute_clearance = false;  ///< also report the smallest clearance (slower)
  long max_samples = 50'000'000;   ///< safety stop
};

struct PathCheckResult {
  bool collision_free = true;
  long samples = 0;
  /// Smallest signed clearance over all samples (only if compute_clearance).
  double min_clearance = std::numeric_limits<double>::infinity();
  /// Path parameter of the first sample in collision (NaN if none). For waypoint lists the
  /// parameter is the fractional waypoint index.
  double first_collision_s = std::numeric_limits<double>::quiet_NaN();
};

/// Piecewise-linear path through `waypoints`.
[[nodiscard]] PathCheckResult checkPath(const CollisionChecker& checker,
                                        std::span<const JointVector> waypoints,
                                        const PathCheckOptions& options = {});

/// Any path q(s), s in [s0, s1] (for example a spline).
[[nodiscard]] PathCheckResult checkPath(const CollisionChecker& checker,
                                        const std::function<JointVector(double)>& q_of_s, double s0,
                                        double s1, const PathCheckOptions& options = {});

[[nodiscard]] inline bool isPathCollisionFree(const CollisionChecker& checker,
                                              std::span<const JointVector> waypoints,
                                              const PathCheckOptions& options = {}) {
  return checkPath(checker, waypoints, options).collision_free;
}

[[nodiscard]] inline bool isPathCollisionFree(const CollisionChecker& checker,
                                              const std::function<JointVector(double)>& q_of_s,
                                              double s0, double s1,
                                              const PathCheckOptions& options = {}) {
  return checkPath(checker, q_of_s, s0, s1, options).collision_free;
}

}  // namespace amc::collision
