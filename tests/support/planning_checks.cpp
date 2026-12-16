#include "planning_checks.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <string>
#include <vector>

#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/planning/random.hpp>

namespace amc::testing {

std::vector<Query> randomQueries(const collision::CollisionChecker& checker, int n,
                                 std::uint64_t seed, double margin) {
  planning::Random rng(seed);
  const JointVector lo = checker.robot().lowerLimits();
  const JointVector hi = checker.robot().upperLimits();
  const auto sampleFree = [&] {
    for (;;) {
      const JointVector q = rng.uniform(lo, hi);
      if (checker.isCollisionFree(q, margin)) return q;
    }
  };
  std::vector<Query> out;
  for (int i = 0; i < n; ++i) {
    Query q;
    q.start = sampleFree();
    q.goal = sampleFree();
    out.push_back(q);
  }
  return out;
}

collision::PathCheckResult densePathCheck(const collision::CollisionChecker& checker,
                                          std::span<const JointVector> path, double resolution) {
  collision::PathCheckOptions o;
  o.resolution = resolution;
  o.margin = 0.0;
  o.compute_clearance = true;
  return collision::checkPath(checker, path, o);
}

PlanCheck checkPickPlacePlan(const planning::PickPlacePlan& plan,
                             const collision::CollisionChecker& cell, std::span<const int> box_ids,
                             const sim::Scenario& scenario) {
  using planning::SegmentAction;
  using planning::SegmentKind;
  PlanCheck c;
  const UrAnalyticIk ik(cell.robot());
  const auto error = [&](const std::string& what) {
    ++c.structure_errors;
    if (c.first_error.empty()) c.first_error = what;
  };

  // Structure: 6 segments per box in this order, then an optional return.
  constexpr std::array<SegmentKind, 6> kOrder{SegmentKind::kApproach, SegmentKind::kDescend,
                                              SegmentKind::kLift,     SegmentKind::kTransfer,
                                              SegmentKind::kPlace,    SegmentKind::kRetreat};
  std::set<int> boxes;
  const std::size_t per_box = kOrder.size();
  const std::size_t box_segments = scenario.boxes.size() * per_box;
  if (plan.segments.size() < box_segments) error("too few segments");
  for (std::size_t i = 0; i < plan.segments.size(); ++i) {
    const planning::PathSegment& s = plan.segments[i];
    if (i < box_segments) {
      if (s.kind != kOrder[i % per_box]) error("segment " + std::to_string(i) + " out of order");
      if (i % per_box == 0) boxes.insert(s.box);
      const SegmentAction expected = s.kind == SegmentKind::kDescend ? SegmentAction::kGrasp
                                     : s.kind == SegmentKind::kPlace ? SegmentAction::kRelease
                                                                     : SegmentAction::kNone;
      if (s.action_at_end != expected) error("segment " + std::to_string(i) + " wrong action");
    } else if (s.kind != SegmentKind::kReturn) {
      error("unexpected trailing segment");
    }
    if (i > 0 && plan.segments[i - 1].waypoints.back() != s.waypoints.front()) {
      error("segment " + std::to_string(i) + " does not start where the previous one ended");
    }
  }
  if (boxes.size() != scenario.boxes.size()) error("not every item is picked exactly once");

  // Where the items end up (independent of how the sequencer chose the spot).
  const auto misplaced = [&](const std::string& what) {
    ++c.placement_errors;
    if (c.first_error.empty()) c.first_error = what;
  };
  struct Placed {
    int level;
    int spot;
    double x;       // centre along the level's width
    double across;  // extent along the width
  };
  std::vector<Placed> placed;
  for (const planning::BoxPlan& b : plan.boxes) {
    const sim::BoxSpec& item = scenario.boxes.at(static_cast<std::size_t>(b.box));
    if (b.place_level < 0 || b.place_level >= static_cast<int>(scenario.cell.shelves.size())) {
      misplaced(item.name + ": no shelf level");
      continue;
    }
    const sim::ShelfLevel& level = scenario.cell.shelves[static_cast<std::size_t>(b.place_level)];
    if (b.place_spot < 0 || b.place_spot >= static_cast<int>(level.spots.size())) {
      misplaced(item.name + ": no spot");
      continue;
    }
    const Pose local = level.top.inverse() * b.place_pose;
    const Matrix3 R = local.linear();
    // Upright and turned by a quarter turn: the item's axes are the level's, up to order and sign.
    const bool upright = std::abs(R(2, 2) - 1.0) < 1e-9;
    const bool quarter = std::abs(std::abs(R(0, 0)) - 1.0) < 1e-9 || std::abs(R(0, 0)) < 1e-9;
    if (!upright || !quarter) misplaced(item.name + ": not upright on a quarter turn");
    const double across = std::abs(R(0, 0)) > 0.5 ? item.size.x() : item.size.y();
    const double depth = std::abs(R(0, 0)) > 0.5 ? item.size.y() : item.size.x();
    const Vector3 p = local.translation();
    const double bottom = p.z() - 0.5 * item.size.z();
    if (bottom < 0.0 || bottom > 0.01) misplaced(item.name + ": not resting on its board");
    if (std::abs(p.x()) + 0.5 * across > level.half_width + 1e-9 ||
        std::abs(p.y()) + 0.5 * depth > level.half_depth + 1e-9) {
      misplaced(item.name + ": off its board");
    }
    if (item.size.z() > level.maxItemHeight()) misplaced(item.name + ": too tall for its level");
    for (const Placed& other : placed) {
      if (other.level != b.place_level) continue;
      if (other.spot == b.place_spot) misplaced(item.name + ": spot already taken");
      if (std::abs(other.x - p.x()) - 0.5 * (other.across + across) < sim::kShelfSpotGap - 1e-9) {
        misplaced(item.name + ": too close to its neighbour");
      }
    }
    placed.push_back({b.place_level, b.place_spot, p.x(), across});
  }

  for (const planning::PathSegment& s : plan.segments) {
    ++c.segments;
    c.waypoints += static_cast<long>(s.waypoints.size());
    const collision::CollisionChecker checker =
        planning::sceneChecker(cell, box_ids, scenario, s.scene);
    const collision::PathCheckResult r = densePathCheck(checker, s.waypoints);
    c.dense_samples += r.samples;
    c.min_clearance = std::min(c.min_clearance, r.min_clearance);
    if (!r.collision_free) {
      ++c.colliding_segments;
      if (c.first_error.empty()) {
        c.first_error = std::string("collision in ") + planning::toString(s.kind) + " of box " +
                        std::to_string(s.box);
      }
    }
    if (s.cartesian) {
      const IkBranch branch = ik.branchOf(s.waypoints.front());
      bool changes = false;
      for (std::size_t k = 1; k < s.waypoints.size(); ++k) {
        changes = changes || !(ik.branchOf(s.waypoints[k]) == branch);
        c.max_cartesian_step = std::max(
            c.max_cartesian_step, (s.waypoints[k] - s.waypoints[k - 1]).cwiseAbs().maxCoeff());
      }
      if (changes) ++c.cartesian_branch_changes;
    }
  }
  return c;
}

}  // namespace amc::testing
