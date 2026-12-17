// Fetch planner (planning/fetch.hpp): every item of the standard kitchen, from its shelf spot to
// a handover spot, planned and re-checked densely, segment by segment, in its own scene.

#include <iostream>

#include <gtest/gtest.h>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/planning/fetch.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/kitchen.hpp>
#include <amc/sim/simulation.hpp>

#include "planning_checks.hpp"

namespace amc::planning {
namespace {

struct KitchenFixture : ::testing::Test {
  KitchenFixture()
      : kitchen(sim::loadKitchen(sim::standardKitchenPath())),
        sim(sim::Simulation::create(kitchen)),
        cell(sim::makeCellCollisionModel(sim.model(), sim.scenario())) {
    options.rrt.time_limit = 120.0;  // Debug / sanitizer builds
  }
  sim::Kitchen kitchen;
  sim::Simulation sim;
  sim::CellCollisionModel cell;
  PickPlaceOptions options;
};

// Dense 1 mm check of every segment in its own scene, and the plan's shape.
void checkFetch(const PickPlacePlan& plan, const sim::CellCollisionModel& cell,
                const sim::Scenario& sc, int item, double& min_clearance) {
  ASSERT_EQ(plan.segments.size(), 7U);
  const std::array<SegmentKind, 7> kinds{
      SegmentKind::kApproach, SegmentKind::kDescend, SegmentKind::kLift,  SegmentKind::kTransfer,
      SegmentKind::kPlace,    SegmentKind::kRetreat, SegmentKind::kReturn};
  for (std::size_t i = 0; i < plan.segments.size(); ++i) {
    const PathSegment& s = plan.segments[i];
    EXPECT_EQ(s.kind, kinds[i]);
    if (i > 0) {
      EXPECT_LE((s.waypoints.front() - plan.segments[i - 1].waypoints.back()).norm(), 1e-9);
    }
    const collision::CollisionChecker checker =
        sceneChecker(cell.checker, cell.box_ids, sc, s.scene);
    const collision::PathCheckResult r = testing::densePathCheck(checker, s.waypoints);
    EXPECT_TRUE(r.collision_free) << sc.boxes[static_cast<std::size_t>(item)].name << " segment "
                                  << toString(s.kind);
    min_clearance = std::min(min_clearance, r.min_clearance);
  }
  EXPECT_EQ(plan.segments[1].action_at_end, SegmentAction::kGrasp);
  EXPECT_EQ(plan.segments[4].action_at_end, SegmentAction::kRelease);
  ASSERT_EQ(plan.boxes.size(), 1U);
  const BoxPlan& b = plan.boxes[0];
  const sim::BoxSpec& spec = sc.boxes[static_cast<std::size_t>(item)];
  const RobotModel& robot = cell.checker.robot();
  // Grasp on the item's top face; release with the item 2 mm above the counter top.
  const Pose grasp = toolPose(robot, plan.segments[1].waypoints.back());
  EXPECT_LE((grasp.translation() - spec.topCenter()).norm(), 1e-9);
  const Pose released = toolPose(robot, plan.segments[4].waypoints.back()) * b.tool_T_box;
  EXPECT_LE((released.translation() - b.place_pose.translation()).norm(), 1e-9);
  EXPECT_NEAR(
      released.translation().z() - 0.5 * spec.size.z() - sc.cell.counter_top.translation().z(),
      0.002, 1e-9);
  EXPECT_NEAR(released.linear()(2, 2), 1.0, 1e-9);
}

TEST_F(KitchenFixture, EveryItemCanBeFetched) {
  const sim::Scenario& sc = sim.scenario();
  double min_clearance = 1e9;
  for (int item = 0; item < static_cast<int>(sc.boxes.size()); ++item) {
    const PickPlacePlan plan =
        planFetch(cell.checker, cell.box_ids, sc, item, kitchen.handover, options);
    ASSERT_TRUE(plan.success) << sc.boxes[static_cast<std::size_t>(item)].name << ": "
                              << plan.failure;
    checkFetch(plan, cell, sc, item, min_clearance);
    EXPECT_EQ(plan.segments.front().waypoints.front(), sim::homeConfiguration());
    EXPECT_EQ(plan.segments.back().waypoints.back(), sim::homeConfiguration());
    std::cout << sc.boxes[static_cast<std::size_t>(item)].name << ": handover "
              << plan.boxes[0].place_spot << ", " << plan.boxes[0].pick_candidates << " grasp and "
              << plan.boxes[0].place_candidates << " release candidates, " << plan.planning_time
              << " s\n";
  }
  EXPECT_GT(min_clearance, 0.0);
  std::cout << "min clearance " << min_clearance << " m\n";
}

// Two fetches in a row: the first item stays on the first handover spot, so the second item
// goes to the next one.
TEST_F(KitchenFixture, AnOccupiedHandoverSpotIsSkipped) {
  const sim::Scenario& sc = sim.scenario();
  const int first = sim::findItem(kitchen, "rice");
  const int second = sim::findItem(kitchen, "tea");
  const PickPlacePlan a =
      planFetch(cell.checker, cell.box_ids, sc, first, kitchen.handover, options);
  ASSERT_TRUE(a.success) << a.failure;
  EXPECT_EQ(a.boxes[0].place_spot, 0);
  SceneState world;
  world.removed_boxes.push_back(first);
  world.placed.push_back({first, a.boxes[0].place_pose});
  const collision::CollisionChecker base = sceneChecker(cell.checker, cell.box_ids, sc, world);
  const PickPlacePlan b = planFetch(base, cell.box_ids, sc, second, kitchen.handover, options);
  ASSERT_TRUE(b.success) << b.failure;
  EXPECT_NE(b.boxes[0].place_spot, 0);
}

}  // namespace
}  // namespace amc::planning
