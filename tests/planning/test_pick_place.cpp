// Pick-place sequencer. ctest plans a 4-item scenario (Debug/sanitizer friendly); the PLAN's
// full sequence on 20 seeds runs in bench/m3_sequence.

#include <iostream>

#include <gtest/gtest.h>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/planning/pick_place.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

#include "planning_checks.hpp"

namespace amc::planning {
namespace {

TEST(PickOrder, AlwaysTheTallestItemLeft) {
  sim::ScenarioConfig config;
  const sim::Simulation sim = sim::Simulation::create(config);
  const sim::Scenario& s = sim.scenario();
  const std::vector<int> order = pickOrder(s);
  ASSERT_EQ(order.size(), s.boxes.size());
  std::vector<bool> gone(s.boxes.size(), false);
  for (int box : order) {
    const sim::BoxSpec& b = s.boxes[static_cast<std::size_t>(box)];
    EXPECT_FALSE(gone[static_cast<std::size_t>(box)]);
    for (std::size_t j = 0; j < s.boxes.size(); ++j) {
      if (gone[j] || static_cast<int>(j) == box) continue;
      EXPECT_LE(s.boxes[j].topCenter().z(), b.topCenter().z() + 1e-12);  // nothing taller left
    }
    gone[static_cast<std::size_t>(box)] = true;
  }
}

// Heavy items go on the lowest shelf they fit, light ones on the highest; tall items only fit
// the shelf with the headroom.
TEST(ShelfChoice, HeavyLowLightHighTallOnlyWhereTheyFit) {
  sim::ScenarioConfig config;
  const sim::Simulation sim = sim::Simulation::create(config);
  sim::Scenario s = sim.scenario();
  ASSERT_EQ(s.cell.shelves.size(), 2U);
  s.boxes.resize(3);
  s.boxes[0].size = Vector3(0.17, 0.10, 0.06);  // flat and heavy (rice)
  s.boxes[0].mass = 1.0;
  s.boxes[1].size = Vector3(0.13, 0.075, 0.075);  // flat and light (tea)
  s.boxes[1].mass = 0.15;
  s.boxes[2].size = Vector3(0.07, 0.07, 0.20);  // tall and heavy (milk)
  s.boxes[2].mass = 1.05;
  EXPECT_EQ(shelfPreference(s, 0, 0.45), (std::vector<int>{0, 1}));
  EXPECT_EQ(shelfPreference(s, 1, 0.45), (std::vector<int>{1, 0}));
  EXPECT_EQ(shelfPreference(s, 2, 0.45), (std::vector<int>{1}));
}

TEST(PickPlace, FourBoxSequencePlansAndPassesTheDenseCheck) {
  sim::ScenarioConfig config;
  config.n_boxes = 4;
  const sim::Simulation sim = sim::Simulation::create(config);
  const sim::CellCollisionModel cell = sim::makeCellCollisionModel(sim.model(), sim.scenario());
  PickPlaceOptions options;
  options.rrt.time_limit = 120.0;  // Debug / sanitizer builds
  const PickPlacePlan plan = planPickPlace(cell.checker, cell.box_ids, sim.scenario(), options);
  ASSERT_TRUE(plan.success) << plan.failure;
  EXPECT_EQ(plan.segments.size(), 4U * 6U + 1U);
  EXPECT_EQ(plan.segments.front().waypoints.front(), sim::homeConfiguration());
  EXPECT_EQ(plan.segments.back().waypoints.back(), sim::homeConfiguration());

  const testing::PlanCheck check =
      testing::checkPickPlacePlan(plan, cell.checker, cell.box_ids, sim.scenario());
  EXPECT_TRUE(check.pass()) << check.first_error;
  EXPECT_GT(check.min_clearance, 0.0);
  std::cout << plan.segments.size() << " segments, " << check.waypoints << " waypoints, "
            << check.dense_samples << " dense samples, min clearance " << check.min_clearance
            << " m, planned in " << plan.planning_time << " s\n";

  const RobotModel& robot = cell.checker.robot();
  for (const BoxPlan& b : plan.boxes) {
    const sim::BoxSpec& spec = sim.scenario().boxes[static_cast<std::size_t>(b.box)];
    EXPECT_GE(b.pick_candidates, 1);
    EXPECT_GE(b.place_candidates, 1);
    // The grasp segment ends with the TCP on the top face centre, tool pointing down.
    for (const PathSegment& s : plan.segments) {
      if (s.box != b.box) continue;
      const Pose end = toolPose(robot, s.waypoints.back());
      if (s.kind == SegmentKind::kDescend) {
        EXPECT_LE((end.translation() - spec.topCenter()).norm(), 1e-9);
        EXPECT_LE(((end * b.tool_T_box).translation() - spec.pose.translation()).norm(), 1e-9);
      }
      if (s.kind == SegmentKind::kPlace) {
        // Item (via the grasp) at the place pose: bottom 2 mm above its shelf board.
        const Pose box = end * b.tool_T_box;
        EXPECT_LE((box.translation() - b.place_pose.translation()).norm(), 1e-9);
        const double bottom = box.translation().z() - 0.5 * spec.size.z();
        const sim::ShelfLevel& level =
            sim.scenario().cell.shelves.at(static_cast<std::size_t>(b.place_level));
        EXPECT_NEAR(bottom - level.top.translation().z(), 0.002, 1e-9);
      }
    }
  }
}

}  // namespace
}  // namespace amc::planning
