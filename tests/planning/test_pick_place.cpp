// Pick-place sequencer. ctest plans a 4-box scenario (Debug/sanitizer friendly); the PLAN's
// full 12-box sequence on 20 seeds runs in bench/m3_sequence.

#include <iostream>

#include <gtest/gtest.h>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/planning/pick_place.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

#include "planning_checks.hpp"

namespace amc::planning {
namespace {

TEST(PickOrder, AlwaysTheHighestFreeBox) {
  sim::ScenarioConfig config;
  const sim::Simulation sim = sim::Simulation::create(config);
  const sim::Scenario& s = sim.scenario();
  const std::vector<int> order = pickOrder(s);
  ASSERT_EQ(order.size(), s.boxes.size());
  std::vector<bool> gone(s.boxes.size(), false);
  for (int box : order) {
    const sim::BoxSpec& b = s.boxes[static_cast<std::size_t>(box)];
    for (std::size_t j = 0; j < s.boxes.size(); ++j) {
      if (gone[j] || static_cast<int>(j) == box) continue;
      EXPECT_LE(s.boxes[j].topCenter().z(), b.topCenter().z() + 1e-12);  // nothing higher left
      EXPECT_FALSE(s.boxes[j].column == b.column && s.boxes[j].layer > b.layer);  // uncovered
    }
    gone[static_cast<std::size_t>(box)] = true;
  }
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
        // Box (via the grasp) at the place pose: bottom 2 mm above the belt.
        const Pose box = end * b.tool_T_box;
        EXPECT_LE((box.translation() - b.place_pose.translation()).norm(), 1e-9);
        const double bottom = box.translation().z() - 0.5 * spec.size.z();
        EXPECT_NEAR(bottom - sim.scenario().cell.place_top.translation().z(), 0.002, 1e-9);
      }
    }
  }
}

}  // namespace
}  // namespace amc::planning
