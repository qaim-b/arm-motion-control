// The scenario generator enforces the literal PLAN.md rule "every box within the UR5e's 850 mm
// reach" (grasp point within 0.85 m of the shoulder) and, in Simulation::create, the stronger
// practical rule topDownGraspAcceptor(): a top-down suction grasp of every box has an analytic
// IK solution inside the joint limits and away from singularities. This test generates 100
// seeds with that acceptor and re-checks the property with its own grasp-pose code.

#include <algorithm>
#include <iostream>

#include <gtest/gtest.h>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/sim/simulation.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace amc {
namespace {

Pose topDownGrasp(const sim::BoxSpec& box) {
  Pose grasp = Pose::Identity();
  grasp.translation() = box.topCenter();
  const Vector3 x = box.pose.linear().col(0);
  const Vector3 z(0, 0, -1);  // tool z (suction direction) points down
  grasp.linear().col(0) = x;
  grasp.linear().col(1) = z.cross(x);
  grasp.linear().col(2) = z;
  return grasp;
}

TEST(CellReach, EveryBoxHasANonSingularTopDownGraspForManySeeds) {
  testing::MujocoReference cell(testing::cellXmlPath());
  const sim::CellGeometry geometry = sim::readCellGeometry(cell.model());
  const RobotModel robot = RobotModel::fromMujoco(cell.model());
  const UrAnalyticIk ik(robot);
  // Same acceptor as Simulation::create; the check below is an independent re-implementation.
  const sim::BoxAcceptor accept = sim::topDownGraspAcceptor(robot);

  double worst_elbow = 1.0;
  double worst_wrist = 1.0;
  double worst_shoulder = 1.0;
  int redraws = 0;
  for (std::uint64_t seed = 0; seed < 100; ++seed) {
    sim::ScenarioConfig config;
    config.seed = seed;
    const sim::Scenario scenario = sim::generateScenario(config, geometry, accept);
    redraws += scenario.redraws;
    for (const sim::BoxSpec& box : scenario.boxes) {
      const Pose target = topDownGrasp(box);
      double best_margin = -1;
      UrSingularityMeasures best{};
      for (const IkSolution& s : ik.solve(target)) {
        if (!s.within_limits) continue;
        const UrSingularityMeasures m = ik.singularity(s.q);
        const double margin = std::min({m.elbow, m.wrist, m.shoulder});
        if (margin > best_margin) {
          best_margin = margin;
          best = m;
        }
      }
      EXPECT_GT(best_margin, 0.05) << "seed " << seed << " " << box.name;
      worst_elbow = std::min(worst_elbow, best.elbow);
      worst_wrist = std::min(worst_wrist, best.wrist);
      worst_shoulder = std::min(worst_shoulder, best.shoulder);
    }
  }
  RecordProperty("worst_elbow_sin", std::to_string(worst_elbow));
  RecordProperty("redraws_over_100_seeds", std::to_string(redraws));
  std::cout << "worst |sin elbow| " << worst_elbow << ", |sin q5| " << worst_wrist << ", shoulder "
            << worst_shoulder << " m; redraws over 100 seeds: " << redraws << "\n";
}

}  // namespace
}  // namespace amc
