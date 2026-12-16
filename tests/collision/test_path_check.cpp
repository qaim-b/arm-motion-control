// Edge checking with the displacement bound, and the dense path checker.

#include <cmath>
#include <iostream>
#include <memory>

#include <gtest/gtest.h>

#include <amc/collision/path_check.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace amc::collision {
namespace {

RobotModel cellRobot() {
  return RobotModel::fromXmlFile(testing::cellXmlPath());
}

// A robot-only checker with a 2 mm thick plate standing across the tool's path at s = 0.375 of
// the edge home -> home + 1 rad on joint 1.
struct PlateScene {
  PlateScene() : checker(cellRobot(), ur5eCapsules()) {
    a = Eigen::Map<const JointVector>(
        std::array<double, 6>{-kPi / 2, -kPi / 2, kPi / 2, -kPi / 2, -kPi / 2, 0.0}.data());
    b = a;
    b[0] += 1.0;
    const Pose tool = toolPose(checker.robot(), JointVector(a + 0.375 * (b - a)));
    const Vector3 p = tool.translation();
    const Vector3 radial = Vector3(p.x(), p.y(), 0).normalized();  // plate contains the radius
    Pose plate = Pose::Identity();
    plate.linear().col(0) = radial;
    plate.linear().col(2) = Vector3::UnitZ();
    plate.linear().col(1) = Vector3::UnitZ().cross(radial);  // thin along the motion
    plate.translation() = p;
    checker.addObstacle("plate", Shape::box(plate, Vector3(0.05, 0.001, 0.05)));
  }
  CollisionChecker checker;
  JointVector a;
  JointVector b;
};

TEST(EdgeCheck, CatchesAThinPlateThatSparseSamplesMiss) {
  const PlateScene scene;
  for (double s : {0.0, 0.25, 0.5, 0.75, 1.0}) {
    EXPECT_TRUE(scene.checker.isCollisionFree(JointVector(scene.a + s * (scene.b - scene.a)))) << s;
  }
  EXPECT_FALSE(isEdgeCollisionFree(scene.checker, scene.a, scene.b, 0.01));
  std::cout << "steps at 1 cm margin: " << edgeStepCount(scene.checker, scene.a, scene.b, 0.01)
            << ", bound " << scene.checker.displacementBound()(scene.b - scene.a) << " m\n";
}

TEST(PathCheck, WaypointsAndFunctionFindTheSamePlate) {
  const PlateScene scene;
  const std::array<JointVector, 2> waypoints{scene.a, scene.b};
  const PathCheckResult w = checkPath(scene.checker, waypoints);
  EXPECT_FALSE(w.collision_free);
  EXPECT_NEAR(w.first_collision_s, 0.375, 0.1);  // contact starts ~3 cm early
  const auto line = [&](double s) { return JointVector(scene.a + s * (scene.b - scene.a)); };
  const PathCheckResult f = checkPath(scene.checker, line, 0.0, 1.0);
  EXPECT_FALSE(f.collision_free);
  EXPECT_NEAR(f.first_collision_s, w.first_collision_s, 0.01);
  // Same path without the plate's part: free, and the dense samples are 1 mm apart.
  const auto first_part = [&](double s) { return line(0.25 * s); };
  const PathCheckResult ok = checkPath(scene.checker, first_part, 0.0, 1.0);
  EXPECT_TRUE(ok.collision_free);
  const double travel = scene.checker.displacementBound()(0.25 * (scene.b - scene.a));
  EXPECT_GE(static_cast<double>(ok.samples), travel / 1e-3);
  EXPECT_LE(static_cast<double>(ok.samples), 3.0 * travel / 1e-3 + 2);
}

TEST(PathCheck, AJumpInTheFunctionIsReported) {
  const PlateScene scene;
  const auto jump = [&](double s) {
    return s < 0.5 ? scene.a : JointVector(scene.a.array() + 0.1);
  };
  const PathCheckResult r = checkPath(scene.checker, jump, 0.0, 1.0);
  EXPECT_FALSE(r.collision_free);
  EXPECT_NEAR(r.first_collision_s, 0.5, 1e-6);
}

// Every edge accepted by the guaranteed edge check also passes the dense 1 mm check (margin 0)
// in the seed-0 cell, and its sampled clearance never reaches zero.
TEST(EdgeCheck, AcceptedEdgesPassTheDenseCheckInTheCell) {
  sim::ScenarioConfig config;
  const sim::Simulation sim = sim::Simulation::create(config);
  const sim::CellCollisionModel cell = sim::makeCellCollisionModel(sim.model(), sim.scenario());
  testing::ConfigSampler sampler(cell.checker.robot(), 41);
  int accepted = 0;
  int rejected = 0;
  double min_clearance = 1e9;
  while (accepted < 40) {
    const JointVector a = sampler.sample();
    if (!cell.checker.isCollisionFree(a, 0.01)) continue;
    JointVector dir;
    for (int j = 0; j < kNumJoints; ++j)
      dir[j] = 2.0 * sampler.unit() - 1.0;
    const JointVector b = a + 0.6 * dir.normalized();
    if (!cell.checker.robot().withinLimits(b)) continue;
    if (!isEdgeCollisionFree(cell.checker, a, b, 0.01)) {
      ++rejected;
      continue;
    }
    ++accepted;
    const std::array<JointVector, 2> edge{a, b};
    PathCheckOptions dense;
    dense.compute_clearance = true;
    const PathCheckResult r = checkPath(cell.checker, edge, dense);
    ASSERT_TRUE(r.collision_free);
    min_clearance = std::min(min_clearance, r.min_clearance);
  }
  std::cout << accepted << " accepted, " << rejected << " rejected, min dense clearance "
            << min_clearance << " m\n";
  EXPECT_GT(rejected, 0);
  EXPECT_GT(min_clearance, 0.0);
}

}  // namespace
}  // namespace amc::collision
