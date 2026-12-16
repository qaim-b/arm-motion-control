// Cartesian straight-line moves on one IK branch, and IK goal sets.

#include <cmath>
#include <iostream>
#include <memory>

#include <gtest/gtest.h>

#include <amc/collision/path_check.hpp>
#include <amc/core/so3.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/planning/cartesian_path.hpp>
#include <amc/planning/goal_set.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

namespace amc::planning {
namespace {

class CartesianTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    sim::ScenarioConfig config;
    sim_ = std::make_unique<sim::Simulation>(sim::Simulation::create(config));
    cell_ = std::make_unique<sim::CellCollisionModel>(
        sim::makeCellCollisionModel(sim_->model(), sim_->scenario()));
  }
  static void TearDownTestSuite() {
    cell_.reset();
    sim_.reset();
  }
  static const sim::BoxSpec& topBox() {
    const auto& boxes = sim_->scenario().boxes;
    std::size_t top = 0;
    for (std::size_t i = 0; i < boxes.size(); ++i)
      if (boxes[i].topCenter().z() > boxes[top].topCenter().z()) top = i;
    return boxes[top];
  }
  static std::unique_ptr<sim::Simulation> sim_;
  static std::unique_ptr<sim::CellCollisionModel> cell_;
};
std::unique_ptr<sim::Simulation> CartesianTest::sim_;
std::unique_ptr<sim::CellCollisionModel> CartesianTest::cell_;

TEST_F(CartesianTest, YawSymmetricGraspsAreQuarterTurnsAboutTheBoxAxis) {
  const sim::BoxSpec& box = topBox();
  const std::vector<Pose> grasps = yawSymmetricTopDownGrasps(box, 4);
  ASSERT_EQ(grasps.size(), 4U);
  for (std::size_t k = 0; k < 4; ++k) {
    EXPECT_NEAR((grasps[k].translation() - box.topCenter()).norm(), 0.0, 1e-12);
    EXPECT_NEAR((grasps[k].linear().col(2) - Vector3(0, 0, -1)).norm(), 0.0, 1e-12);
    const double angle =
        std::acos(std::clamp(grasps[k].linear().col(0).dot(box.pose.linear().col(0)), -1.0, 1.0));
    constexpr std::array<double, 4> kExpected{0, kPi / 2, kPi, kPi / 2};
    EXPECT_NEAR(angle, kExpected[k], 1e-9);
  }
}

TEST_F(CartesianTest, GoalSetHoldsEveryFreeBranchSortedByDistance) {
  const UrAnalyticIk ik(cell_->checker.robot());
  const std::vector<Pose> grasps = yawSymmetricTopDownGrasps(topBox(), 4, 0.1);
  const JointVector home = sim::homeConfiguration();
  const std::vector<GoalCandidate> goals = goalSet(cell_->checker, ik, grasps, home);
  ASSERT_GE(goals.size(), 4U);
  for (std::size_t i = 0; i < goals.size(); ++i) {
    const GoalCandidate& g = goals[i];
    const Pose fk = toolPose(cell_->checker.robot(), g.q);
    EXPECT_LE(
        (fk.translation() - grasps[static_cast<std::size_t>(g.pose_index)].translation()).norm(),
        1e-9);
    EXPECT_EQ(ik.branchOf(g.q), g.branch);
    EXPECT_TRUE(cell_->checker.isCollisionFree(g.q, 0.01));
    if (i > 0) {
      EXPECT_GE(g.distance, goals[i - 1].distance);
    }
  }
  std::cout << goals.size() << " goals over 4 yaws\n";
}

TEST_F(CartesianTest, VerticalDescentStaysOnOneBranchAndOnTheLine) {
  const UrAnalyticIk ik(cell_->checker.robot());
  const sim::BoxSpec& box = topBox();
  const std::vector<Pose> above = yawSymmetricTopDownGrasps(box, 4, 0.10);
  const std::vector<GoalCandidate> goals =
      goalSet(cell_->checker, ik, above, sim::homeConfiguration());
  ASSERT_FALSE(goals.empty());
  // Down to 2 cm above the box (no contact, so the plain cell checker applies).
  const Pose target =
      yawSymmetricTopDownGrasps(box, 4, 0.02)[static_cast<std::size_t>(goals.front().pose_index)];
  const CartesianPath path = planCartesianLine(cell_->checker, ik, goals.front().q, target);
  ASSERT_TRUE(path.success()) << toString(path.status) << " at " << path.failed_step;
  EXPECT_EQ(path.waypoints.size(), 17U);  // 8 cm in 5 mm steps
  const Pose start = toolPose(cell_->checker.robot(), path.waypoints.front());
  for (std::size_t i = 0; i < path.waypoints.size(); ++i) {
    const JointVector& q = path.waypoints[i];
    EXPECT_EQ(ik.branchOf(q), path.branch);
    const Pose p = toolPose(cell_->checker.robot(), q);
    // On the vertical line through the start, orientation unchanged.
    EXPECT_LE((p.translation() - start.translation()).head<2>().norm(), 1e-9);
    EXPECT_LE(logSO3(p.linear() * start.linear().transpose()).norm(), 1e-9);
    if (i > 0) {
      EXPECT_LE((q - path.waypoints[i - 1]).cwiseAbs().maxCoeff(), 0.1);
    }
  }
  EXPECT_NEAR(toolPose(cell_->checker.robot(), path.waypoints.back()).translation().z(),
              target.translation().z(), 1e-9);
  EXPECT_LE(path.max_deviation, 1e-3);
  EXPECT_TRUE(collision::isPathCollisionFree(cell_->checker, path.waypoints));
}

TEST_F(CartesianTest, DescendingIntoTheBoxIsRejectedUnlessContactIsAllowed) {
  const UrAnalyticIk ik(cell_->checker.robot());
  const sim::BoxSpec& box = topBox();
  const std::vector<Pose> above = yawSymmetricTopDownGrasps(box, 1, 0.10);
  const auto goals = goalSet(cell_->checker, ik, above, sim::homeConfiguration());
  ASSERT_FALSE(goals.empty());
  const Pose grasp = box.topDownGrasp(0.0);
  const CartesianPath blocked = planCartesianLine(cell_->checker, ik, goals.front().q, grasp);
  EXPECT_EQ(blocked.status, CartesianStatus::kCollision);
  collision::CollisionChecker allowed = cell_->checker;
  allowed.setAllowed(collision::RobotBody::kTool, allowed.findObstacle(box.name), true);
  const CartesianPath ok = planCartesianLine(allowed, ik, goals.front().q, grasp);
  EXPECT_TRUE(ok.success()) << toString(ok.status);
}

TEST_F(CartesianTest, ALineThroughTheWristSingularityIsRejected) {
  const UrAnalyticIk ik(cell_->checker.robot());
  // From q5 = -0.3 to the pose of q5 = +0.3 (other joints equal): only joint 5 differs, so the
  // tool orientation turns about axis 5 and halfway along the line it is the orientation of
  // q5 = 0, the wrist singularity. A fixed branch cannot pass it.
  JointVector a = sim::homeConfiguration();
  a[4] = -0.3;
  JointVector b = a;
  b[4] = 0.3;
  ASSERT_NE(ik.branchOf(a).wrist, ik.branchOf(b).wrist);
  const CartesianPath r =
      planCartesianLine(cell_->checker, ik, a, toolPose(cell_->checker.robot(), b));
  EXPECT_FALSE(r.success());
  std::cout << "status: " << toString(r.status) << " at step " << r.failed_step << "\n";
}

}  // namespace
}  // namespace amc::planning
