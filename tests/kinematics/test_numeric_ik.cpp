#include <algorithm>
#include <cstdio>

#include <gtest/gtest.h>

#include <amc/core/so3.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/numeric_ik.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace amc {
namespace {

using testing::cellXmlPath;

// M1 acceptance: converges within 100 iterations on >= 99% of reachable targets from random seeds.
TEST(NumericIk, Acceptance_ConvergesFromRandomSeeds) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  const NumericIk ik(robot);
  const testing::NumericIkCheck check = testing::checkNumericIk(robot, ik, 10000, 4);
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
  EXPECT_LE(check.max_converged_position_error, 1e-6);
  EXPECT_LE(check.max_converged_orientation_error, 1e-6);
}

TEST(NumericIk, ConvergesQuicklyFromANearbySeed) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  const NumericIk ik(robot);
  testing::ConfigSampler sampler(robot, 21);
  for (int n = 0; n < 200; ++n) {
    JointVector q = sampler.sample();
    q[2] = std::clamp(q[2], -2.8, 2.8);  // keep away from the folded-elbow limit
    const JointVector seed = q + 0.05 * JointVector::Ones();
    const NumericIkResult r = ik.solve(toolPose(robot, q), seed);
    EXPECT_TRUE(r.converged);
    EXPECT_LE(r.iterations, 10);
  }
}

TEST(NumericIk, StaysWithinJointLimits) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  const NumericIk ik(robot);
  testing::ConfigSampler sampler(robot, 22);
  for (int n = 0; n < 300; ++n) {
    const JointVector target = sampler.sample();
    const JointVector seed = sampler.sample();
    const NumericIkResult r = ik.solve(toolPose(robot, target), seed);
    EXPECT_TRUE(robot.withinLimits(r.q)) << r.q.transpose();
  }
}

TEST(NumericIk, UnreachableTargetReturnsBestEffortWithoutConverging) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  const NumericIk ik(robot);
  Pose far = Pose::Identity();
  far.translation() = Vector3(3.0, 0.0, 0.0);
  const NumericIkResult r = ik.solve(far, JointVector::Zero());
  EXPECT_FALSE(r.converged);
  EXPECT_EQ(r.iterations, 100);
  EXPECT_TRUE(r.q.allFinite());
  EXPECT_GT(r.position_error, 1.0);
  EXPECT_TRUE(robot.withinLimits(r.q));
}

TEST(NumericIk, PositionOnlyWithNullSpacePullStaysNearTheSeed) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  NumericIkOptions plain;
  plain.weights << 1, 1, 1, 0, 0, 0;
  plain.restart_on_stagnation = false;  // the comparison is about staying near the seed
  NumericIkOptions pulled = plain;
  pulled.null_space_gain = 0.2;
  const NumericIk ik_plain(robot, plain);
  const NumericIk ik_pulled(robot, pulled);
  testing::ConfigSampler sampler(robot, 23);
  double plain_distance = 0;
  double pulled_distance = 0;
  int pulled_converged = 0;
  int both = 0;
  for (int n = 0; n < 200; ++n) {
    JointVector q = sampler.sample();
    q[2] = std::clamp(q[2], -2.5, 2.5);
    JointVector seed = q;
    seed += 0.3 * (JointVector() << 1, -1, 1, -1, 1, -1).finished();
    const Pose target = toolPose(robot, q);
    const NumericIkResult a = ik_plain.solve(target, seed);
    const NumericIkResult b = ik_pulled.solve(target, seed);
    if (b.converged) {
      ++pulled_converged;
      EXPECT_LE(b.position_error, 1e-6);
    }
    if (a.converged && b.converged) {
      ++both;
      plain_distance += (a.q - seed).norm();
      pulled_distance += (b.q - seed).norm();
    }
  }
  // The pull competes with the task only in the null space, so the position is still reached.
  EXPECT_GE(pulled_converged, 196) << "of 200";
  ASSERT_GT(both, 150);
  EXPECT_LT(pulled_distance, plain_distance);
  std::printf("null-space pull: converged %d/200, mean distance to seed %.4f (pulled) vs %.4f\n",
              pulled_converged, pulled_distance / both, plain_distance / both);
}

}  // namespace
}  // namespace amc
