#include <gtest/gtest.h>

#include <amc/kinematics/forward_kinematics.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace amc {
namespace {

using testing::cellXmlPath;

// M1 acceptance: FK matches MuJoCo site/body poses within 1e-6 m and 1e-6 rad over 10,000 random
// configurations. (bench/m1_acceptance runs the same function and saves the numbers.)
TEST(ForwardKinematics, Acceptance_MatchesMujocoOn10000RandomConfigurations) {
  testing::MujocoReference reference(cellXmlPath());
  const RobotModel robot = RobotModel::fromMujoco(reference.model());
  const testing::FkCheck check = testing::checkForwardKinematics(robot, reference, 10000, 1);
  RecordProperty("max_position_error", std::to_string(check.max_position_error));
  RecordProperty("max_rotation_error", std::to_string(check.max_rotation_error));
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
}

TEST(ForwardKinematics, ToolAndFlangeHelpersAgreeWithFullFk) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  testing::ConfigSampler sampler(robot, 5);
  FkResult fk;
  for (int n = 0; n < 100; ++n) {
    const JointVector q = sampler.sample();
    forwardKinematics(robot, q, fk);
    EXPECT_TRUE(toolPose(robot, q).isApprox(fk.tool, 1e-14));
    EXPECT_TRUE(flangePose(robot, q).isApprox(fk.flange, 1e-14));
  }
}

TEST(ForwardKinematics, ZeroConfigurationStretchesArmAlongWorldMinusX) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  FkResult fk;
  forwardKinematics(robot, JointVector::Zero(), fk);
  // Menagerie base is rotated pi about z; upper arm + forearm = 0.817 m along base +x.
  EXPECT_NEAR(fk.flange.translation().x(), -0.817, 1e-12);
  EXPECT_NEAR(fk.flange.translation().z(), 0.163 - 0.1, 1e-12);
  // Flange z axis (tool direction) points along base +y = world -y at q = 0.
  EXPECT_TRUE(fk.flange.linear().col(2).isApprox(Vector3(0, -1, 0), 1e-12));
}

}  // namespace
}  // namespace amc
