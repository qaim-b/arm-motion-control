#include <array>
#include <memory>

#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/model/robot_model.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace amc {
namespace {

using testing::cellXmlPath;

TEST(RobotModel, ExtractsTheSixJointChain) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  const std::array<const char*, 6> bodies = {"shoulder_link", "upper_arm_link", "forearm_link",
                                             "wrist_1_link",  "wrist_2_link",   "wrist_3_link"};
  const std::array<const char*, 6> joints = {"shoulder_pan_joint", "shoulder_lift_joint",
                                             "elbow_joint",        "wrist_1_joint",
                                             "wrist_2_joint",      "wrist_3_joint"};
  for (int i = 0; i < kNumJoints; ++i) {
    const Link& link = robot.link(i);
    EXPECT_EQ(link.body_name, bodies[static_cast<std::size_t>(i)]);
    EXPECT_EQ(link.joint_name, joints[static_cast<std::size_t>(i)]);
    EXPECT_NEAR(link.axis.norm(), 1.0, 1e-15);
    EXPECT_EQ(link.mj_qpos_adr, i);
    EXPECT_DOUBLE_EQ(link.armature, 0.1);
    EXPECT_DOUBLE_EQ(link.q_ref, 0.0);
  }
  EXPECT_DOUBLE_EQ(robot.link(0).upper, 6.28319);
  EXPECT_DOUBLE_EQ(robot.link(2).lower, -3.1415);
  EXPECT_DOUBLE_EQ(robot.link(2).upper, 3.1415);
  JointVector torque;
  torque << 150, 150, 150, 28, 28, 28;
  EXPECT_EQ(robot.torqueLimits(), torque);
}

TEST(RobotModel, BaseIsMenagerieBaseRotatedAboutZ) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  Pose expected = Pose::Identity();
  expected.linear() = Eigen::AngleAxisd(kPi, Vector3::UnitZ()).toRotationMatrix();
  EXPECT_TRUE(robot.worldTBase().isApprox(expected, 1e-12));
  EXPECT_TRUE(robot.gravity().isApprox(Vector3(0, 0, -9.81)));
}

TEST(RobotModel, ToolInertiaIsMergedIntoLastLink) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  const LinkInertia& last = robot.link(5).inertia;
  EXPECT_NEAR(last.mass, 0.1889 + 0.25, 1e-12);
  // COM: mass-weighted mean of wrist_3 (0, 0.0771683, 0) and tool COM (0, 0.1 + 0.05, 0).
  const Vector3 expected_com(0.0, (0.1889 * 0.0771683 + 0.25 * 0.15) / (0.1889 + 0.25), 0.0);
  EXPECT_TRUE(last.com.isApprox(expected_com, 1e-9)) << last.com.transpose();
  EXPECT_TRUE(last.inertia_com.isApprox(last.inertia_com.transpose(), 1e-15));
  const Eigen::SelfAdjointEigenSolver<Matrix3> eig(last.inertia_com);
  EXPECT_GT(eig.eigenvalues().minCoeff(), 0.0);
  // Upper arm has no welded children: its inertia is the MJCF value.
  EXPECT_DOUBLE_EQ(robot.link(1).inertia.mass, 8.393);
  EXPECT_TRUE(robot.link(1).inertia.com.isApprox(Vector3(0, 0, 0.2125)));
}

TEST(RobotModel, ToolAndFlangeFrames) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  // The tool body sits at the flange; the TCP is 0.12 m out along the flange z axis.
  const Pose flange_T_tool = robot.tipTFlange().inverse() * robot.tipTTool();
  EXPECT_TRUE(flange_T_tool.linear().isApprox(Matrix3::Identity(), 1e-12));
  EXPECT_TRUE(flange_T_tool.translation().isApprox(Vector3(0, 0, 0.12), 1e-12));
}

TEST(RobotModel, RejectsBadNames) {
  RobotModelOptions options;
  options.tip_body = "no_such_body";
  EXPECT_THROW((void)RobotModel::fromXmlFile(cellXmlPath(), options), std::runtime_error);
  options = {};
  options.tip_body = "wrist_2_link";  // only five joints
  EXPECT_THROW((void)RobotModel::fromXmlFile(cellXmlPath(), options), std::runtime_error);
  options = {};
  options.tool_site = "";
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath(), options);
  EXPECT_TRUE(robot.tipTTool().isApprox(robot.tipTFlange()));
}

// A robot mounted with a translated and tilted base exercises world_T_base in FK.
TEST(RobotModel, FkMatchesMujocoForATiltedMountedBase) {
  std::array<char, 1024> error{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXML(cellXmlPath().c_str(), nullptr, error.data(), static_cast<int>(error.size())),
      &mj_deleteSpec);
  ASSERT_TRUE(spec) << error.data();
  mjsBody* base = mjs_findBody(spec.get(), "base");
  ASSERT_NE(base, nullptr);
  base->pos[0] = 0.3;
  base->pos[1] = -0.2;
  base->pos[2] = 0.5;
  const Eigen::Quaterniond q(Eigen::AngleAxisd(0.4, Vector3(1, 2, 3).normalized()));
  base->quat[0] = q.w();
  base->quat[1] = q.x();
  base->quat[2] = q.y();
  base->quat[3] = q.z();
  mjModel* compiled = mj_compile(spec.get(), nullptr);
  ASSERT_NE(compiled, nullptr) << mjs_getError(spec.get());
  testing::MujocoReference reference(compiled);
  const RobotModel robot = RobotModel::fromMujoco(reference.model());
  const testing::FkCheck check = testing::checkForwardKinematics(robot, reference, 500, 3);
  EXPECT_LE(check.max_position_error, 1e-9);
  EXPECT_LE(check.max_rotation_error, 1e-9);
}

}  // namespace
}  // namespace amc
