#include <gtest/gtest.h>

#include <amc/core/so3.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/jacobian.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace amc {
namespace {

using testing::cellXmlPath;

// M1 acceptance: Jacobian matches central finite differences within 1e-6 (and MuJoCo's mj_jacSite).
TEST(Jacobian, Acceptance_MatchesCentralDifferencesAndMujoco) {
  testing::MujocoReference reference(cellXmlPath());
  const RobotModel robot = RobotModel::fromMujoco(reference.model());
  const testing::JacobianCheck check = testing::checkJacobian(robot, reference, 10000, 2);
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
}

TEST(Jacobian, PointJacobianOfEveryLinkMatchesFiniteDifferences) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  testing::ConfigSampler sampler(robot, 9);
  const double h = 1e-6;
  FkResult fk;
  FkResult fk_p;
  FkResult fk_m;
  Jacobian J;
  for (int n = 0; n < 200; ++n) {
    const JointVector q = sampler.sample();
    forwardKinematics(robot, q, fk);
    for (int link = 0; link < kNumJoints; ++link) {
      const auto ul = static_cast<std::size_t>(link);
      const Vector3 offset(0.05, -0.02, 0.1);  // a point fixed on the link
      pointJacobian(robot, fk, link, fk.link[ul] * offset, J);
      for (int j = 0; j < kNumJoints; ++j) {
        JointVector qp = q;
        JointVector qm = q;
        qp[j] += h;
        qm[j] -= h;
        forwardKinematics(robot, qp, fk_p);
        forwardKinematics(robot, qm, fk_m);
        const Vector3 v = (fk_p.link[ul] * offset - fk_m.link[ul] * offset) / (2 * h);
        const Vector3 w =
            logSO3(fk_p.link[ul].linear() * fk_m.link[ul].linear().transpose()) / (2 * h);
        EXPECT_LT((J.col(j).head<3>() - v).cwiseAbs().maxCoeff(), 1e-7);
        EXPECT_LT((J.col(j).tail<3>() - w).cwiseAbs().maxCoeff(), 1e-7);
      }
    }
  }
}

}  // namespace
}  // namespace amc
