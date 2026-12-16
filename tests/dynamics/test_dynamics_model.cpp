// M4 dynamics: RNEA, CRBA, gravity, Coriolis and forward dynamics against MuJoCo, with and
// without the payload, plus the armature/damping handling.

#include <array>
#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

#include <amc/dynamics/dynamics_model.hpp>
#include <amc/kinematics/forward_kinematics.hpp>

#include "dynamics_checks.hpp"
#include "mujoco_reference.hpp"

namespace amc::dynamics {
namespace {

using testing::cellXmlPath;
using testing::MujocoDynamics;

mjModel* loadCell() {
  std::array<char, 1024> error{};
  mjModel* m = mj_loadXML(cellXmlPath().c_str(), nullptr, error.data(), 1024);
  if (m == nullptr) throw std::runtime_error(error.data());
  return m;
}

class DynamicsTest : public ::testing::Test {
 protected:
  RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
};

// PLAN.md M4: RNEA matches mj_inverse within 1e-6 N m over 10,000 random (q, qd, qdd), with and
// without payload. bench/m4_acceptance runs the same functions and saves the numbers.
TEST_F(DynamicsTest, Acceptance_RneaMatchesMujocoInverseWithoutPayload) {
  MujocoDynamics reference(loadCell(), robot);
  const DynamicsModel model(robot);
  const testing::RneaCheck check = testing::checkRnea(model, reference, 10000, 11, "nominal");
  RecordProperty("max_abs_error", std::to_string(check.max_abs_error));
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
}

TEST_F(DynamicsTest, Acceptance_RneaMatchesMujocoInverseWithPayload) {
  const Payload payload = testing::testPayload();
  MujocoDynamics reference(testing::compileWithPayload(cellXmlPath(), robot, payload), robot);
  DynamicsModel model(robot);
  model.setPayload(payload);
  const testing::RneaCheck check = testing::checkRnea(model, reference, 10000, 12, "payload_4kg");
  RecordProperty("max_abs_error", std::to_string(check.max_abs_error));
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
}

// PLAN.md M4: mass matrix matches MuJoCo's full M within 1e-9 and is symmetric positive definite.
TEST_F(DynamicsTest, Acceptance_MassMatrixMatchesMujocoAndIsSpd) {
  MujocoDynamics reference(loadCell(), robot);
  const DynamicsModel model(robot);
  const testing::MassMatrixCheck check =
      testing::checkMassMatrix(model, reference, 10000, 13, "nominal");
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
  EXPECT_LE(check.max_rnea_column_error, 1e-12) << testing::toJson(check);
}

TEST_F(DynamicsTest, Acceptance_MassMatrixWithPayloadMatchesMujocoAndIsSpd) {
  const Payload payload = testing::testPayload();
  MujocoDynamics reference(testing::compileWithPayload(cellXmlPath(), robot, payload), robot);
  DynamicsModel model(robot);
  model.setPayload(payload);
  const testing::MassMatrixCheck check =
      testing::checkMassMatrix(model, reference, 10000, 14, "payload_4kg");
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
}

TEST_F(DynamicsTest, GravityAndCoriolisMatchMujocoBiasTerms) {
  MujocoDynamics reference(loadCell(), robot);
  const DynamicsModel model(robot);
  testing::StateSampler sampler(robot, 15);
  for (int n = 0; n < 500; ++n) {
    const JointVector q = sampler.q();
    const JointVector qd = sampler.qd();
    // qfrc_bias = C(q, qd) qd + g(q)
    EXPECT_LE((model.gravity(q) - reference.bias(q, JointVector::Zero())).cwiseAbs().maxCoeff(),
              1e-10);
    EXPECT_LE((model.bias(q, qd) - reference.bias(q, qd)).cwiseAbs().maxCoeff(), 1e-10);
    EXPECT_LE(
        (model.coriolis(q, qd) + model.gravity(q) - reference.bias(q, qd)).cwiseAbs().maxCoeff(),
        1e-10);
  }
}

TEST_F(DynamicsTest, CoriolisIsQuadraticInVelocity) {
  const DynamicsModel model(robot);
  testing::StateSampler sampler(robot, 16);
  for (int n = 0; n < 100; ++n) {
    const JointVector q = sampler.q();
    const JointVector qd = sampler.qd();
    EXPECT_TRUE(model.coriolis(q, 2.0 * qd).isApprox(4.0 * model.coriolis(q, qd), 1e-12));
    EXPECT_TRUE(model.coriolis(q, -qd).isApprox(model.coriolis(q, qd), 1e-12));
  }
}

TEST_F(DynamicsTest, ForwardDynamicsInvertsInverseDynamicsAndMatchesMujoco) {
  MujocoDynamics reference(loadCell(), robot);
  const DynamicsModel model(robot);
  testing::StateSampler sampler(robot, 17);
  for (int n = 0; n < 500; ++n) {
    const JointVector q = sampler.q();
    const JointVector qd = sampler.qd();
    const JointVector qdd = sampler.qdd();
    const JointVector tau = model.inverseDynamics(q, qd, qdd);
    EXPECT_LE((model.forwardDynamics(q, qd, tau) - qdd).cwiseAbs().maxCoeff(), 1e-9);
    EXPECT_LE((reference.forward(q, qd, tau) - qdd).cwiseAbs().maxCoeff(), 1e-8);
  }
}

TEST_F(DynamicsTest, PowerBalance) {
  // d/dt (0.5 qd^T M qd) = qd^T (tau - g - D qd): central difference along a forward-dynamics
  // step with qdd from the model. Checks M, C and g together (C's Mdot - 2C skew property).
  const DynamicsModel model(robot);
  testing::StateSampler sampler(robot, 18);
  const double h = 1e-6;
  for (int n = 0; n < 100; ++n) {
    const JointVector q = sampler.q();
    const JointVector qd = sampler.qd();
    const JointVector qdd = sampler.qdd();
    const JointVector tau = model.inverseDynamics(q, qd, qdd);
    const auto energy = [&](double t) {
      const JointVector qt = q + qd * t + 0.5 * qdd * t * t;
      const JointVector qdt = qd + qdd * t;
      return 0.5 * qdt.dot(model.massMatrix(qt) * qdt);
    };
    const double dEdt = (energy(h) - energy(-h)) / (2.0 * h);
    const double power = qd.dot(tau - model.gravity(q));  // damping is zero on the UR5e
    EXPECT_NEAR(dEdt, power, 1e-5 * std::max(1.0, std::abs(power)));
  }
}

TEST_F(DynamicsTest, ArmatureIsAddedToTheMassMatrixDiagonal) {
  // The Menagerie UR5e sets armature = 0.1 kg m^2 on every joint.
  for (int i = 0; i < kNumJoints; ++i)
    EXPECT_DOUBLE_EQ(robot.link(i).armature, 0.1);
  DynamicsOptions no_armature;
  no_armature.include_armature = false;
  const DynamicsModel with(robot);
  const DynamicsModel without(robot, no_armature);
  testing::StateSampler sampler(robot, 19);
  const JointVector q = sampler.q();
  const Matrix6 diff = with.massMatrix(q) - without.massMatrix(q);
  EXPECT_TRUE(diff.isApprox(0.1 * Matrix6::Identity(), 1e-14));

  // And with armature switched off on both sides, we still match MuJoCo.
  mjModel* m = loadCell();
  for (int i = 0; i < m->nv; ++i)
    m->dof_armature[i] = 0.0;
  MujocoDynamics reference(m, robot);
  const testing::RneaCheck check = testing::checkRnea(without, reference, 1000, 20, "armature_off");
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
}

TEST_F(DynamicsTest, DampingMatchesMujocoPassiveForceWhenPresent) {
  // The UR5e model has no joint damping; give it some, read the model again, and compare.
  mjModel* m = loadCell();
  for (int i = 0; i < m->nv; ++i)
    m->dof_damping[i] = 0.5 + 0.25 * i;
  const RobotModel damped = RobotModel::fromMujoco(*m);
  MujocoDynamics reference(m, damped);
  const DynamicsModel model(damped);
  const testing::RneaCheck check = testing::checkRnea(model, reference, 1000, 21, "damped");
  EXPECT_TRUE(check.pass()) << testing::toJson(check);

  DynamicsOptions no_damping;
  no_damping.include_damping = false;
  const DynamicsModel undamped(damped, no_damping);
  const JointVector q = JointVector::Constant(0.3);
  const JointVector qd = JointVector::Constant(1.0);
  const JointVector expected = (JointVector() << 0.5, 0.75, 1.0, 1.25, 1.5, 1.75).finished();
  EXPECT_TRUE((model.inverseDynamics(q, qd, JointVector::Zero()) -
               undamped.inverseDynamics(q, qd, JointVector::Zero()))
                  .isApprox(expected, 1e-12));
}

TEST_F(DynamicsTest, PayloadEqualsAMergedRigidBodyInTheModelFile) {
  // RobotModel merges joint-less bodies into their link. Reading the payload model must give the
  // same spatial inertia as setPayload() on the bare model.
  const Payload payload = testing::testPayload();
  mjModel* m = testing::compileWithPayload(cellXmlPath(), robot, payload);
  const RobotModel merged = RobotModel::fromMujoco(*m);
  mj_deleteModel(m);
  DynamicsModel with_payload(robot);
  with_payload.setPayload(payload);
  const DynamicsModel from_file(merged);
  const int last = kNumJoints - 1;
  EXPECT_TRUE(with_payload.spatialInertia(last).matrix().isApprox(
      from_file.spatialInertia(last).matrix(), 1e-12));
  EXPECT_NEAR(merged.link(last).inertia.mass, robot.link(last).inertia.mass + 4.0, 1e-12);

  // clearPayload restores the bare model exactly.
  with_payload.clearPayload();
  const DynamicsModel bare(robot);
  EXPECT_TRUE(
      with_payload.spatialInertia(last).matrix().isApprox(bare.spatialInertia(last).matrix(), 0.0));
}

TEST_F(DynamicsTest, PayloadIncreasesGravityTorqueByItsWeightTimesLever) {
  // At a pose where the payload COM is directly out along the shoulder's horizontal lever, the
  // extra shoulder torque is m g x horizontal distance. Check against a direct computation:
  // the payload's gravity torque about joint i is ((c - p_i) x m g) . z_i.
  const Payload payload = testing::testPayload(4.0);
  DynamicsModel with(robot);
  with.setPayload(payload);
  const DynamicsModel without(robot);
  FkResult fk;
  testing::StateSampler sampler(robot, 22);
  for (int n = 0; n < 50; ++n) {
    const JointVector q = sampler.q();
    forwardKinematics(robot, q, fk);
    std::array<Vector3, kNumJoints> axes;
    std::array<Vector3, kNumJoints> anchors;
    jointAxesWorld(robot, fk, axes, anchors);
    const Vector3 c = fk.tool * payload.com;
    const Vector3 weight = payload.mass * robot.gravity();
    const JointVector extra = with.gravity(q) - without.gravity(q);
    for (int i = 0; i < kNumJoints; ++i) {
      const auto k = static_cast<std::size_t>(i);
      // Holding torque = -(moment of the weight about the axis).
      EXPECT_NEAR(extra[i], -((c - anchors[k]).cross(weight)).dot(axes[k]), 1e-10);
    }
  }
}

TEST_F(DynamicsTest, SolidBoxPayloadInertia) {
  const Payload p = Payload::solidBox(12.0, Vector3(1.0, 2.0, 3.0), Pose::Identity());
  EXPECT_NEAR(p.inertia_com(0, 0), 13.0, 1e-12);  // 12/12 (4 + 9)
  EXPECT_NEAR(p.inertia_com(1, 1), 10.0, 1e-12);  // 12/12 (1 + 9)
  EXPECT_NEAR(p.inertia_com(2, 2), 5.0, 1e-12);   // 12/12 (1 + 4)
  EXPECT_TRUE(p.com.isZero(0.0));
}

TEST_F(DynamicsTest, SetLinkInertiaScalesTheModel) {
  DynamicsModel model(robot);
  const DynamicsModel nominal(robot);
  for (int i = 0; i < kNumJoints; ++i) {
    LinkInertia li = model.linkInertia(i);
    li.mass *= 1.1;
    li.inertia_com *= 1.1;
    model.setLinkInertia(i, li);
  }
  // All link inertias scaled by 1.1 -> gravity torques scale by exactly 1.1.
  const JointVector q = JointVector::Constant(0.4);
  EXPECT_TRUE(model.gravity(q).isApprox(1.1 * nominal.gravity(q), 1e-12));
}

}  // namespace
}  // namespace amc::dynamics
