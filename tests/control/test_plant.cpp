// The simulated plant's imperfections do what they claim: delay, saturation, encoder noise and
// quantisation, friction and damping written to the model, contacts switch.

#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

#include <amc/dynamics/dynamics_model.hpp>
#include <amc/sim/plant.hpp>
#include <amc/sim/simulation.hpp>

#include "mujoco_reference.hpp"

namespace amc::sim {
namespace {

using testing::cellXmlPath;

Plant makePlant(const PlantOptions& o) {
  return Plant(Simulation::fromXmlFile(cellXmlPath()), o);
}

TEST(Plant, OptionsAreWrittenToTheModelAndRobotModelKeepsTheFileValues) {
  PlantOptions o;
  Plant plant = makePlant(o);
  const mjModel& m = plant.simulation().model();
  for (int j = 0; j < kNumJoints; ++j) {
    const int dof = plant.robot().link(j).mj_dof_adr;
    EXPECT_EQ(m.dof_frictionloss[dof], o.frictionloss[j]);
    EXPECT_EQ(m.dof_damping[dof], o.damping[j]);
    EXPECT_EQ(plant.robot().link(j).frictionloss, 0.0);  // the controller's view: none
  }
  EXPECT_NE(m.opt.disableflags & mjDSBL_CONTACT, 0);
  o.contacts = true;
  EXPECT_EQ(makePlant(o).simulation().model().opt.disableflags & mjDSBL_CONTACT, 0);
  o.delay_cycles = PlantOptions::kMaxDelay + 1;
  EXPECT_THROW(makePlant(o), std::invalid_argument);
}

TEST(Plant, CommandsArriveExactlyDelayCyclesLater) {
  PlantOptions o = PlantOptions::ideal();
  o.delay_cycles = 3;
  Plant plant = makePlant(o);
  const JointVector hold = JointVector::Constant(1.0);
  plant.reset(plant.positions(), hold);
  for (int k = 0; k < 8; ++k) {
    plant.step(JointVector::Constant(10.0 + k));
    const double expected = k < 3 ? 1.0 : 10.0 + (k - 3);
    EXPECT_EQ(plant.appliedTorque()[0], expected) << "cycle " << k;
  }
  o.delay_cycles = 0;
  Plant direct = makePlant(o);
  direct.step(JointVector::Constant(5.0));
  EXPECT_EQ(direct.appliedTorque()[2], 5.0);
}

TEST(Plant, CommandsAreClampedToTheTorqueLimits) {
  Plant plant = makePlant(PlantOptions::ideal());
  const JointVector limits = plant.torqueLimits();
  EXPECT_EQ(limits, plant.robot().torqueLimits());
  plant.step(JointVector::Constant(1000.0));
  EXPECT_TRUE(plant.saturated());
  EXPECT_EQ(plant.appliedTorque(), limits);
  plant.step(-JointVector::Constant(1000.0));
  EXPECT_EQ(plant.appliedTorque(), -limits);
  plant.step(JointVector::Constant(1.0));
  EXPECT_FALSE(plant.saturated());
}

TEST(Plant, EncoderNoiseHasTheRequestedStdAndIsQuantised) {
  PlantOptions o;
  Plant plant = makePlant(o);
  const JointVector q_true = plant.positions();
  double sum = 0;
  double sum_sq = 0;
  const int n = 20000;
  for (int k = 0; k < n; ++k) {
    const JointVector q = plant.measuredPositions();
    for (int j = 0; j < kNumJoints; ++j) {
      const double counts = q[j] / o.encoder_resolution;
      EXPECT_NEAR(counts, std::round(counts), 1e-6);
    }
    const double e = q[1] - q_true[1];
    sum += e;
    sum_sq += e * e;
  }
  const double mean = sum / n;
  const double var = sum_sq / n - mean * mean;
  // Quantisation adds resolution^2 / 12 of variance to the Gaussian noise.
  const double expected =
      o.encoder_noise * o.encoder_noise + o.encoder_resolution * o.encoder_resolution / 12.0;
  EXPECT_NEAR(std::sqrt(var), std::sqrt(expected), 0.03 * std::sqrt(expected));
  EXPECT_LT(std::abs(mean), 1e-6);
}

TEST(Plant, CoulombFrictionHoldsTheArmAgainstASmallUnbalancedTorque) {
  // Gravity is compensated exactly (our RNEA equals MuJoCo's to 1e-13) and 3 N m extra is put on
  // the shoulder. Without friction the arm accelerates; with 6 N m of friction it stays put.
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  const dynamics::DynamicsModel model(robot);
  const JointVector q0 = homeConfiguration() + JointVector::Constant(0.2);
  JointVector tau = model.gravity(q0);
  tau[1] += 3.0;
  PlantOptions with = PlantOptions::ideal();
  with.frictionloss[1] = 6.0;
  double moved[2] = {0.0, 0.0};
  int i = 0;
  for (const PlantOptions& o : {PlantOptions::ideal(), with}) {
    Plant plant = makePlant(o);
    plant.reset(q0, tau);
    for (int k = 0; k < 200; ++k)
      plant.step(tau);
    moved[i++] = std::abs(plant.positions()[1] - q0[1]);
  }
  EXPECT_GT(moved[0], 5e-3);  // ~ 0.5 (3 / M_22) t^2 = 0.013 rad after 0.2 s
  EXPECT_LT(moved[1], 1e-4);
}

}  // namespace
}  // namespace amc::sim
