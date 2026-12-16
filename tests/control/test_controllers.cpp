// Joint controllers and the velocity estimator: closed-form behaviour on an ideal plant, and the
// PLAN.md M6 target on the realistic plant (bench/m6_acceptance saves the full table).

#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include <amc/control/joint_controllers.hpp>
#include <amc/control/velocity_estimator.hpp>
#include <amc/sim/closed_loop.hpp>
#include <amc/sim/plant.hpp>
#include <amc/sim/simulation.hpp>

#include "control_checks.hpp"
#include "mujoco_reference.hpp"

namespace amc::control {
namespace {

using testing::cellXmlPath;

TEST(VelocityEstimator, TracksARampExactlyAfterTheTransient) {
  VelocityEstimator est(1e-3, 100.0);
  const JointVector v = (JointVector() << 1.0, -2.0, 0.5, 3.0, -0.1, 0.0).finished();
  est.reset(JointVector::Zero());
  for (int k = 1; k <= 200; ++k)
    est.update(v * (k * 1e-3));
  // After 200 samples the first-order transient (time constant 1.6 ms) is gone.
  EXPECT_TRUE(est.velocity().isApprox(v, 1e-9));
  EXPECT_NEAR(est.alpha(), 1.0 - std::exp(-2.0 * kPi * 100.0 * 1e-3), 1e-15);
  EXPECT_THROW(VelocityEstimator(0.0, 100.0), std::invalid_argument);
}

TEST(VelocityEstimator, AttenuatesEncoderNoise) {
  // Constant position plus white noise: the raw difference has std sqrt(2) sigma / dt; the filter
  // must cut that by a large factor.
  const double sigma = 2e-5;
  const double dt = 1e-3;
  VelocityEstimator est(dt, 100.0);
  std::mt19937_64 rng(1);
  std::normal_distribution<double> n(0.0, sigma);
  est.reset(JointVector::Zero());
  double sum_sq = 0;
  int count = 0;
  for (int k = 0; k < 20000; ++k) {
    JointVector q;
    for (int j = 0; j < kNumJoints; ++j)
      q[j] = n(rng);
    est.update(q);
    if (k > 100) {
      sum_sq += est.velocity().squaredNorm();
      count += kNumJoints;
    }
  }
  const double raw_std = std::sqrt(2.0) * sigma / dt;
  EXPECT_LT(std::sqrt(sum_sq / count), 0.5 * raw_std);
}

class ControlTest : public ::testing::Test {
 protected:
  RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  dynamics::DynamicsModel model{robot};

  [[nodiscard]] static sim::Plant idealPlant() {
    return sim::Plant(sim::Simulation::fromXmlFile(cellXmlPath()), sim::PlantOptions::ideal());
  }
  // A trajectory that holds q at rest for `seconds` (feed-forward = gravity).
  [[nodiscard]] trajectory::SampledTrajectory hold(const JointVector& q, double seconds) const {
    trajectory::SampledTrajectory tr;
    tr.dt = 1e-3;
    tr.duration = seconds;
    const auto n = static_cast<std::size_t>(std::lround(seconds / tr.dt)) + 1;
    tr.points.resize(n);
    for (std::size_t k = 0; k < n; ++k) {
      tr.points[k].t = static_cast<double>(k) * tr.dt;
      tr.points[k].q = q;
      tr.points[k].tau = model.gravity(q);
    }
    return tr;
  }
};

TEST_F(ControlTest, PdGainsFromBandwidthUseTheMassMatrixDiagonal) {
  const JointVector q = sim::homeConfiguration();
  const PdGains g = PdGains::fromBandwidth(model, q, 40.0, 0.7);
  const JointVector m = model.massMatrix(q).diagonal();
  EXPECT_TRUE(g.kp.isApprox(1600.0 * m, 1e-14));
  EXPECT_TRUE(g.kd.isApprox(2.0 * 0.7 * 40.0 * m, 1e-14));
  EXPECT_THROW((void)PdGains::fromBandwidth(model, q, 0.0), std::invalid_argument);
  EXPECT_THROW(ComputedTorqueController(model, 40.0, 0.0), std::invalid_argument);
}

TEST_F(ControlTest, ComputedTorqueGivesCriticallyDampedErrorDynamics) {
  // Ideal plant, exact model, reference held at q_d while the arm starts at q_d - delta: the
  // error must follow e(t) = delta (1 + wn t) exp(-wn t) on every joint, independently.
  const double wn = 20.0;
  sim::Plant plant = idealPlant();
  ComputedTorqueController ct(model, wn, 1.0);
  const JointVector q_d = sim::homeConfiguration() + JointVector::Constant(0.2);
  const JointVector delta = (JointVector() << 0.01, -0.02, 0.015, 0.02, -0.01, 0.03).finished();
  const trajectory::SampledTrajectory ref = hold(q_d, 0.3);
  plant.reset(q_d - delta, model.gravity(q_d - delta));
  VelocityEstimator est(1e-3, 1e4);  // essentially the raw difference: no filter lag
  est.reset(plant.measuredPositions());
  JointVector tau;
  for (std::size_t k = 0; k < ref.points.size(); ++k) {
    const JointVector q = plant.measuredPositions();
    if (k > 0) est.update(q);
    const double t = static_cast<double>(k) * 1e-3;
    const JointVector e = q_d - q;
    const JointVector expected = delta * (1.0 + wn * t) * std::exp(-wn * t);
    if (k % 50 == 0) {
      EXPECT_LE((e - expected).cwiseAbs().maxCoeff(), 0.03 * delta.cwiseAbs().maxCoeff())
          << "t = " << t;
    }
    ct.compute(ref.points[k], q, est.velocity(), tau);
    plant.step(tau);
  }
}

TEST_F(ControlTest, PdGravityHoldsAStaticPoseWithoutError) {
  sim::Plant plant = idealPlant();
  PdGravityController pd(model, PdGains::fromBandwidth(model, sim::homeConfiguration(), 40.0));
  const JointVector q_d = sim::homeConfiguration() + JointVector::Constant(0.3);
  const sim::TrackingResult r = sim::trackTrajectory(plant, pd, hold(q_d, 0.5));
  EXPECT_LT(r.max_joint_error, 1e-9);
}

TEST_F(ControlTest, ComputedTorqueOnTheIdealPlantLeavesOnlyTheHalfSampleLag) {
  // Exact model, no friction/noise/delay, raw backward difference as velocity (no filter). The
  // only error left is discretisation: in MuJoCo's semi-implicit Euler, q_k - q_{k-1} = dt v_k
  // exactly, but v_k is the velocity over [t_{k-1}, t_k], i.e. at t_k - dt/2. Against a reference
  // with acceleration A that reads as a velocity error A dt / 2, and the PD terms settle where
  // wn^2 e = 2 wn (A dt / 2):  e = A dt / wn  (1.9e-4 rad for A = 15 rad/s^2, wn = 80 rad/s).
  // The bound below is that, for the largest acceleration limit (25 rad/s^2), with a factor 1.5
  // for acceleration jumps. (A first version expected 0.1 mm at the tool, a guess that ignored
  // this lag; it measured 0.17-0.35 mm. See the M6 note.)
  sim::Plant plant = idealPlant();
  const double wn = testing::kControlNaturalFrequency;
  ComputedTorqueController ct(model, wn, 1.0);
  sim::TrackingOptions options;
  options.velocity_cutoff_hz = 1e4;  // alpha = 1: the raw difference
  const double bound = 1.5 * 25.0 * 1e-3 / wn;
  for (const auto& tr : testing::benchmarkTrajectories(robot, 3)) {
    const sim::TrackingResult r = sim::trackTrajectory(plant, ct, tr, options);
    EXPECT_LT(r.max_joint_error, bound);
    EXPECT_LT(r.final_ee_error, 1e-6);  // at rest at the end: no error left at all
    EXPECT_EQ(r.saturated_cycles, 0);
  }
}

// PLAN.md M6: computed torque keeps the max tool error below 5 mm with the nominal model, on the
// benchmark trajectories at full TOPP-RA speed, with friction, damping, encoder noise, a
// one-cycle delay and torque saturation in the plant.
TEST_F(ControlTest, Acceptance_ComputedTorqueKeepsTheToolWithin5mm) {
  sim::Plant plant(sim::Simulation::fromXmlFile(cellXmlPath()), sim::PlantOptions{});
  ComputedTorqueController ct(model, testing::kControlNaturalFrequency, 1.0);
  PdGravityController pd(model, PdGains::fromBandwidth(model, sim::homeConfiguration(),
                                                       testing::kControlNaturalFrequency));
  sim::TrackingOptions options;
  options.velocity_cutoff_hz = testing::kVelocityCutoffHz;
  testing::TrackingSummary ct_sum;
  testing::TrackingSummary pd_sum;
  for (const auto& tr : testing::benchmarkTrajectories(robot, 20)) {
    ct_sum.add(sim::trackTrajectory(plant, ct, tr, options));
    pd_sum.add(sim::trackTrajectory(plant, pd, tr, options));
  }
  EXPECT_LT(ct_sum.max_ee_error, 5e-3) << testing::toJson(ct_sum);
  // The model-based controller must beat joint PD at the same bandwidth. (A first version asked
  // for a factor 2, a guess; it measured 0.496 at wn = 40 and 0.506 at wn = 80, because on this
  // plant most of both errors is friction, which neither controller models. See the M6 note.)
  EXPECT_LT(ct_sum.max_ee_error, pd_sum.max_ee_error) << testing::toJson(pd_sum);
  EXPECT_LT(ct_sum.rms_ee_error, pd_sum.rms_ee_error) << testing::toJson(pd_sum);
}

}  // namespace
}  // namespace amc::control
