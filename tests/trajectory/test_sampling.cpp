// Sampling a TOPP-RA result at 1 kHz, the waypoints -> samples pipeline, and the trapezoidal
// baseline.

#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include <amc/dynamics/dynamics_model.hpp>
#include <amc/trajectory/spline_path.hpp>
#include <amc/trajectory/toppra.hpp>
#include <amc/trajectory/trajectory.hpp>
#include <amc/trajectory/trapezoidal.hpp>

#include "mujoco_reference.hpp"
#include "trajectory_checks.hpp"

namespace amc::trajectory {
namespace {

using testing::cellXmlPath;

class SamplingTest : public ::testing::Test {
 protected:
  RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  dynamics::DynamicsModel dyn{robot};
  std::vector<std::vector<JointVector>> paths = testing::referencePaths(robot, 3, 5);
};

TEST_F(SamplingTest, SamplesStartAndEndAtRestOnTheWaypoints) {
  const SplinePath path(paths[0]);
  const TimedPath timed(path, Toppra(KinematicLimits::ur5e(), dyn).solve(path));
  const SampledTrajectory traj = sampleTrajectory(timed, 1e-3, &dyn);
  ASSERT_GE(traj.points.size(), 2U);
  EXPECT_EQ(traj.points.size(),
            static_cast<std::size_t>(std::ceil(timed.duration() / 1e-3 - 1e-9)) + 1);
  const TrajectoryPoint& first = traj.points.front();
  const TrajectoryPoint& last = traj.points.back();
  EXPECT_TRUE(first.q.isApprox(paths[0].front(), 1e-12));
  EXPECT_TRUE(last.q.isApprox(paths[0].back(), 1e-12));
  EXPECT_EQ(first.qd.norm(), 0.0);
  EXPECT_EQ(last.qd.norm(), 0.0);
  EXPECT_EQ(last.qdd.norm(), 0.0);
  EXPECT_GE(last.t, timed.duration());
  EXPECT_LT(last.t - timed.duration(), 1e-3);
  // At rest at the end the feed-forward torque is the gravity torque.
  EXPECT_TRUE(last.tau.isApprox(dyn.gravity(last.q), 1e-12));
  for (std::size_t k = 0; k < traj.points.size(); ++k)
    EXPECT_DOUBLE_EQ(traj.points[k].t, static_cast<double>(k) * 1e-3);
}

TEST_F(SamplingTest, VelocityAndAccelerationAreTheDerivativesOfPosition) {
  const SplinePath path(paths[1]);
  const TimedPath timed(path, Toppra(KinematicLimits::ur5e(), dyn).solve(path));
  const double h = 1e-6;
  TrajectoryPoint p, pp, pm;
  int checked = 0;
  for (double t = 0.01; t < timed.duration() - 0.01; t += 0.0137) {
    timed.evaluate(t, p);
    timed.evaluate(t + h, pp);
    timed.evaluate(t - h, pm);
    EXPECT_LE(((pp.q - pm.q) / (2 * h) - p.qd).cwiseAbs().maxCoeff(), 1e-6) << "t = " << t;
    // qdd jumps where u switches (between grid stages); skip samples next to a switch.
    if (std::abs(pp.sdd - pm.sdd) < 1e-12) {
      EXPECT_LE(((pp.qd - pm.qd) / (2 * h) - p.qdd).cwiseAbs().maxCoeff(), 1e-4) << "t = " << t;
      ++checked;
    }
  }
  EXPECT_GT(checked, 50);
}

TEST_F(SamplingTest, PipelineFunctionMatchesTheStepByStepCalls) {
  const TrajectoryResult r = timeOptimalTrajectory(paths[2], KinematicLimits::ur5e(), &dyn);
  ASSERT_TRUE(r.ok());
  const SplinePath path(paths[2]);
  const TimedPath timed(path, Toppra(KinematicLimits::ur5e(), dyn).solve(path));
  EXPECT_DOUBLE_EQ(r.duration, timed.duration());
  EXPECT_EQ(r.samples.points.size(), sampleTrajectory(timed, 1e-3, &dyn).points.size());

  // A failure is reported, not thrown.
  ToppraOptions weak;
  weak.torque_limit_scale = 0.02;
  const TrajectoryResult bad = timeOptimalTrajectory(paths[2], KinematicLimits::ur5e(), &dyn, weak);
  EXPECT_FALSE(bad.ok());
  EXPECT_TRUE(bad.samples.points.empty());
}

TEST_F(SamplingTest, RefusesToAllocateAnAbsurdNumberOfSamples) {
  const SplinePath path(paths[0]);
  KinematicLimits slow;
  slow.velocity = JointVector::Constant(1e-5);  // about a day for this path
  const TimedPath timed(path, Toppra(slow).solve(path));
  ASSERT_GT(timed.duration() / 1e-3, kMaxTrajectorySamples);
  EXPECT_THROW((void)sampleTrajectory(timed, 1e-3), std::length_error);
  EXPECT_NO_THROW((void)sampleTrajectory(timed, 10.0));
}

TEST(Trapezoidal, SingleJointMatchesTheClosedForm) {
  JointVector b = JointVector::Zero();
  b[0] = 2.0;
  const std::vector<JointVector> w{JointVector::Zero(), b, JointVector::Zero()};
  KinematicLimits limits;
  limits.velocity = JointVector::Constant(1.0);
  limits.acceleration = JointVector::Constant(2.0);
  const TrapezoidalTrajectory traj(w, limits);
  // 2 rad at v = 1, a = 2: 2 / 1 + 1 / 2 = 2.5 s per segment, two segments.
  EXPECT_NEAR(traj.duration(), 5.0, 1e-12);
  JointVector q, qd, qdd;
  traj.evaluate(2.5, q, qd, qdd);  // at the middle waypoint, at rest
  EXPECT_NEAR(q[0], 2.0, 1e-12);
  EXPECT_NEAR(qd[0], 0.0, 1e-12);
  traj.evaluate(1.25, q, qd, qdd);  // cruising
  EXPECT_NEAR(qd[0], 1.0, 1e-12);
  EXPECT_NEAR(q[0], 1.0, 1e-12);
}

TEST(Trapezoidal, RespectsEveryJointLimitAndArrivesTogether) {
  const RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
  const auto paths = testing::referencePaths(robot, 5, 5);
  const KinematicLimits limits = KinematicLimits::ur5e();
  for (const auto& w : paths) {
    const TrapezoidalTrajectory traj(w, limits);
    JointVector q, qd, qdd;
    for (double t = 0; t <= traj.duration(); t += 1e-3) {
      traj.evaluate(t, q, qd, qdd);
      for (int j = 0; j < kNumJoints; ++j) {
        EXPECT_LE(std::abs(qd[j]), limits.velocity[j] * (1 + 1e-12));
        EXPECT_LE(std::abs(qdd[j]), limits.acceleration[j] * (1 + 1e-12));
      }
    }
    traj.evaluate(traj.duration(), q, qd, qdd);
    EXPECT_TRUE(q.isApprox(w.back(), 1e-12));
  }
}

}  // namespace
}  // namespace amc::trajectory
