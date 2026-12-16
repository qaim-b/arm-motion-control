// TOPP-RA: closed-form cases, structural properties of the solution, the torque coefficients,
// and the PLAN.md M5 acceptance checks on the 20 reference paths (the comparison with the Python
// toppra package is in scripts/m5_toppra_compare.py, run by bench/run_m4_m5.sh).

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include <amc/dynamics/dynamics_model.hpp>
#include <amc/trajectory/spline_path.hpp>
#include <amc/trajectory/toppra.hpp>
#include <amc/trajectory/trajectory.hpp>
#include <amc/trajectory/trapezoidal.hpp>

#include "dynamics_checks.hpp"
#include "mujoco_reference.hpp"
#include "trajectory_checks.hpp"

namespace amc::trajectory {
namespace {

using testing::cellXmlPath;

constexpr std::uint64_t kReferenceSeed = 5;  // same as bench/m5_acceptance

class ToppraTest : public ::testing::Test {
 protected:
  RobotModel robot = RobotModel::fromXmlFile(cellXmlPath());
};

// Straight line moved by one joint: the time-optimal profile is the classic trapezoid.
TEST_F(ToppraTest, StraightLineGivesTheAnalyticTrapezoid) {
  JointVector delta = JointVector::Zero();
  delta[1] = 1.5;
  const std::vector<JointVector> w{JointVector::Zero(), delta};
  const SplinePath path(w);  // q(s) = s delta
  KinematicLimits limits;
  limits.velocity = JointVector::Constant(1.0);
  limits.acceleration = JointVector::Constant(2.0);
  // In s: s'max = 1 / 1.5, s''max = 2 / 1.5 -> T = 1 / s'max + s'max / s''max = 1.5 + 0.5 = 2.
  for (const int n : {250, 1000, 4000}) {
    ToppraOptions options;
    options.grid_intervals = n;
    const PathParameterization p = Toppra(limits, options).solve(path);
    ASSERT_TRUE(p.ok());
    EXPECT_NEAR(p.duration(), 2.0, 2.0 / n) << "N = " << n;
    // Bang-bang: every stage at full acceleration, zero (cruise) or full braking, except the
    // one or two stages that straddle a switch.
    const double sdd_max = 2.0 / 1.5;
    int other = 0;
    for (const double u : p.u) {
      if (std::abs(u - sdd_max) > 1e-9 && std::abs(u) > 1e-9 && std::abs(u + sdd_max) > 1e-9) {
        ++other;
      }
    }
    EXPECT_LE(other, 3) << "N = " << n;
  }
}

TEST_F(ToppraTest, ShortStraightLineGivesTheAnalyticTriangle) {
  JointVector delta = JointVector::Zero();
  delta[0] = 0.2;
  const std::vector<JointVector> w{JointVector::Zero(), delta};
  const SplinePath path(w);
  KinematicLimits limits;
  limits.velocity = JointVector::Constant(1.0);
  limits.acceleration = JointVector::Constant(2.0);
  // 0.2 rad with a = 2: never reaches v = 1 (needs 0.5 rad); T = 2 sqrt(0.2 / 2).
  const PathParameterization p = Toppra(limits).solve(path);
  ASSERT_TRUE(p.ok());
  EXPECT_NEAR(p.duration(), 2.0 * std::sqrt(0.1), 1e-3);
}

TEST_F(ToppraTest, TimeScalesExactlyWithTheLimits) {
  // v -> k v and a -> k^2 a map every LP solution x -> k^2 x, u -> k^2 u, so T -> T / k.
  const auto paths = testing::referencePaths(robot, 3, kReferenceSeed);
  for (const auto& w : paths) {
    const SplinePath path(w);
    const KinematicLimits base;
    KinematicLimits fast = base;
    fast.velocity *= 2.0;
    fast.acceleration *= 4.0;
    const double t1 = Toppra(base).solve(path).duration();
    const double t2 = Toppra(fast).solve(path).duration();
    EXPECT_NEAR(t2, 0.5 * t1, 1e-9 * t1);
  }
}

TEST_F(ToppraTest, SolutionRespectsEveryGridConstraintAndTheControllableSets) {
  const dynamics::DynamicsModel dyn(robot);
  const Toppra toppra(KinematicLimits::ur5e(), dyn);
  const auto paths = testing::referencePaths(robot, 5, kReferenceSeed);
  for (const auto& w : paths) {
    const SplinePath path(w);
    const PathParameterization p = toppra.solve(path);
    ASSERT_TRUE(p.ok());
    const std::size_t N = p.u.size();
    EXPECT_EQ(p.x.front(), 0.0);
    EXPECT_EQ(p.x.back(), 0.0);
    EXPECT_EQ(p.forward_pass_repairs, 0);
    for (std::size_t i = 0; i <= N; ++i) {
      EXPECT_GE(p.x[i], p.k_lower[i] - 1e-12);
      EXPECT_LE(p.x[i], p.k_upper[i] + 1e-12);
      EXPECT_LE(p.x[i], p.x_max_velocity[i] * (1 + 1e-9));
    }
    for (std::size_t i = 0; i < N; ++i) {
      const StageConstraints st = toppra.stageConstraints(path, p.s[i]);
      for (const ConstraintRow& r : st.active()) {
        const double v = r.a * p.u[i] + r.b * p.x[i];
        const double scale = std::max(1.0, r.upper - r.lower);
        EXPECT_LE(v, r.upper + 1e-7 * scale) << "stage " << i << " joint " << r.joint;
        EXPECT_GE(v, r.lower - 1e-7 * scale) << "stage " << i << " joint " << r.joint;
      }
      // Interpolation (the default): the rows of s_{i+1} also hold at the stage's end state.
      const StageConstraints next = toppra.stageConstraints(path, p.s[i + 1]);
      for (const ConstraintRow& r : next.active()) {
        const double v = r.a * p.u[i] + r.b * p.x[i + 1];
        const double scale = std::max(1.0, r.upper - r.lower);
        EXPECT_LE(v, r.upper + 1e-7 * scale) << "stage " << i << " (end) joint " << r.joint;
        EXPECT_GE(v, r.lower - 1e-7 * scale) << "stage " << i << " (end) joint " << r.joint;
      }
    }
  }
}

// The interpolation rows are the next grid point's rows written in the stage's variables:
// a' u + b' x_{i+1} with x_{i+1} = x + 2 Delta u, i.e. (a' + 2 Delta b') u + b' x.
TEST_F(ToppraTest, InterpolationRowsAreTheNextPointsRowsAtTheStageEndState) {
  const dynamics::DynamicsModel dyn(robot);
  const Toppra toppra(KinematicLimits::ur5e(), dyn);
  const SplinePath path(testing::referencePaths(robot, 1, kReferenceSeed).front());
  const double delta = 0.01;
  const StageConstraints here = toppra.stageConstraints(path, 0.40);
  const StageConstraints next = toppra.stageConstraints(path, 0.40 + delta);
  const StageRows colloc = stageRows(here, nullptr, delta);
  const StageRows interp = stageRows(here, &next, delta);
  ASSERT_EQ(colloc.num_rows, here.num_rows);
  ASSERT_EQ(interp.num_rows, here.num_rows + next.num_rows);
  for (int k = 0; k < here.num_rows; ++k) {
    const auto i = static_cast<std::size_t>(k);
    EXPECT_EQ(interp.rows[i].a, here.rows[i].a);
    EXPECT_EQ(interp.rows[i].b, here.rows[i].b);
  }
  for (int k = 0; k < next.num_rows; ++k) {
    const ConstraintRow& r = interp.rows[static_cast<std::size_t>(here.num_rows + k)];
    const ConstraintRow& n = next.rows[static_cast<std::size_t>(k)];
    EXPECT_NEAR(r.a, n.a + 2.0 * delta * n.b, 1e-12 * (1.0 + std::abs(n.a) + std::abs(n.b)));
    EXPECT_EQ(r.b, n.b);
    EXPECT_EQ(r.lower, n.lower);
    EXPECT_EQ(r.upper, n.upper);
    EXPECT_EQ(r.kind, n.kind);
    EXPECT_EQ(r.joint, n.joint);
  }
}

TEST_F(ToppraTest, TorqueRowsAreMassCoriolisAndGravityTerms) {
  dynamics::DynamicsModel dyn(robot);
  dyn.setPayload(testing::testPayload());
  const Toppra toppra(KinematicLimits::ur5e(), dyn);
  const auto paths = testing::referencePaths(robot, 1, kReferenceSeed);
  const SplinePath path(paths.front());
  const JointVector tau_max = robot.torqueLimits();
  for (int k = 0; k <= 20; ++k) {
    const double s = k / 20.0;
    JointVector q, dq, ddq;
    path.evaluate(s, q, dq, ddq);
    const JointVector a = dyn.massMatrix(q) * dq;
    const JointVector b = dyn.massMatrix(q) * ddq + dyn.coriolis(q, dq);
    const JointVector c = dyn.gravity(q);
    const StageConstraints st = toppra.stageConstraints(path, s);
    ASSERT_EQ(st.num_rows, 12);
    for (int j = 0; j < kNumJoints; ++j) {
      const ConstraintRow& r = st.rows[static_cast<std::size_t>(6 + j)];
      EXPECT_EQ(r.kind, ActiveConstraint::kTorque);
      EXPECT_NEAR(r.a, a[j], 1e-10);
      EXPECT_NEAR(r.b, b[j], 1e-10);
      EXPECT_NEAR(r.upper, tau_max[j] - c[j], 1e-10);
      EXPECT_NEAR(r.lower, -tau_max[j] - c[j], 1e-10);
      const ConstraintRow& acc = st.rows[static_cast<std::size_t>(j)];
      EXPECT_EQ(acc.kind, ActiveConstraint::kAcceleration);
      EXPECT_EQ(acc.a, dq[j]);
      EXPECT_EQ(acc.b, ddq[j]);
    }
  }
}

TEST_F(ToppraTest, ReportsInfeasibleWhenGravityExceedsTheTorqueLimit) {
  const dynamics::DynamicsModel dyn(robot);
  ToppraOptions options;
  options.torque_limit_scale = 0.02;  // 3 N m on the shoulder: cannot even hold the arm
  const Toppra toppra(KinematicLimits::ur5e(), dyn, options);
  const auto paths = testing::referencePaths(robot, 1, kReferenceSeed);
  const PathParameterization p = toppra.solve(SplinePath(paths.front()));
  EXPECT_EQ(p.status, ToppraStatus::kInfeasibleStage);
  EXPECT_GE(p.failed_stage, 0);
}

TEST_F(ToppraTest, RejectsDampingAndBadInput) {
  mjModel* m = mj_loadXML(cellXmlPath().c_str(), nullptr, nullptr, 0);
  ASSERT_NE(m, nullptr);
  for (int i = 0; i < m->nv; ++i)
    m->dof_damping[i] = 1.0;
  const RobotModel damped = RobotModel::fromMujoco(*m);
  mj_deleteModel(m);
  const dynamics::DynamicsModel with_damping(damped);
  EXPECT_THROW(Toppra(KinematicLimits::ur5e(), with_damping), std::invalid_argument);
  dynamics::DynamicsOptions no_damping;
  no_damping.include_damping = false;
  const dynamics::DynamicsModel without(damped, no_damping);
  EXPECT_NO_THROW(Toppra(KinematicLimits::ur5e(), without));

  KinematicLimits bad;
  bad.velocity[2] = 0.0;
  EXPECT_THROW(Toppra{bad}, std::invalid_argument);
  const SplinePath path(testing::referencePaths(robot, 1, kReferenceSeed).front());
  const std::vector<double> not_increasing{0.0, 0.5, 0.5, 1.0};
  EXPECT_EQ(Toppra(KinematicLimits::ur5e()).solve(path, not_increasing).status,
            ToppraStatus::kInvalidGrid);
  const std::vector<double> short_grid{0.0, 0.5};
  EXPECT_EQ(Toppra(KinematicLimits::ur5e()).solve(path, short_grid).status,
            ToppraStatus::kInvalidGrid);
}

// PLAN.md M5: no 1 kHz sample violates a limit by more than 1%, checked with our RNEA; faster
// than the per-segment trapezoidal baseline; with a 4 kg payload the torque limits become active
// and the motion slows down. bench/m5_acceptance runs the same checks and saves the numbers.
TEST_F(ToppraTest, Acceptance_ReferencePathsRespectLimitsAndBeatTheBaseline) {
  const dynamics::DynamicsModel nominal(robot);
  dynamics::DynamicsModel loaded(robot);
  loaded.setPayload(testing::testPayload(4.0));
  const KinematicLimits limits = KinematicLimits::ur5e();
  const Toppra toppra_nominal(limits, nominal);
  const Toppra toppra_loaded(limits, loaded);
  const auto paths = testing::referencePaths(robot, 20, kReferenceSeed);
  ASSERT_EQ(paths.size(), 20U);
  for (std::size_t k = 0; k < paths.size(); ++k) {
    const SplinePath path(paths[k]);
    const TimedPath timed(path, toppra_nominal.solve(path));
    const SampledTrajectory traj = sampleTrajectory(timed, 1e-3, &nominal);
    const testing::LimitCheck check =
        testing::checkLimits(traj, robot, limits, toppra_nominal.torqueLimits(), nominal);
    EXPECT_TRUE(check.pass()) << "path " << k << ": " << testing::toJson(check);

    const TrapezoidalTrajectory baseline(paths[k], limits);
    EXPECT_LT(timed.duration(), baseline.duration()) << "path " << k;

    const TimedPath timed_loaded(path, toppra_loaded.solve(path));
    const SampledTrajectory traj_loaded = sampleTrajectory(timed_loaded, 1e-3, &loaded);
    const testing::LimitCheck check_loaded =
        testing::checkLimits(traj_loaded, robot, limits, toppra_loaded.torqueLimits(), loaded);
    EXPECT_TRUE(check_loaded.pass()) << "path " << k << ": " << testing::toJson(check_loaded);
  }
}

// Three waypoints close together with a turn at the middle one, between two long edges (the
// shape of seed 0's transfer 45 in the kitchen run, docs/notes/M7-kitchen-run.md). The knot
// between the two short intervals gets q'' of about 1.5 |D_k - D_k-1| / h, huge for a short h.
// q'' is piecewise linear, so the peak is at the knot. A uniform grid steps over it and the
// timing exceeds the limits there; SplinePath::knotGrid puts the knots on the grid and the
// limits hold. Sampled every 0.1 ms: the peak is shorter than 1 ms.
TEST_F(ToppraTest, KnotGridKeepsTheLimitsWhereWaypointsAreClose) {
  const dynamics::DynamicsModel nominal(robot);
  const KinematicLimits limits = KinematicLimits::ur5e();
  const Toppra toppra(limits, nominal);
  const JointVector q0 = (JointVector() << 0.0, -1.6, 1.6, -1.6, -1.6, 0.0).finished();
  const JointVector q1 = q0 + (JointVector() << 0.8, -0.3, 0.4, 0.2, 0.3, 0.1).finished();
  const JointVector q2 = q1 + (JointVector() << 3e-4, 0.0, 0.0, 0.0, 3e-4, 0.0).finished();
  const JointVector q3 = q2 + (JointVector() << 3e-4, 0.0, 0.0, 0.0, -3e-4, 0.0).finished();
  const JointVector q4 = q3 + (JointVector() << 0.6, 0.4, -0.5, 0.3, -0.2, 0.4).finished();
  const std::vector<JointVector> waypoints{q0, q1, q2, q3, q4};
  const SplinePath path(waypoints);
  constexpr int kIntervals = 1000;

  const std::vector<double> grid = path.knotGrid(kIntervals);
  ASSERT_GE(grid.size(), 2U);
  EXPECT_EQ(grid.front(), 0.0);
  EXPECT_EQ(grid.back(), path.sEnd());
  for (std::size_t i = 1; i < grid.size(); ++i) {
    EXPECT_GT(grid[i], grid[i - 1]);
    EXPECT_LE(grid[i] - grid[i - 1], 1.0 / kIntervals + 1e-15);
  }
  for (const double knot : path.knots())
    EXPECT_NE(std::find(grid.begin(), grid.end(), knot), grid.end()) << "knot " << knot;
  // Every knot interval has at least the default 16 stages, and the total stays bounded.
  for (std::size_t k = 0; k + 1 < path.knots().size(); ++k) {
    const auto stages = std::count_if(grid.begin(), grid.end(), [&](double s) {
      return s > path.knots()[k] && s <= path.knots()[k + 1];
    });
    EXPECT_GE(stages, 16) << "knot interval " << k;
  }
  EXPECT_LE(grid.size() - 1, static_cast<std::size_t>(kIntervals) + 17 * path.segments().size());
  EXPECT_THROW(static_cast<void>(path.knotGrid(0)), std::invalid_argument);
  EXPECT_THROW(static_cast<void>(path.knotGrid(kIntervals, 0)), std::invalid_argument);

  const auto check = [&](const PathParameterization& p) {
    const TimedPath timed(path, p);
    return testing::checkLimits(sampleTrajectory(timed, 1e-4, &nominal), robot, limits,
                                toppra.torqueLimits(), nominal);
  };
  ToppraOptions uniform_options;
  uniform_options.grid_intervals = kIntervals;
  const testing::LimitCheck uniform = check(Toppra(limits, nominal, uniform_options).solve(path));
  const testing::LimitCheck knots = check(toppra.solve(path, grid));
  // The case must be a real stress case for the uniform grid, or the second check shows nothing.
  EXPECT_GT(uniform.maxRatio(), 1.01) << testing::toJson(uniform);
  EXPECT_TRUE(knots.pass()) << testing::toJson(knots);
  std::printf("uniform grid: max ratio %.3f; knot grid: max ratio %.4f (%zu stages)\n",
              uniform.maxRatio(), knots.maxRatio(), grid.size() - 1);
}

// PLAN.md M5: with a 4 kg payload the torque limits become active and the trajectory slows down.
// Shown on the depalletising lift (testing::payloadDemoPath); the phase plane is plotted from
// bench/m5_acceptance's output.
TEST_F(ToppraTest, Acceptance_PayloadMakesTorqueLimitsActiveAndSlowsTheLift) {
  const dynamics::DynamicsModel nominal(robot);
  dynamics::DynamicsModel loaded(robot);
  loaded.setPayload(testing::testPayload(4.0));
  const KinematicLimits limits = KinematicLimits::ur5e();
  const Toppra toppra_nominal(limits, nominal);
  const Toppra toppra_loaded(limits, loaded);
  const SplinePath path(testing::payloadDemoPath(robot));

  const TimedPath timed(path, toppra_nominal.solve(path));
  const TimedPath timed_loaded(path, toppra_loaded.solve(path));
  const testing::LimitCheck check =
      testing::checkLimits(sampleTrajectory(timed, 1e-3, &nominal), robot, limits,
                           toppra_nominal.torqueLimits(), nominal);
  const testing::LimitCheck check_loaded =
      testing::checkLimits(sampleTrajectory(timed_loaded, 1e-3, &loaded), robot, limits,
                           toppra_loaded.torqueLimits(), loaded);
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
  EXPECT_TRUE(check_loaded.pass()) << testing::toJson(check_loaded);
  EXPECT_GE(check_loaded.max_torque_ratio, 0.99) << testing::toJson(check_loaded);
  const auto& active = timed_loaded.parameterization().active;
  EXPECT_GT(std::count(active.begin(), active.end(), ActiveConstraint::kTorque), 0);
  EXPECT_GT(timed_loaded.duration(), timed.duration());
}

}  // namespace
}  // namespace amc::trajectory
