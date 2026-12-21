#include <array>
#include <functional>
#include <memory>
#include <set>

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <amc/core/so3.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace amc {
namespace {

using testing::cellXmlPath;
using testing::positionError;
using testing::rotationError;

class UrAnalyticIkTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    robot_ = std::make_unique<RobotModel>(RobotModel::fromXmlFile(cellXmlPath()));
    ik_ = std::make_unique<UrAnalyticIk>(*robot_);
  }
  static void TearDownTestSuite() {
    ik_.reset();
    robot_.reset();
  }

  // Every solution reproduces the target; returns the best config match to `q` (rad).
  static double expectRoundTrip(const UrAnalyticIk& ik, const RobotModel& robot,
                                const JointVector& q, const IkSolutions& sols, double tol = 1e-6) {
    const Pose target = toolPose(robot, q);
    double best = 1e9;
    for (const IkSolution& s : sols) {
      const Pose T = toolPose(robot, s.q);
      EXPECT_LE(positionError(T, target), tol) << s.q.transpose();
      EXPECT_LE(rotationError(T, target), tol) << s.q.transpose();
      // At a singularity two branches coincide, so the label is ambiguous by definition.
      if (s.singular == 0) {
        EXPECT_EQ(ik.branchOf(s.q), s.branch) << toString(s.branch);
      }
      double d = 0;
      for (int j = 0; j < kNumJoints; ++j)
        d = std::max(d, std::abs(wrapToPi(s.q[j] - q[j])));
      best = std::min(best, d);
    }
    return best;
  }

  static std::unique_ptr<RobotModel> robot_;
  static std::unique_ptr<UrAnalyticIk> ik_;
};
std::unique_ptr<RobotModel> UrAnalyticIkTest::robot_;
std::unique_ptr<UrAnalyticIk> UrAnalyticIkTest::ik_;

TEST_F(UrAnalyticIkTest, GeometryDerivedFromModelMatchesMenagerieNumbers) {
  const UrGeometry& g = ik_->geometry();
  EXPECT_NEAR(g.d1, 0.163, 1e-12);
  EXPECT_NEAR(g.a2, 0.425, 1e-12);
  EXPECT_NEAR(g.a3, 0.392, 1e-12);
  EXPECT_NEAR(g.d4, 0.138 - 0.131 + 0.127, 1e-12);
  EXPECT_NEAR(g.d5, 0.1, 1e-12);
  EXPECT_NEAR(g.d6, 0.1, 1e-12);
}

// Cross-check only (never used by the code): Universal Robots' published UR5e DH parameters.
// Menagerie's model comes from the older ROS description, so values differ by up to ~1 mm.
TEST_F(UrAnalyticIkTest, GeometryCloseToPublishedUr5eDh) {
  const UrGeometry& g = ik_->geometry();
  EXPECT_NEAR(g.d1, 0.1625, 1e-3);
  EXPECT_NEAR(g.a2, 0.425, 1e-3);
  EXPECT_NEAR(g.a3, 0.3922, 1e-3);
  EXPECT_NEAR(g.d4, 0.1333, 1e-3);
  EXPECT_NEAR(g.d5, 0.0997, 1e-3);
  EXPECT_NEAR(g.d6, 0.0996, 1e-3);
}

// M1 acceptance: 10,000 random non-singular configurations; every solution maps back within 1e-6,
// the original configuration is among the solutions >= 99.9% of the time.
TEST_F(UrAnalyticIkTest, Acceptance_RoundTripAndOriginalRecovered) {
  const testing::AnalyticIkCheck check = testing::checkAnalyticIk(*robot_, *ik_, 10000, 3);
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
  EXPECT_EQ(check.branch_mismatches, 0);
  EXPECT_EQ(check.duplicate_branches, 0);
  EXPECT_EQ(check.max_solutions, 8);
}

TEST_F(UrAnalyticIkTest, HomePoseIsLeftElbowUpNoFlipAndAllBranchesDistinct) {
  JointVector home;
  home << -kPi / 2, -kPi / 2, kPi / 2, -kPi / 2, -kPi / 2, 0.0;
  const IkBranch b = ik_->branchOf(home);
  EXPECT_EQ(b.shoulder, ShoulderBranch::kLeft);
  EXPECT_EQ(b.elbow, ElbowBranch::kUp);
  EXPECT_EQ(b.wrist, WristBranch::kNoFlip);
  EXPECT_EQ(b.index(), 0);

  const IkSolutions sols = ik_->solve(toolPose(*robot_, home));
  ASSERT_EQ(sols.size(), 8);
  std::set<int> branches;
  for (const IkSolution& s : sols) {
    branches.insert(s.branch.index());
    EXPECT_EQ(s.singular, 0);
  }
  EXPECT_EQ(branches.size(), 8U);
  EXPECT_LT(expectRoundTrip(*ik_, *robot_, home, sols), 1e-9);
}

TEST_F(UrAnalyticIkTest, WristSingularityIsFlaggedAndUsesTheGivenQ6) {
  for (const double q5 : {0.0, kPi}) {
    JointVector q;
    q << 0.3, -1.0, 1.2, -0.7, q5, 0.5;
    UrIkOptions options;
    options.wrist_singular_q6 = 0.5;
    const IkSolutions sols = ik_->solve(toolPose(*robot_, q), options);
    // The singularity belongs to the shoulder branch of q (q5 depends on q1): its two wrist
    // solutions merge into one, so at most 8 - 2 = 6 remain; the other shoulder is regular.
    ASSERT_GE(sols.size(), 1);
    EXPECT_LE(sols.size(), 6);
    int flagged = 0;
    for (const IkSolution& s : sols) {
      if ((s.singular & kWristSingular) == 0) continue;
      ++flagged;
      EXPECT_NEAR(wrapToPi(s.q[5] - 0.5), 0.0, 1e-12);
    }
    EXPECT_GE(flagged, 1);
    EXPECT_LT(expectRoundTrip(*ik_, *robot_, q, sols), 1e-9) << "q5 = " << q5;
  }
}

TEST_F(UrAnalyticIkTest, NearWristSingularityStillRoundTrips) {
  for (const double q5 : {1e-5, 1e-7, 1e-9, 1e-11, -1e-11}) {
    JointVector q;
    q << -0.4, -1.3, 0.9, 0.2, q5, -1.1;
    const IkSolutions sols = ik_->solve(toolPose(*robot_, q));
    ASSERT_GE(sols.size(), 1) << q5;
    (void)expectRoundTrip(*ik_, *robot_, q, sols, 1e-8);
  }
}

TEST_F(UrAnalyticIkTest, ShoulderSingularityIsFlagged) {
  // Bisect q2 until the wrist point lies in the shoulder-singular plane (x1(W) = 0).
  JointVector q;
  q << 0.2, -2.5, 1.0, -0.5, 0.8, 0.1;
  double lo = -2.5;
  double hi = -0.5;
  q[1] = lo;
  const ShoulderBranch at_lo = ik_->branchOf(q).shoulder;
  q[1] = hi;
  ASSERT_NE(ik_->branchOf(q).shoulder, at_lo);
  for (int it = 0; it < 200; ++it) {
    q[1] = 0.5 * (lo + hi);
    if (ik_->branchOf(q).shoulder == at_lo) {
      lo = q[1];
    } else {
      hi = q[1];
    }
  }
  ASSERT_LT(ik_->singularity(q).shoulder, 1e-12);
  const IkSolutions sols = ik_->solve(toolPose(*robot_, q));
  ASSERT_GE(sols.size(), 1);
  EXPECT_LE(sols.size(), 4);  // the two shoulder branches coincide
  for (const IkSolution& s : sols)
    EXPECT_TRUE(s.singular & kShoulderSingular);
  EXPECT_LT(expectRoundTrip(*ik_, *robot_, q, sols, 1e-8), 1e-6);
}

TEST_F(UrAnalyticIkTest, ElbowSingularityIsFlagged) {
  JointVector q;
  q << 1.0, -0.6, 0.0, 0.4, 1.2, -0.3;  // arm fully stretched
  const IkSolutions sols = ik_->solve(toolPose(*robot_, q));
  // Only the (shoulder, wrist) combination of q is stretched; its two elbow solutions merge.
  ASSERT_GE(sols.size(), 1);
  EXPECT_LE(sols.size(), 7);
  bool any_elbow_flag = false;
  for (const IkSolution& s : sols)
    any_elbow_flag |= (s.singular & kElbowSingular) != 0;
  EXPECT_TRUE(any_elbow_flag);
  EXPECT_LT(expectRoundTrip(*ik_, *robot_, q, sols, 1e-7), 1e-6);
}

TEST_F(UrAnalyticIkTest, UnreachableTargetsGiveNoSolutions) {
  Pose far = Pose::Identity();
  far.translation() = Vector3(2.0, 0.0, 0.0);
  EXPECT_TRUE(ik_->solve(far).empty());
  // Tool pointing straight down above the base: the wrist point lands on joint 1's axis, inside
  // the cylinder of radius d4 that the wrist point can never enter.
  Pose inside = Pose::Identity();
  inside.translation() = Vector3(0.0, 0.0, 0.5);
  inside.linear() = Eigen::AngleAxisd(kPi, Vector3::UnitX()).toRotationMatrix();
  EXPECT_TRUE(ik_->solve(inside).empty());
}

TEST_F(UrAnalyticIkTest, RespectsAChangedToolOffset) {
  RobotModel robot = *robot_;
  Pose tool = robot.tipTTool();
  tool.translation() += Vector3(0.02, -0.01, 0.05);
  tool.linear() = tool.linear() * Eigen::AngleAxisd(0.3, Vector3::UnitX()).toRotationMatrix();
  robot.setTipTTool(tool);
  const UrAnalyticIk ik(robot);
  testing::ConfigSampler sampler(robot, 11);
  for (int n = 0; n < 500; ++n) {
    const JointVector q = sampler.sample();
    const IkSolutions sols = ik.solve(toolPose(robot, q));
    ASSERT_GE(sols.size(), 1);
    (void)expectRoundTrip(ik, robot, q, sols, 1e-8);
  }
}

namespace {
std::unique_ptr<testing::MujocoReference> compileWithBaseChange(
    const std::function<void(mjSpec*)>& edit) {
  std::array<char, 1024> error{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXML(cellXmlPath().c_str(), nullptr, error.data(), static_cast<int>(error.size())),
      &mj_deleteSpec);
  if (!spec) return nullptr;
  edit(spec.get());
  mjModel* m = mj_compile(spec.get(), nullptr);
  if (m == nullptr) return nullptr;
  return std::make_unique<testing::MujocoReference>(m);
}
}  // namespace

TEST_F(UrAnalyticIkTest, WorksOnATiltedMountedBase) {
  auto ref = compileWithBaseChange([](mjSpec* spec) {
    mjsBody* base = mjs_findBody(spec, "base");
    base->pos[0] = -0.4;
    base->pos[1] = 0.25;
    base->pos[2] = 1.1;
    const Eigen::Quaterniond q(Eigen::AngleAxisd(2.5, Vector3(0.3, -1.0, 0.2).normalized()));
    base->quat[0] = q.w();
    base->quat[1] = q.x();
    base->quat[2] = q.y();
    base->quat[3] = q.z();
  });
  ASSERT_TRUE(ref);
  const RobotModel robot = RobotModel::fromMujoco(ref->model());
  const UrAnalyticIk ik(robot);
  const testing::AnalyticIkCheck check = testing::checkAnalyticIk(robot, ik, 2000, 12);
  EXPECT_TRUE(check.pass()) << testing::toJson(check);
}

TEST_F(UrAnalyticIkTest, RejectsANonUrModel) {
  auto ref = compileWithBaseChange([](mjSpec* spec) {
    mjsBody* wrist2 = mjs_findBody(spec, "wrist_2_link");
    const Eigen::Quaterniond q(Eigen::AngleAxisd(0.1, Vector3::UnitX()));
    wrist2->quat[0] = q.w();
    wrist2->quat[1] = q.x();
    wrist2->quat[2] = q.y();
    wrist2->quat[3] = q.z();
  });
  ASSERT_TRUE(ref);
  const RobotModel robot = RobotModel::fromMujoco(ref->model());
  EXPECT_THROW(UrAnalyticIk{robot}, std::invalid_argument);
}

TEST_F(UrAnalyticIkTest, NearestEquivalentPicksTheClosestInLimitCopy) {
  JointVector q;
  q << 3.0, 0.5, 3.1, -3.0, 0.0, 2.0;
  JointVector ref;
  ref << -3.0, 0.4, -3.1, 3.0, 6.0, -4.0;
  const JointVector out = nearestEquivalent(*robot_, q, ref);
  EXPECT_NEAR(out[0], 3.0 - kTwoPi, 1e-12);
  EXPECT_NEAR(out[1], 0.5, 1e-12);
  EXPECT_NEAR(out[2], 3.1, 1e-12);  // elbow range is +-3.1415: no other copy in limits
  EXPECT_NEAR(out[3], -3.0 + kTwoPi, 1e-12);
  EXPECT_NEAR(out[4], kTwoPi, 1e-12);
  EXPECT_NEAR(out[5], 2.0 - kTwoPi, 1e-12);
}

}  // namespace
}  // namespace amc
