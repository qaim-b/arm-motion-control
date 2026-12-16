// SplinePath: a cubic spline is fixed uniquely by interpolation, C2 continuity at the interior
// knots and the two boundary conditions, so these tests check exactly those equations.

#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include <amc/trajectory/spline_path.hpp>

#include "dynamics_checks.hpp"
#include "mujoco_reference.hpp"
#include "trajectory_checks.hpp"

namespace amc::trajectory {
namespace {

std::vector<JointVector> randomWaypoints(int n, std::uint64_t seed) {
  const RobotModel robot = RobotModel::fromXmlFile(testing::cellXmlPath());
  testing::StateSampler sampler(robot, seed);
  std::vector<JointVector> w;
  for (int k = 0; k < n; ++k)
    w.push_back(0.5 * sampler.q());
  return w;
}

// Value and derivatives of segment k's polynomial at local time t (no clamping, no lookup).
void segmentAt(const SplinePath::Segment& seg, double t, JointVector& q, JointVector& dq,
               JointVector& ddq) {
  q = seg.a + seg.b * t + seg.c * t * t + seg.d * t * t * t;
  dq = seg.b + 2.0 * seg.c * t + 3.0 * seg.d * t * t;
  ddq = 2.0 * seg.c + 6.0 * seg.d * t;
}

void expectSplineEquations(const SplinePath& path) {
  const auto& segs = path.segments();
  const auto& w = path.waypoints();
  JointVector q0, dq0, ddq0, q1, dq1, ddq1;
  for (std::size_t k = 0; k < segs.size(); ++k) {
    segmentAt(segs[k], 0.0, q0, dq0, ddq0);
    segmentAt(segs[k], segs[k].h, q1, dq1, ddq1);
    EXPECT_TRUE(q0.isApprox(w[k], 1e-14));
    EXPECT_LE((q1 - w[k + 1]).cwiseAbs().maxCoeff(), 1e-12);
    if (k + 1 < segs.size()) {
      JointVector qn, dqn, ddqn;
      segmentAt(segs[k + 1], 0.0, qn, dqn, ddqn);
      EXPECT_LE((dq1 - dqn).cwiseAbs().maxCoeff(), 1e-10) << "C1 at knot " << k + 1;
      EXPECT_LE((ddq1 - ddqn).cwiseAbs().maxCoeff(), 1e-8) << "C2 at knot " << k + 1;
    }
  }
}

TEST(SplinePath, NaturalSplineSatisfiesInterpolationContinuityAndBoundaryConditions) {
  for (int n = 2; n <= 8; ++n) {
    const SplinePath path(randomWaypoints(n, static_cast<std::uint64_t>(n)));
    ASSERT_EQ(path.segments().size(), static_cast<std::size_t>(n - 1));
    expectSplineEquations(path);
    JointVector q, dq, ddq;
    path.evaluate(0.0, q, dq, ddq);
    EXPECT_LE(ddq.cwiseAbs().maxCoeff(), 1e-10);
    path.evaluate(1.0, q, dq, ddq);
    EXPECT_LE(ddq.cwiseAbs().maxCoeff(), 1e-8);
    EXPECT_TRUE(q.isApprox(path.waypoints().back(), 1e-12));
  }
}

TEST(SplinePath, ClampedSplineMatchesGivenEndTangents) {
  SplinePath::Options options;
  options.boundary = SplinePath::Boundary::kClamped;
  options.start_tangent = JointVector::LinSpaced(-1.0, 1.0);
  options.end_tangent = JointVector::Constant(0.5);
  for (int n = 2; n <= 6; ++n) {
    const SplinePath path(randomWaypoints(n, 100 + static_cast<std::uint64_t>(n)), options);
    expectSplineEquations(path);
    JointVector q, dq, ddq;
    path.evaluate(0.0, q, dq, ddq);
    EXPECT_LE((dq - options.start_tangent).cwiseAbs().maxCoeff(), 1e-10);
    path.evaluate(1.0, q, dq, ddq);
    EXPECT_LE((dq - options.end_tangent).cwiseAbs().maxCoeff(), 1e-8);
  }
}

TEST(SplinePath, KnotsAreNormalisedChordLengths) {
  const std::vector<JointVector> w = randomWaypoints(5, 7);
  const SplinePath path(w);
  double total = 0;
  for (std::size_t k = 1; k < w.size(); ++k)
    total += (w[k] - w[k - 1]).norm();
  EXPECT_NEAR(path.chordLength(), total, 1e-12);
  double cumulative = 0;
  for (std::size_t k = 1; k < w.size(); ++k) {
    cumulative += (w[k] - w[k - 1]).norm();
    EXPECT_NEAR(path.knots()[k], cumulative / total, 1e-14);
  }
  EXPECT_EQ(path.knots().front(), 0.0);
  EXPECT_EQ(path.knots().back(), 1.0);
}

TEST(SplinePath, TwoWaypointsGiveAStraightLineAtConstantSpeed) {
  const JointVector a = JointVector::LinSpaced(0.0, 1.0);
  const JointVector b = JointVector::LinSpaced(1.0, -2.0);
  const std::vector<JointVector> w{a, b};
  const SplinePath path(w);
  JointVector q, dq, ddq;
  for (int k = 0; k <= 10; ++k) {
    const double s = k / 10.0;
    path.evaluate(s, q, dq, ddq);
    EXPECT_TRUE(q.isApprox(a + s * (b - a), 1e-14));
    EXPECT_TRUE(dq.isApprox(b - a, 1e-14));
    EXPECT_LE(ddq.cwiseAbs().maxCoeff(), 1e-14);
  }
}

TEST(SplinePath, CollinearEquallySpacedWaypointsStayOnTheLine) {
  std::vector<JointVector> w;
  for (int k = 0; k < 5; ++k)
    w.push_back(JointVector::Constant(0.2 * k));
  const SplinePath path(w);
  JointVector q, dq, ddq;
  for (int k = 0; k <= 100; ++k) {
    path.evaluate(k / 100.0, q, dq, ddq);
    EXPECT_LE((q - JointVector::Constant(0.8 * k / 100.0)).cwiseAbs().maxCoeff(), 1e-14);
    EXPECT_LE(ddq.cwiseAbs().maxCoeff(), 1e-12);
  }
}

TEST(SplinePath, DerivativesMatchFiniteDifferences) {
  const SplinePath path(randomWaypoints(6, 9));
  const double h = 1e-6;
  JointVector q, dq, ddq, qp, dqp, ddqp, qm, dqm, ddqm;
  for (int k = 1; k < 200; ++k) {
    const double s = k / 200.0;
    path.evaluate(s, q, dq, ddq);
    path.evaluate(s + h, qp, dqp, ddqp);
    path.evaluate(s - h, qm, dqm, ddqm);
    EXPECT_LE(((qp - qm) / (2 * h) - dq).cwiseAbs().maxCoeff(), 1e-6);
    EXPECT_LE(((dqp - dqm) / (2 * h) - ddq).cwiseAbs().maxCoeff(), 1e-5);
  }
}

TEST(SplinePath, ClampsOutsideTheParameterRange) {
  const SplinePath path(randomWaypoints(3, 10));
  EXPECT_TRUE(path.q(-0.5).isApprox(path.waypoints().front(), 1e-15));
  EXPECT_TRUE(path.q(1.5).isApprox(path.waypoints().back(), 1e-12));
}

TEST(SplinePath, DropsDuplicateWaypointsAndRejectsDegenerateInput) {
  std::vector<JointVector> w = randomWaypoints(3, 11);
  w.insert(w.begin() + 1, w[1]);
  w.push_back(w.back());
  const SplinePath path(w);
  EXPECT_EQ(path.waypoints().size(), 3U);
  expectSplineEquations(path);

  const std::vector<JointVector> same(3, JointVector::Constant(0.1));
  EXPECT_THROW(SplinePath{same}, std::invalid_argument);
  const std::vector<JointVector> one(1, JointVector::Zero());
  EXPECT_THROW(SplinePath{one}, std::invalid_argument);
  std::vector<JointVector> nan = randomWaypoints(2, 12);
  nan[1][3] = std::nan("");
  EXPECT_THROW(SplinePath{nan}, std::invalid_argument);
}

}  // namespace
}  // namespace amc::trajectory
