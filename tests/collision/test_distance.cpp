// Narrow phase: segment-segment, point-box, GJK, and the M2 distance acceptance check against
// MuJoCo's mj_geomDistance and an independent brute-force reference.

#include <cmath>
#include <iostream>

#include <gtest/gtest.h>

#include <amc/collision/distance.hpp>
#include <amc/collision/gjk.hpp>

#include "collision_checks.hpp"

namespace amc::collision {
namespace {

Pose poseAt(const Vector3& p, const Matrix3& R = Matrix3::Identity()) {
  Pose T = Pose::Identity();
  T.linear() = R;
  T.translation() = p;
  return T;
}

TEST(SegmentSegment, PerpendicularCrossingAtAGap) {
  const auto c = closestPointsSegmentSegment(Vector3(-1, 0, 0), Vector3(1, 0, 0),
                                             Vector3(0, -1, 0.3), Vector3(0, 1, 0.3));
  EXPECT_NEAR(std::sqrt(c.distance_squared), 0.3, 1e-15);
  EXPECT_NEAR(c.s, 0.5, 1e-15);
  EXPECT_NEAR(c.t, 0.5, 1e-15);
}

TEST(SegmentSegment, ParallelOverlappingAndDisjoint) {
  auto c = closestPointsSegmentSegment(Vector3(0, 0, 0), Vector3(1, 0, 0), Vector3(0.5, 0.2, 0),
                                       Vector3(2, 0.2, 0));
  EXPECT_NEAR(std::sqrt(c.distance_squared), 0.2, 1e-15);
  c = closestPointsSegmentSegment(Vector3(0, 0, 0), Vector3(1, 0, 0), Vector3(1.5, 0.2, 0),
                                  Vector3(3, 0.2, 0));
  EXPECT_NEAR(std::sqrt(c.distance_squared), std::hypot(0.5, 0.2), 1e-15);
}

TEST(SegmentSegment, DegenerateSegmentsArePoints) {
  auto c = closestPointsSegmentSegment(Vector3(0, 0, 0), Vector3(0, 0, 0), Vector3(1, 1, 0),
                                       Vector3(1, 1, 0));
  EXPECT_NEAR(std::sqrt(c.distance_squared), std::sqrt(2.0), 1e-15);
  c = closestPointsSegmentSegment(Vector3(0, 0.5, 0), Vector3(0, 0.5, 0), Vector3(-1, 0, 0),
                                  Vector3(1, 0, 0));
  EXPECT_NEAR(std::sqrt(c.distance_squared), 0.5, 1e-15);
}

TEST(PointBox, OutsideFaceEdgeCornerAndInside) {
  const Vector3 c(1, 2, 3);
  const Matrix3 R = Eigen::AngleAxisd(0.3, Vector3(1, 2, 3).normalized()).toRotationMatrix();
  const Vector3 h(0.1, 0.2, 0.3);
  const auto at = [&](const Vector3& local) { return c + R * local; };
  EXPECT_NEAR(pointBoxDistance(at(Vector3(0.5, 0, 0)), c, R, h).distance, 0.4, 1e-14);
  EXPECT_NEAR(pointBoxDistance(at(Vector3(0.2, 0.3, 0)), c, R, h).distance, std::hypot(0.1, 0.1),
              1e-14);
  EXPECT_NEAR(pointBoxDistance(at(Vector3(0.2, 0.3, 0.4)), c, R, h).distance, std::sqrt(0.03),
              1e-14);
  const auto inside = pointBoxDistance(at(Vector3(0.05, 0, 0)), c, R, h);
  EXPECT_NEAR(inside.distance, -0.05, 1e-14);
  EXPECT_NEAR((inside.closest - at(Vector3(0.1, 0, 0))).norm(), 0.0, 1e-14);
}

TEST(Gjk, AxisAlignedBoxesSeparatedTouchingOverlapping) {
  const Shape a = Shape::box(poseAt(Vector3::Zero()), Vector3(0.5, 0.5, 0.5));
  Shape b = Shape::box(poseAt(Vector3(1.3, 0.2, -0.1)), Vector3(0.5, 0.5, 0.5));
  DistanceResult r = distance(a, b);
  EXPECT_NEAR(r.distance, 0.3, 1e-12);
  EXPECT_NEAR(r.point_a.x(), 0.5, 1e-12);
  EXPECT_NEAR(r.point_b.x(), 0.8, 1e-12);
  b = Shape::box(poseAt(Vector3(1.0, 0.2, -0.1)), Vector3(0.5, 0.5, 0.5));
  EXPECT_NEAR(distance(a, b).distance, 0.0, 1e-12);
  b = Shape::box(poseAt(Vector3(0.7, 0.2, -0.1)), Vector3(0.5, 0.5, 0.5));
  EXPECT_LE(distance(a, b).distance, 0.0);
}

TEST(Gjk, RotatedBoxCornerTowardsAFace) {
  // Box b rotated 45 deg about z: its edge points at a's +x face.
  const Shape a = Shape::box(poseAt(Vector3::Zero()), Vector3(0.5, 0.5, 0.5));
  const Matrix3 R = Eigen::AngleAxisd(kPi / 4, Vector3::UnitZ()).toRotationMatrix();
  const Shape b = Shape::box(poseAt(Vector3(2.0, 0, 0), R), Vector3(0.5, 0.5, 0.2));
  EXPECT_NEAR(distance(a, b).distance, 1.5 - 0.5 * std::sqrt(2.0), 1e-12);
}

TEST(Gjk, CapsuleAgainstBoxSubtractsTheRadius) {
  const Shape box = Shape::box(poseAt(Vector3::Zero()), Vector3(0.2, 0.2, 0.2));
  const Shape cap = Shape::capsule(Vector3(0.5, -1, 0.0), Vector3(0.5, 1, 0.5), 0.1);
  EXPECT_NEAR(distance(cap, box).distance, 0.2, 1e-12);
  EXPECT_NEAR(distance(box, cap).distance, 0.2, 1e-12);
}

// GJK only needs support functions: a regular tetrahedron against a point.
struct Tetrahedron {
  std::array<Vector3, 4> v;
  [[nodiscard]] Vector3 support(const Vector3& d) const {
    std::size_t best = 0;
    for (std::size_t i = 1; i < 4; ++i)
      if (v[i].dot(d) > v[best].dot(d)) best = i;
    return v[best];
  }
  [[nodiscard]] Vector3 center() const { return 0.25 * (v[0] + v[1] + v[2] + v[3]); }
};
struct Point {
  Vector3 p;
  [[nodiscard]] Vector3 support(const Vector3&) const { return p; }
  [[nodiscard]] Vector3 center() const { return p; }
};

TEST(Gjk, AnyConvexShapeThroughSupportFunctions) {
  const Tetrahedron t{{Vector3(0, 0, 0), Vector3(1, 0, 0), Vector3(0, 1, 0), Vector3(0, 0, 1)}};
  // Closest point of the face x + y + z = 1 to (1, 1, 1) is (1/3, 1/3, 1/3).
  GjkResult r = gjkDistance(t, Point{Vector3(1, 1, 1)});
  EXPECT_TRUE(r.converged);
  EXPECT_NEAR(r.distance, std::sqrt(3.0) * (2.0 / 3.0), 1e-12);
  EXPECT_NEAR((r.point_a - Vector3::Constant(1.0 / 3.0)).norm(), 0.0, 1e-12);
  r = gjkDistance(t, Point{Vector3(0.1, 0.1, 0.1)});
  EXPECT_TRUE(r.intersecting);
}

TEST(Distance, SeparatedByAgreesWithDistance) {
  testing::ShapePairSampler sampler(21);
  int checked = 0;
  for (int n = 0; n < 20000; ++n) {
    const auto p = sampler.sample();
    const double threshold = sampler.uniform(0.0, 0.05);
    const double d = distance(p.a, p.b).distance;
    if (std::abs(d - threshold) < 1e-9) continue;  // too close to call either way
    ASSERT_EQ(separatedBy(p.a, p.b, threshold), d > threshold)
        << "type " << testing::kPairTypeNames[static_cast<std::size_t>(p.type)] << " d " << d
        << " threshold " << threshold;
    ++checked;
  }
  EXPECT_GT(checked, 19900);
}

TEST(Distance, Acceptance_AgreesWithMujocoAndBruteForce) {
  // M2 acceptance: within 1e-4 m of a reference; yes/no agrees >= 99.99% when |d| > 1 mm.
  // ctest runs 10,000 pairs; bench/m2_acceptance runs the full 100,000 (same seed).
  const testing::DistanceCheck c = testing::checkDistances(10000, 2);
  std::cout << testing::toJson(c) << "\n";
  EXPECT_TRUE(c.pass());
  EXPECT_LE(c.total.max_error_vs_mujoco, 1e-4);
  EXPECT_LE(c.total.max_error_vs_brute, 1e-9);
  EXPECT_GE(c.agreement(), 0.9999);
  for (const auto& t : c.by_type) {
    EXPECT_GT(t.separated, 100);
  }
}

}  // namespace
}  // namespace amc::collision
