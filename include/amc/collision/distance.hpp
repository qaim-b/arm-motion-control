#pragma once
// Distances between convex shapes (M2). Noexcept and allocation-free.
//
// Sign convention: distance > 0 means separated and is exact (to ~1e-12 m). distance <= 0 means
// in contact or overlapping ("in collision"). Penetration depth is not required by the plan, so
// negative values are exact only in these cases:
//   * sphere/capsule pairs whose core points/segments are still apart (d = d_core - r_a - r_b);
//   * sphere vs box (signed distance of the centre to the box, minus the radius).
// Otherwise (overlapping box cores) the result is -(r_a + r_b), which is <= 0.
//
// Which algorithm handles which pair (shapes.hpp explains cores):
//   sphere/capsule vs sphere/capsule  closest points of two segments (closed form)
//   sphere vs box                     closest point of a box to a point (closed form)
//   capsule vs box, box vs box        GJK on the cores (gjk.hpp)

#include <amc/collision/gjk.hpp>
#include <amc/collision/shapes.hpp>
#include <amc/core/types.hpp>

namespace amc::collision {

/// Closest points of segments p0-p1 and q0-q1 (either may have zero length).
struct SegmentClosestPoints {
  double s = 0.0;  ///< parameter on p0-p1, in [0, 1]
  double t = 0.0;  ///< parameter on q0-q1, in [0, 1]
  Vector3 point_p = Vector3::Zero();
  Vector3 point_q = Vector3::Zero();
  double distance_squared = 0.0;
};
[[nodiscard]] SegmentClosestPoints closestPointsSegmentSegment(const Vector3& p0, const Vector3& p1,
                                                               const Vector3& q0,
                                                               const Vector3& q1) noexcept;

/// Signed distance from a point to an oriented box (negative inside: minus the distance to the
/// nearest face), and the closest point on the box surface.
struct PointBoxResult {
  double distance = 0.0;
  Vector3 closest = Vector3::Zero();
};
[[nodiscard]] PointBoxResult pointBoxDistance(const Vector3& point, const Vector3& box_center,
                                              const Matrix3& box_R,
                                              const Vector3& half_extents) noexcept;

/// Support function of a shape's core (point, segment or box), for GJK.
struct CoreSupport {
  const Shape* shape;
  [[nodiscard]] Vector3 support(const Vector3& d) const noexcept;
  [[nodiscard]] Vector3 center() const noexcept;
};

struct DistanceResult {
  double distance = 0.0;              ///< signed, see the convention above
  Vector3 point_a = Vector3::Zero();  ///< closest point on a (surface if separated)
  Vector3 point_b = Vector3::Zero();  ///< closest point on b
};

/// Signed distance between two shapes, with closest points.
[[nodiscard]] DistanceResult distance(const Shape& a, const Shape& b) noexcept;

/// True iff distance(a, b) > threshold. Faster than distance(): GJK stops as soon as its lower
/// or upper bound decides the question.
[[nodiscard]] bool separatedBy(const Shape& a, const Shape& b, double threshold) noexcept;

}  // namespace amc::collision
