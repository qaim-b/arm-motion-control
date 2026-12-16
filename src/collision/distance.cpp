#include <algorithm>
#include <cmath>

#include <amc/collision/distance.hpp>

namespace amc::collision {
namespace {

constexpr double kTiny = 1e-300;

bool isRound(const Shape& s) noexcept {
  return s.type != ShapeType::kBox;
}

// Closest points between two segments: Ericson, "Real-Time Collision Detection", 5.1.9.
SegmentClosestPoints segmentSegment(const Vector3& p0, const Vector3& p1, const Vector3& q0,
                                    const Vector3& q1) noexcept {
  const Vector3 d1 = p1 - p0;
  const Vector3 d2 = q1 - q0;
  const Vector3 r = p0 - q0;
  const double a = d1.squaredNorm();
  const double e = d2.squaredNorm();
  const double f = d2.dot(r);
  double s = 0.0;
  double t = 0.0;
  if (a <= kTiny && e <= kTiny) {
    s = t = 0.0;
  } else if (a <= kTiny) {
    t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = d1.dot(r);
    if (e <= kTiny) {
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      const double b = d1.dot(d2);
      const double denom = a * e - b * b;  // >= 0, zero for parallel segments
      s = denom > 0.0 ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
      t = (b * s + f) / e;
      if (t < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t > 1.0) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      }
    }
  }
  SegmentClosestPoints out;
  out.s = s;
  out.t = t;
  out.point_p = p0 + s * d1;
  out.point_q = q0 + t * d2;
  out.distance_squared = (out.point_p - out.point_q).squaredNorm();
  return out;
}

// Move core closest points out to the shape surfaces along the separating direction.
void inflate(DistanceResult& r, const Vector3& core_a, const Vector3& core_b, double radius_a,
             double radius_b, double core_distance) noexcept {
  r.distance = core_distance - radius_a - radius_b;
  if (core_distance > 0.0) {
    const Vector3 n = (core_b - core_a) / core_distance;
    r.point_a = core_a + radius_a * n;
    r.point_b = core_b - radius_b * n;
  } else {
    r.point_a = core_a;
    r.point_b = core_b;
  }
}

}  // namespace

SegmentClosestPoints closestPointsSegmentSegment(const Vector3& p0, const Vector3& p1,
                                                 const Vector3& q0, const Vector3& q1) noexcept {
  return segmentSegment(p0, p1, q0, q1);
}

PointBoxResult pointBoxDistance(const Vector3& point, const Vector3& box_center,
                                const Matrix3& box_R, const Vector3& half_extents) noexcept {
  const Vector3 local = box_R.transpose() * (point - box_center);
  const Vector3 clamped = local.cwiseMax(-half_extents).cwiseMin(half_extents);
  PointBoxResult out;
  const double outside = (local - clamped).norm();
  if (outside > 0.0) {
    out.distance = outside;
    out.closest = box_center + box_R * clamped;
    return out;
  }
  // Inside: the nearest face is the one with the least slack.
  const Vector3 slack = half_extents - local.cwiseAbs();
  int axis = 0;
  const double depth = slack.minCoeff(&axis);
  Vector3 on_face = local;
  on_face[axis] = local[axis] >= 0.0 ? half_extents[axis] : -half_extents[axis];
  out.distance = -depth;
  out.closest = box_center + box_R * on_face;
  return out;
}

Vector3 CoreSupport::support(const Vector3& d) const noexcept {
  const Shape& s = *shape;
  switch (s.type) {
    case ShapeType::kSphere:
      return s.p0;
    case ShapeType::kCapsule:
      return d.dot(s.p1 - s.p0) > 0.0 ? s.p1 : s.p0;
    case ShapeType::kBox:
    default: {
      const Vector3 local = s.R.transpose() * d;
      const Vector3 corner(local.x() >= 0.0 ? s.half.x() : -s.half.x(),
                           local.y() >= 0.0 ? s.half.y() : -s.half.y(),
                           local.z() >= 0.0 ? s.half.z() : -s.half.z());
      return s.p0 + s.R * corner;
    }
  }
}

Vector3 CoreSupport::center() const noexcept {
  return 0.5 * (shape->p0 + shape->p1);
}

DistanceResult distance(const Shape& a, const Shape& b) noexcept {
  DistanceResult r;
  if (isRound(a) && isRound(b)) {
    const SegmentClosestPoints c = segmentSegment(a.p0, a.p1, b.p0, b.p1);
    inflate(r, c.point_p, c.point_q, a.radius, b.radius, std::sqrt(c.distance_squared));
    return r;
  }
  if (a.type == ShapeType::kSphere && b.type == ShapeType::kBox) {
    const PointBoxResult pb = pointBoxDistance(a.p0, b.p0, b.R, b.half);
    r.distance = pb.distance - a.radius;
    r.point_b = pb.closest;
    const double gap = (pb.closest - a.p0).norm();
    if (gap > 0.0) {
      // Point on the sphere towards (outside) or away from (inside) the box point.
      const Vector3 n = (pb.closest - a.p0) / gap;
      r.point_a = a.p0 + (pb.distance >= 0.0 ? a.radius : -a.radius) * n;
    } else {
      r.point_a = a.p0;
    }
    return r;
  }
  if (a.type == ShapeType::kBox && b.type == ShapeType::kSphere) {
    DistanceResult flipped = distance(b, a);
    std::swap(flipped.point_a, flipped.point_b);
    return flipped;
  }
  // Capsule-box and box-box: GJK on the cores.
  const GjkResult g = gjkDistance(CoreSupport{&a}, CoreSupport{&b});
  inflate(r, g.point_a, g.point_b, a.radius, b.radius, g.intersecting ? 0.0 : g.distance);
  return r;
}

bool separatedBy(const Shape& a, const Shape& b, double threshold) noexcept {
  const double core_threshold = threshold + a.radius + b.radius;
  if (isRound(a) && isRound(b)) {
    if (core_threshold < 0.0) return true;
    const SegmentClosestPoints c = segmentSegment(a.p0, a.p1, b.p0, b.p1);
    return c.distance_squared > core_threshold * core_threshold;
  }
  if (a.type == ShapeType::kSphere && b.type == ShapeType::kBox) {
    return pointBoxDistance(a.p0, b.p0, b.R, b.half).distance > core_threshold;
  }
  if (a.type == ShapeType::kBox && b.type == ShapeType::kSphere) {
    return pointBoxDistance(b.p0, a.p0, a.R, a.half).distance > core_threshold;
  }
  if (core_threshold < 0.0) {
    // Only an exact signed distance could answer this; fall back to the full computation.
    return distance(a, b).distance > threshold;
  }
  GjkOptions options;
  options.stop_if_farther_than = core_threshold;
  options.stop_if_closer_than = core_threshold;
  const GjkResult g = gjkDistance(CoreSupport{&a}, CoreSupport{&b}, options);
  if (g.intersecting) return false;
  if (g.lower_bound > core_threshold) return true;
  return g.distance > core_threshold;
}

}  // namespace amc::collision
