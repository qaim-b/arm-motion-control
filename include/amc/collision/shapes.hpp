#pragma once
// Convex collision shapes (M2): sphere, capsule and oriented box, all in world coordinates.
//
// Every shape is stored as a "core" plus a radius (a sphere-swept volume):
//   sphere  = point   + radius
//   capsule = segment + radius
//   box     = box     + 0
// Distances are computed between the cores (points, segments and boxes are polytopes, so GJK
// terminates exactly) and the radii are subtracted at the end. See distance.hpp.

#include <cstdint>

#include <amc/core/types.hpp>

namespace amc::collision {

enum class ShapeType : std::uint8_t { kSphere = 0, kCapsule = 1, kBox = 2 };

/// One convex shape in world coordinates. Use the factory functions; the meaning of the fields
/// depends on `type`:
///   kSphere   p0 = centre, radius
///   kCapsule  segment p0-p1 (may have zero length), radius
///   kBox      p0 = centre, R = world_R_box (columns = box axes), half = half extents, radius 0
struct Shape {
  ShapeType type = ShapeType::kSphere;
  Vector3 p0 = Vector3::Zero();
  Vector3 p1 = Vector3::Zero();
  Matrix3 R = Matrix3::Identity();
  Vector3 half = Vector3::Zero();
  double radius = 0.0;

  [[nodiscard]] static Shape sphere(const Vector3& center, double radius) noexcept {
    Shape s;
    s.type = ShapeType::kSphere;
    s.p0 = center;
    s.p1 = center;
    s.radius = radius;
    return s;
  }
  [[nodiscard]] static Shape capsule(const Vector3& a, const Vector3& b, double radius) noexcept {
    Shape s;
    s.type = ShapeType::kCapsule;
    s.p0 = a;
    s.p1 = b;
    s.radius = radius;
    return s;
  }
  /// world_T_box is the pose of the box centre; half_extents are half edge lengths.
  [[nodiscard]] static Shape box(const Pose& world_T_box, const Vector3& half_extents) noexcept {
    Shape s;
    s.type = ShapeType::kBox;
    s.p0 = world_T_box.translation();
    s.p1 = s.p0;
    s.R = world_T_box.linear();
    s.half = half_extents;
    return s;
  }
};

/// Axis-aligned bounding box.
struct Aabb {
  Vector3 lo = Vector3::Zero();
  Vector3 hi = Vector3::Zero();

  /// True if the boxes overlap after growing this one by `margin` on every side.
  [[nodiscard]] bool overlaps(const Aabb& o, double margin = 0.0) const noexcept {
    return lo.x() - margin <= o.hi.x() && o.lo.x() <= hi.x() + margin &&
           lo.y() - margin <= o.hi.y() && o.lo.y() <= hi.y() + margin &&
           lo.z() - margin <= o.hi.z() && o.lo.z() <= hi.z() + margin;
  }
};

/// Tight AABB of a shape.
[[nodiscard]] inline Aabb aabbOf(const Shape& s) noexcept {
  Aabb box;
  if (s.type == ShapeType::kBox) {
    const Vector3 extent = s.R.cwiseAbs() * s.half;
    box.lo = s.p0 - extent;
    box.hi = s.p0 + extent;
  } else {
    const Vector3 r = Vector3::Constant(s.radius);
    box.lo = s.p0.cwiseMin(s.p1) - r;
    box.hi = s.p0.cwiseMax(s.p1) + r;
  }
  return box;
}

/// Apply a rigid transform to a shape (used to place link-frame shapes in the world).
[[nodiscard]] inline Shape transformed(const Pose& T, const Shape& s) noexcept {
  Shape out = s;
  out.p0 = T * s.p0;
  out.p1 = T * s.p1;
  out.R = T.linear() * s.R;
  return out;
}

}  // namespace amc::collision
