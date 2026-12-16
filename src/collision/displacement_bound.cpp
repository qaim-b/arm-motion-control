// Displacement bound for edge checking (docs/notes/M2-collision.md, "Edge checking").
//
// A point p moved by joints 0..5 has velocity v = sum_i qdot_i u_i x (p - a_i), where u_i is the
// unit axis of joint i and a_i a point on it. Hence |v| <= sum_i |qdot_i| dist(p, axis_i). On a
// straight joint-space segment qdot is constant, so integrating gives
//   |p(q + dq) - p(q)| <= path length <= sum_i R_i |dq_i|,  R_i >= max over q of dist(p, axis_i).
// This file computes such R_i from fixed lengths only (so they hold for every configuration).

#include <algorithm>
#include <array>
#include <stdexcept>

#include <amc/collision/collision_checker.hpp>

namespace amc::collision {
namespace {

std::array<Vector3, 8> boxCorners(const Shape& s) {
  std::array<Vector3, 8> corners;
  for (std::size_t c = 0; c < 8; ++c) {
    const Vector3 sign((c & 1U) != 0 ? 1.0 : -1.0, (c & 2U) != 0 ? 1.0 : -1.0,
                       (c & 4U) != 0 ? 1.0 : -1.0);
    corners[c] = s.p0 + s.R * sign.cwiseProduct(s.half);
  }
  return corners;
}

// max over x in the shape of f(x), for a convex f (attained at a core vertex) plus the radius.
template <class F>
double maxOverShape(const Shape& s, F f) {
  if (s.type == ShapeType::kBox) {
    double m = 0.0;
    for (const Vector3& c : boxCorners(s))
      m = std::max(m, f(c));
    return m;
  }
  return std::max(f(s.p0), f(s.p1)) + s.radius;
}

double distanceToAxis(const Vector3& x, const Vector3& anchor, const Vector3& axis) {
  const Vector3 d = x - anchor;
  return (d - d.dot(axis) * axis).norm();
}

}  // namespace

DisplacementBound computeDisplacementBound(const RobotModel& robot,
                                           const std::vector<BoundPart>& parts) {
  // hop[j] = |o_{j+1} - o_j|, both points expressed in link j's frame. The anchor of joint j+1
  // is fixed in link j's frame because the joint rotates about it.
  std::array<double, kNumJoints> hop{};
  std::array<Vector3, kNumJoints> next_anchor{};  // o_{j+1} in link j's frame
  for (int j = 0; j + 1 < kNumJoints; ++j) {
    const Link& child = robot.link(j + 1);
    next_anchor[static_cast<std::size_t>(j)] = child.parent_T_link0 * child.anchor;
    hop[static_cast<std::size_t>(j)] =
        (next_anchor[static_cast<std::size_t>(j)] - robot.link(j).anchor).norm();
  }

  DisplacementBound bound;
  for (int i = 0; i < kNumJoints; ++i) {
    const Link& joint = robot.link(i);
    const Vector3 axis = joint.axis.normalized();
    double radius = 0.0;
    for (const BoundPart& part : parts) {
      const int k = part.link;
      if (k < i) continue;  // not moved by joint i (base parts have link -1)
      if (k > kNumJoints - 1) throw std::invalid_argument("computeDisplacementBound: bad link");
      double reach = 0.0;
      if (k == i) {
        reach = maxOverShape(
            part.shape, [&](const Vector3& x) { return distanceToAxis(x, joint.anchor, axis); });
      } else {
        reach = distanceToAxis(next_anchor[static_cast<std::size_t>(i)], joint.anchor, axis);
        for (int j = i + 1; j < k; ++j)
          reach += hop[static_cast<std::size_t>(j)];
        const Vector3 o_k = robot.link(k).anchor;
        reach += maxOverShape(part.shape, [&](const Vector3& x) { return (x - o_k).norm(); });
      }
      radius = std::max(radius, reach);
    }
    bound.radius[i] = radius;
  }
  return bound;
}

}  // namespace amc::collision
