#pragma once
// Small rotation helpers used by kinematics and tests. Header-only, noexcept, allocation-free.

#include <algorithm>
#include <cmath>

#include <amc/core/types.hpp>

namespace amc {

/// Wrap an angle to (-pi, pi].
[[nodiscard]] inline double wrapToPi(double angle) noexcept {
  double a = std::remainder(angle, kTwoPi);  // in [-pi, pi]
  if (a <= -kPi) a += kTwoPi;
  return a;
}

/// Log map of SO(3): rotation vector (axis * angle, angle in [0, pi]) of R.
/// Accurate near angle 0 (first-order series) and near pi (axis from the symmetric part).
[[nodiscard]] inline Vector3 logSO3(const Matrix3& R) noexcept {
  const double cos_angle = std::clamp(0.5 * (R.trace() - 1.0), -1.0, 1.0);
  const Vector3 skew_part(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  const double sin_angle_x2 = skew_part.norm();  // = 2 sin(angle)
  const double angle = std::atan2(0.5 * sin_angle_x2, cos_angle);
  if (angle < 1e-6) {
    // R ~ I + [w]x, so w ~ vee(R - R^T) / 2 (error O(angle^3)).
    return 0.5 * skew_part;
  }
  if (kPi - angle > 1e-4) {
    return (angle / sin_angle_x2) * skew_part;
  }
  // Near pi: sin(angle) is tiny, so take the axis from R + R^T = 2 cos(angle) I + 2(1-cos) a a^T.
  const Matrix3 B = 0.5 * (R + R.transpose()) - cos_angle * Matrix3::Identity();
  int k = 0;
  B.diagonal().maxCoeff(&k);
  Vector3 axis = B.col(k) / std::sqrt(std::max(B(k, k), 1e-300));
  axis.normalize();
  // Pick the sign that agrees with the (small but meaningful) skew part.
  if (axis.dot(skew_part) < 0.0) axis = -axis;
  return angle * axis;
}

/// Rotation error between two orientations, as a rotation vector in the world frame:
/// exp([e]x) * R_current = R_target.
[[nodiscard]] inline Vector3 orientationError(const Matrix3& R_target,
                                              const Matrix3& R_current) noexcept {
  return logSO3(R_target * R_current.transpose());
}

/// 6D pose error [position error (m); rotation vector (rad)], both in world axes.
[[nodiscard]] inline Vector6 poseError(const Pose& target, const Pose& current) noexcept {
  Vector6 e;
  e.head<3>() = target.translation() - current.translation();
  e.tail<3>() = orientationError(target.linear(), current.linear());
  return e;
}

}  // namespace amc
