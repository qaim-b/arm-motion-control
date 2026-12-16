#pragma once
// Spatial (6D) vector algebra in Featherstone's notation ("Rigid Body Dynamics Algorithms", 2008,
// chapter 2). Header-only, noexcept, allocation-free.
//
// Vectors (Plücker coordinates in some frame F, expressed at F's origin, F's axes):
//   motion vector  m = [w; v]   w: angular velocity, v: linear velocity of the body point that is
//                               currently at F's origin.            ANGULAR PART FIRST.
//   force vector   f = [n; f]   n: moment about F's origin, f: linear force.
// Their pairing m . f = w . n + v . f is power, and is frame independent.
//
// Coordinate transforms. B_X_A maps motion vectors from A coordinates to B coordinates:
//   B_X_A = [ E      0 ]      E = B_R_A (rotates A coordinates into B coordinates)
//           [ -E[r]x E ]      r = position of B's origin relative to A's origin, in A coordinates
// Forces transform with the dual B_X_A^* = B_X_A^{-T} = [E, -E[r]x; 0, E], and B_X_A^T = A_X_B^*
// maps forces from B coordinates back to A coordinates (used in the RNEA backward pass).
// SpatialTransform::fromPose(a_T_b) builds B_X_A from the usual homogeneous pose of B in A.
//
// Cross products:
//   v x  m = [w x mw; w x mv + v x mw]          (motion, "crm")
//   v x* f = [w x n + v x f; w x f]             (force,  "crf"),  v x* = -(v x)^T
//
// Spatial inertia of a rigid body, about F's origin, F's axes:
//   I = [ Ibar   [h]x ]     m mass, c centre of mass, h = m c (first moment),
//       [ -[h]x  m 1  ]     Ibar = I_c - m [c]x [c]x  (rotational inertia about F's origin)
// so that I [w; v] = [Ibar w + h x v; m v - h x w] (angular momentum about the origin; linear
// momentum). Inertias of bodies rigidly joined and expressed in the same frame simply add.

#include <amc/core/types.hpp>

namespace amc::dynamics {

using MotionVector = Vector6;  ///< [angular; linear]
using ForceVector = Vector6;   ///< [moment; force]

/// [v]x, the matrix with [v]x u = v x u.
[[nodiscard]] inline Matrix3 skew(const Vector3& v) noexcept {
  Matrix3 S;
  S << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return S;
}

/// v x m for motion vectors v, m.
[[nodiscard]] inline MotionVector crossMotion(const MotionVector& v,
                                              const MotionVector& m) noexcept {
  const Vector3 w = v.head<3>();
  const Vector3 vl = v.tail<3>();
  MotionVector out;
  out.head<3>() = w.cross(m.head<3>());
  out.tail<3>() = w.cross(m.tail<3>()) + vl.cross(m.head<3>());
  return out;
}

/// v x* f for a motion vector v and a force vector f.
[[nodiscard]] inline ForceVector crossForce(const MotionVector& v, const ForceVector& f) noexcept {
  const Vector3 w = v.head<3>();
  const Vector3 vl = v.tail<3>();
  ForceVector out;
  out.head<3>() = w.cross(f.head<3>()) + vl.cross(f.tail<3>());
  out.tail<3>() = w.cross(f.tail<3>());
  return out;
}

/// 6x6 matrix of v x (for tests and documentation; the algorithms use crossMotion).
[[nodiscard]] inline Matrix6 crossMotionMatrix(const MotionVector& v) noexcept {
  Matrix6 X = Matrix6::Zero();
  X.topLeftCorner<3, 3>() = skew(v.head<3>());
  X.bottomLeftCorner<3, 3>() = skew(v.tail<3>());
  X.bottomRightCorner<3, 3>() = skew(v.head<3>());
  return X;
}

/// Plücker transform B_X_A (see the header comment). Stored as (E, r), never as a 6x6 matrix.
struct SpatialTransform {
  Matrix3 E = Matrix3::Identity();  ///< B_R_A
  Vector3 r = Vector3::Zero();      ///< origin of B in A coordinates

  /// B_X_A from the pose of frame B in frame A (a_T_b: R = A_R_B, p = B's origin in A).
  [[nodiscard]] static SpatialTransform fromPose(const Pose& a_T_b) noexcept {
    return {a_T_b.linear().transpose(), a_T_b.translation()};
  }

  /// B_X_A m: motion vector from A to B coordinates. [E w; E (v - r x w)]
  [[nodiscard]] MotionVector apply(const MotionVector& m) const noexcept {
    const Vector3 w = m.head<3>();
    MotionVector out;
    out.head<3>() = E * w;
    out.tail<3>() = E * (m.tail<3>() - r.cross(w));
    return out;
  }

  /// B_X_A^* f: force vector from A to B coordinates. [E (n - r x f); E f]
  [[nodiscard]] ForceVector applyForce(const ForceVector& f) const noexcept {
    const Vector3 fl = f.tail<3>();
    ForceVector out;
    out.head<3>() = E * (f.head<3>() - r.cross(fl));
    out.tail<3>() = E * fl;
    return out;
  }

  /// A_X_B m = (B_X_A)^{-1} m: motion vector from B back to A coordinates.
  [[nodiscard]] MotionVector applyInverse(const MotionVector& m) const noexcept {
    const Vector3 w = E.transpose() * m.head<3>();
    MotionVector out;
    out.head<3>() = w;
    out.tail<3>() = E.transpose() * m.tail<3>() + r.cross(w);
    return out;
  }

  /// B_X_A^T f = A_X_B^* f: force vector from B back to A coordinates. [E^T n + r x E^T f; E^T f]
  [[nodiscard]] ForceVector applyTransposeForce(const ForceVector& f) const noexcept {
    const Vector3 fl = E.transpose() * f.tail<3>();
    ForceVector out;
    out.head<3>() = E.transpose() * f.head<3>() + r.cross(fl);
    out.tail<3>() = fl;
    return out;
  }

  /// A_X_B.
  [[nodiscard]] SpatialTransform inverse() const noexcept { return {E.transpose(), -(E * r)}; }

  /// Composition: (C_X_B) * (B_X_A) = C_X_A.
  [[nodiscard]] SpatialTransform operator*(const SpatialTransform& b_X_a) const noexcept {
    return {E * b_X_a.E, b_X_a.r + b_X_a.E.transpose() * r};
  }

  /// The 6x6 matrix [E 0; -E[r]x E] (tests and documentation).
  [[nodiscard]] Matrix6 matrix() const noexcept {
    Matrix6 X = Matrix6::Zero();
    X.topLeftCorner<3, 3>() = E;
    X.bottomLeftCorner<3, 3>() = -E * skew(r);
    X.bottomRightCorner<3, 3>() = E;
    return X;
  }
};

/// Spatial inertia (m, h = m c, Ibar about the frame origin). See the header comment.
struct SpatialInertia {
  double mass = 0.0;
  Vector3 h = Vector3::Zero();         ///< first moment of mass m c
  Matrix3 I_origin = Matrix3::Zero();  ///< rotational inertia about the frame origin

  /// From mass, centre of mass and rotational inertia about the COM (all in this frame).
  [[nodiscard]] static SpatialInertia fromMassComInertia(double mass, const Vector3& com,
                                                         const Matrix3& inertia_com) noexcept {
    // Ibar = Ic - m [c]x[c]x = Ic + m (|c|^2 1 - c c^T); the second form is exactly symmetric.
    return {mass, mass * com,
            inertia_com + mass * (com.squaredNorm() * Matrix3::Identity() - com * com.transpose())};
  }

  /// I m: momentum of the body moving with spatial velocity m.
  [[nodiscard]] ForceVector operator*(const MotionVector& m) const noexcept {
    const Vector3 w = m.head<3>();
    const Vector3 v = m.tail<3>();
    ForceVector out;
    out.head<3>() = I_origin * w + h.cross(v);
    out.tail<3>() = mass * v - h.cross(w);
    return out;
  }

  [[nodiscard]] SpatialInertia operator+(const SpatialInertia& o) const noexcept {
    return {mass + o.mass, h + o.h, I_origin + o.I_origin};
  }
  SpatialInertia& operator+=(const SpatialInertia& o) noexcept {
    mass += o.mass;
    h += o.h;
    I_origin += o.I_origin;
    return *this;
  }

  /// This inertia (given in child frame B) expressed in parent frame A, where b_X_a = B_X_A:
  /// I_A = B_X_A^T I_B B_X_A. Closed form with R = A_R_B = E^T, p = r, y = R h:
  ///   h_A = y + m p,   Ibar_A = R Ibar_B R^T - [p]x [y]x - [y + m p]x [p]x.
  [[nodiscard]] SpatialInertia expressedInParent(const SpatialTransform& b_X_a) const noexcept {
    const Matrix3 R = b_X_a.E.transpose();
    const Vector3& p = b_X_a.r;
    const Vector3 y = R * h;
    const Vector3 h_parent = y + mass * p;
    const Matrix3 P = skew(p);
    return {mass, h_parent, R * I_origin * R.transpose() - P * skew(y) - skew(h_parent) * P};
  }

  /// Centre of mass (this frame). Zero for a massless inertia.
  [[nodiscard]] Vector3 com() const noexcept {
    return mass > 0.0 ? Vector3(h / mass) : Vector3::Zero();
  }

  /// Rotational inertia about the centre of mass (this frame's axes).
  [[nodiscard]] Matrix3 inertiaAboutCom() const noexcept {
    const Vector3 c = com();
    return I_origin - mass * (c.squaredNorm() * Matrix3::Identity() - c * c.transpose());
  }

  /// The 6x6 matrix [Ibar [h]x; -[h]x m 1] (tests and documentation).
  [[nodiscard]] Matrix6 matrix() const noexcept {
    Matrix6 M = Matrix6::Zero();
    M.topLeftCorner<3, 3>() = I_origin;
    M.topRightCorner<3, 3>() = skew(h);
    M.bottomLeftCorner<3, 3>() = -skew(h);
    M.bottomRightCorner<3, 3>() = mass * Matrix3::Identity();
    return M;
  }
};

}  // namespace amc::dynamics
