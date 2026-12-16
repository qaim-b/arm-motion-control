// Composite Rigid Body Algorithm (Featherstone 2008, Table 6.2), link-local coordinates.
//
// The composite inertia Ic_i is the inertia of links i..n welded together (the subtree of i, a
// chain here), expressed in link i's frame. Column i of M is the joint torque needed to give
// joint i a unit acceleration from rest with no gravity: that accelerates the composite body
// Ic_i with S_i, which takes the spatial force F_i = Ic_i S_i, and every joint j <= i feels it:
//   Ic_i      = I_i + X_{i+1}^T Ic_{i+1} X_{i+1}       (tip to base)
//   F         = Ic_i S_i
//   M_ii      = S_i . F (+ armature_i)
//   M_ji      = S_j . (j_X_i^* F) for j < i,   M_ij = M_ji
// M is symmetric by construction (both triangles come from the same number) and positive
// definite because qd^T M qd = 2 x kinetic energy > 0 for qd != 0 (see the M4 note).

#include <array>

#include <amc/dynamics/dynamics_model.hpp>
#include <amc/kinematics/forward_kinematics.hpp>

namespace amc::dynamics {

Matrix6 DynamicsModel::massMatrix(const JointVector& q) const noexcept {
  std::array<SpatialTransform, kNumJoints> X;
  std::array<SpatialInertia, kNumJoints> Ic = inertia_;
  for (int i = 0; i < kNumJoints; ++i) {
    X[static_cast<std::size_t>(i)] =
        SpatialTransform::fromPose(linkLocalPose(robot_.link(i), q[i]));
  }

  Matrix6 M;
  for (int i = kNumJoints - 1; i >= 0; --i) {
    const auto k = static_cast<std::size_t>(i);
    if (i > 0) Ic[k - 1] += Ic[k].expressedInParent(X[k]);
    ForceVector F = Ic[k] * S_[k];
    M(i, i) = S_[k].dot(F) + armature_[i];
    for (int j = i; j > 0; --j) {
      F = X[static_cast<std::size_t>(j)].applyTransposeForce(F);  // to link j-1 coordinates
      const double m = S_[static_cast<std::size_t>(j - 1)].dot(F);
      M(j - 1, i) = m;
      M(i, j - 1) = m;
    }
  }
  return M;
}

}  // namespace amc::dynamics
