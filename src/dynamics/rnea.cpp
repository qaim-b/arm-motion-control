// Recursive Newton-Euler Algorithm (Featherstone 2008, Table 5.1), link-local coordinates.
//
// Pass 1, base to tip (kinematics and the force each link needs):
//   X_i  = i_X_{i-1}(q_i)                          joint transform (parent coords -> link coords)
//   v_i  = X_i v_{i-1} + S_i qd_i                  spatial velocity
//   a_i  = X_i a_{i-1} + S_i qdd_i + v_i x S_i qd_i  spatial acceleration (S_i is constant in
//                                                    link coordinates, so Sdot_i = v_i x S_i)
//   f_i  = I_i a_i + v_i x* I_i v_i                net force on link i (Newton-Euler)
// with v_0 = 0 and a_0 = -g (gravity as an upward acceleration of the base: every link then
// "needs" the force that holds it up, so no separate gravity term is required).
//
// Pass 2, tip to base (forces flow back through the joints):
//   tau_i     = S_i . f_i                          joint torque = projection on the joint axis
//   f_{i-1}  += X_i^T f_i                          link i's joint force acts on its parent
//
// Cost: O(n), one joint transform and a handful of 3-vector cross products per link.

#include <array>

#include <amc/dynamics/dynamics_model.hpp>
#include <amc/kinematics/forward_kinematics.hpp>

namespace amc::dynamics {

JointVector DynamicsModel::rnea(const JointVector& q, const JointVector& qd, const JointVector& qdd,
                                double gravity_scale) const noexcept {
  std::array<SpatialTransform, kNumJoints> X;
  std::array<ForceVector, kNumJoints> f;

  MotionVector v_parent = MotionVector::Zero();
  MotionVector a_parent = MotionVector::Zero();
  a_parent.tail<3>() = -gravity_scale * gravity_base_;

  for (int i = 0; i < kNumJoints; ++i) {
    const auto k = static_cast<std::size_t>(i);
    X[k] = SpatialTransform::fromPose(linkLocalPose(robot_.link(i), q[i]));
    const MotionVector vJ = S_[k] * qd[i];
    const MotionVector v = X[k].apply(v_parent) + vJ;
    const MotionVector a = X[k].apply(a_parent) + S_[k] * qdd[i] + crossMotion(v, vJ);
    const SpatialInertia& I = inertia_[k];
    f[k] = I * a + crossForce(v, I * v);
    v_parent = v;
    a_parent = a;
  }

  JointVector tau;
  for (int i = kNumJoints - 1; i >= 0; --i) {
    const auto k = static_cast<std::size_t>(i);
    tau[i] = S_[k].dot(f[k]) + armature_[i] * qdd[i];
    if (i > 0) f[k - 1] += X[k].applyTransposeForce(f[k]);
  }
  return tau;
}

}  // namespace amc::dynamics
