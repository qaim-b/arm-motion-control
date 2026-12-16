#pragma once
// Rigid-body dynamics of the 6-joint arm: inverse dynamics (RNEA), mass matrix (CRBA), gravity,
// Coriolis/centrifugal torques, forward dynamics, and a payload on the last link.
//
// Equation of motion (joint space, n = 6):
//   tau = M(q) qdd + C(q, qd) qd + g(q) + D qd
//   M(q)  = M_rb(q) + diag(armature)      rigid-body mass matrix plus reflected rotor inertia
//   D     = diag(damping)                 viscous joint damping
// This is exactly what MuJoCo's mj_inverse returns for a hinge chain when constraints are off
// (qfrc_inverse = M qacc + qfrc_bias - qfrc_passive, with armature inside M and damping inside
// qfrc_passive). Both extras come from the MuJoCo model (Link::armature, Link::damping) and can be
// switched off with DynamicsOptions. Dry friction (Link::frictionloss) is NOT modelled: in MuJoCo
// it is a constraint, not a smooth force, and it belongs to the plant, not to the controller's
// model (see docs/notes/M4-dynamics.md).
//
// Algorithms (Featherstone, "Rigid Body Dynamics Algorithms", 2008; notation in spatial.hpp):
//   inverseDynamics  RNEA, two passes over the chain (src/dynamics/rnea.cpp)
//   massMatrix       CRBA (src/dynamics/crba.cpp)
// Both work in link-local coordinates. Link i's frame is the MuJoCo body frame (RobotModel), its
// joint transform is linkLocalPose(), and its motion subspace is S_i = [axis; anchor x axis].
// Gravity enters as a fictitious upward acceleration of the base (a_0 = -g).
//
// Every per-cycle function is noexcept and allocation-free. The model is a value type (copy it to
// make a perturbed controller model, see setLinkInertia()).

#include <array>

#include <amc/core/types.hpp>
#include <amc/dynamics/spatial.hpp>
#include <amc/model/robot_model.hpp>

namespace amc::dynamics {

struct DynamicsOptions {
  /// Add Link::armature (rotor inertia reflected through the gearbox) to M's diagonal, i.e.
  /// armature_i * qdd_i to tau_i. MuJoCo does the same, so this is on to match mj_inverse.
  bool include_armature = true;
  /// Add Link::damping * qd_i to tau_i (MuJoCo's passive damping force, with the sign flipped).
  bool include_damping = true;
};

/// A rigid payload (e.g. a grasped box), fixed to the TOOL frame (RobotModel::tipTTool(), the
/// suction-cup face; tool z points out of the cup, into the box).
struct Payload {
  double mass = 0.0;                      ///< kg
  Vector3 com = Vector3::Zero();          ///< centre of mass, tool frame (m)
  Matrix3 inertia_com = Matrix3::Zero();  ///< rotational inertia about the COM, tool axes (kg m^2)

  /// Solid homogeneous cuboid with full edge lengths `size`, whose centre/axes are `tool_T_box`.
  [[nodiscard]] static Payload solidBox(double mass, const Vector3& size,
                                        const Pose& tool_T_box) noexcept;
};

class DynamicsModel {
 public:
  /// Copies the chain (frames, axes, inertias, armature, damping, gravity) from `robot`.
  explicit DynamicsModel(const RobotModel& robot, const DynamicsOptions& options = {});

  [[nodiscard]] const RobotModel& robot() const noexcept { return robot_; }
  [[nodiscard]] const DynamicsOptions& options() const noexcept { return options_; }

  // ---------------------------------------------------------------- parameters
  /// Inertia of link i (link frame), as read from the model or set below. Excludes the payload.
  [[nodiscard]] const LinkInertia& linkInertia(int i) const noexcept {
    return link_inertia_[static_cast<std::size_t>(i)];
  }
  /// Replace link i's inertia (link frame), e.g. a +-10% mass error for a mismatched model.
  void setLinkInertia(int i, const LinkInertia& inertia) noexcept;

  /// Attach a payload to the last link (added to its spatial inertia). Replaces any previous one.
  void setPayload(const Payload& payload) noexcept;
  void clearPayload() noexcept;
  [[nodiscard]] const Payload& payload() const noexcept { return payload_; }
  [[nodiscard]] bool hasPayload() const noexcept { return payload_.mass > 0.0; }

  /// Spatial inertia of link i in its own frame, payload included for the last link.
  [[nodiscard]] const SpatialInertia& spatialInertia(int i) const noexcept {
    return inertia_[static_cast<std::size_t>(i)];
  }
  /// Motion subspace of joint i in link i's frame: S_i = [axis; anchor x axis].
  [[nodiscard]] const MotionVector& motionSubspace(int i) const noexcept {
    return S_[static_cast<std::size_t>(i)];
  }
  /// Gravity in base-frame coordinates.
  [[nodiscard]] const Vector3& gravityInBase() const noexcept { return gravity_base_; }

  // ---------------------------------------------------------------- algorithms
  /// RNEA: tau = M(q) qdd + C(q, qd) qd + g(q) + D qd.
  [[nodiscard]] JointVector inverseDynamics(const JointVector& q, const JointVector& qd,
                                            const JointVector& qdd) const noexcept;

  /// Gravity torques g(q) = RNEA(q, 0, 0).
  [[nodiscard]] JointVector gravity(const JointVector& q) const noexcept;

  /// Coriolis and centrifugal torques C(q, qd) qd = RNEA(q, qd, 0) with gravity and damping off.
  [[nodiscard]] JointVector coriolis(const JointVector& q, const JointVector& qd) const noexcept;

  /// Everything except the inertial term: C(q, qd) qd + g(q) + D qd = RNEA(q, qd, 0).
  [[nodiscard]] JointVector bias(const JointVector& q, const JointVector& qd) const noexcept;

  /// CRBA: joint-space mass matrix M(q) (symmetric positive definite), armature included.
  [[nodiscard]] Matrix6 massMatrix(const JointVector& q) const noexcept;

  /// Forward dynamics qdd = M(q)^{-1} (tau - bias(q, qd)), via a 6x6 Cholesky factorisation.
  [[nodiscard]] JointVector forwardDynamics(const JointVector& q, const JointVector& qd,
                                            const JointVector& tau) const noexcept;

  /// RNEA without damping, with gravity scaled by `gravity_scale` (0 or 1). The building block of
  /// the functions above, public for the TOPP-RA torque coefficients and for tests.
  [[nodiscard]] JointVector rnea(const JointVector& q, const JointVector& qd,
                                 const JointVector& qdd, double gravity_scale) const noexcept;

 private:
  void updateLastLinkInertia() noexcept;

  RobotModel robot_;
  DynamicsOptions options_;
  std::array<LinkInertia, kNumJoints> link_inertia_{};
  Payload payload_;
  std::array<SpatialInertia, kNumJoints> inertia_{};  // effective, link frames
  std::array<MotionVector, kNumJoints> S_{};
  JointVector armature_ = JointVector::Zero();  // zero if !include_armature
  JointVector damping_ = JointVector::Zero();   // zero if !include_damping
  Vector3 gravity_base_ = Vector3::Zero();
  Pose tip_T_tool_ = Pose::Identity();
};

}  // namespace amc::dynamics
