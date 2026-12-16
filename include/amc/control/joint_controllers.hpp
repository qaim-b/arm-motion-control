#pragma once
// Joint-space tracking controllers (M6). Each control cycle the controller gets the reference
// point (q_d, qd_d, qdd_d, tau_ff from the TOPP-RA trajectory) and the measured position and
// estimated velocity, and returns the joint torque command.
//
//   e = q_d - q,   ed = qd_d - qd
//
//   PD + gravity compensation (PdGravityController):
//     tau = Kp e + Kd ed + g(q)
//   Joint-wise PD with the controller model's gravity torque. No inertia or Coriolis model, so
//   the PD terms must produce the whole acceleration torque: error grows with speed.
//
//   Computed torque (ComputedTorqueController), also called inverse-dynamics control:
//     tau = M(q) (qdd_d + wn^2 e + 2 zeta wn ed) + C(q, qd) qd + g(q)
//         = RNEA(q, qd, qdd_d + wn^2 e + 2 zeta wn ed)            (one RNEA call, M4)
//   If the model is exact, substituting tau into M qdd + C qd + g = tau gives the linear,
//   decoupled error dynamics  e'' + 2 zeta wn e' + wn^2 e = 0  on every joint: each joint
//   behaves like a unit mass-spring-damper with natural frequency wn and damping ratio zeta.
//   zeta = 1 (critical damping) is the fastest response without overshoot.
//
// compute() is noexcept and allocation-free (called at 1 kHz). Each controller keeps its own copy
// of the DynamicsModel (the "controller's model"), which can differ from the plant's (model
// mismatch) and can be given a payload with model().setPayload().

#include <amc/core/types.hpp>
#include <amc/dynamics/dynamics_model.hpp>
#include <amc/trajectory/trajectory.hpp>

namespace amc::control {

class JointController {
 public:
  virtual ~JointController() = default;
  [[nodiscard]] virtual const char* name() const noexcept = 0;
  /// Torque command for this cycle. q: measured position, qd: estimated velocity.
  virtual void compute(const trajectory::TrajectoryPoint& reference, const JointVector& q,
                       const JointVector& qd, JointVector& tau) noexcept = 0;

 protected:
  JointController() = default;
  JointController(const JointController&) = default;
  JointController& operator=(const JointController&) = default;
  JointController(JointController&&) = default;
  JointController& operator=(JointController&&) = default;
};

/// Diagonal PD gains (N m/rad, N m s/rad).
struct PdGains {
  JointVector kp = JointVector::Zero();
  JointVector kd = JointVector::Zero();

  /// Gains that give joint i the response of a mass-spring-damper with natural frequency wn
  /// (rad/s) and damping ratio zeta, if joint i alone moved the inertia M_ii(q_ref):
  ///   kp_i = M_ii wn^2,   kd_i = 2 zeta wn M_ii.
  /// This is the usual way to tune independent joint PD: same bandwidth as computed torque, but
  /// with one fixed inertia per joint instead of the full, configuration-dependent M(q).
  [[nodiscard]] static PdGains fromBandwidth(const dynamics::DynamicsModel& model,
                                             const JointVector& q_ref, double natural_frequency,
                                             double damping_ratio = 1.0);
};

class PdGravityController final : public JointController {
 public:
  PdGravityController(dynamics::DynamicsModel model, const PdGains& gains);
  [[nodiscard]] const char* name() const noexcept override { return "pd_gravity"; }
  void compute(const trajectory::TrajectoryPoint& reference, const JointVector& q,
               const JointVector& qd, JointVector& tau) noexcept override;
  [[nodiscard]] dynamics::DynamicsModel& model() noexcept { return model_; }
  [[nodiscard]] const PdGains& gains() const noexcept { return gains_; }

 private:
  dynamics::DynamicsModel model_;
  PdGains gains_;
};

class ComputedTorqueController final : public JointController {
 public:
  /// Throws std::invalid_argument unless natural_frequency > 0 and damping_ratio > 0.
  ComputedTorqueController(dynamics::DynamicsModel model, double natural_frequency,
                           double damping_ratio = 1.0);
  [[nodiscard]] const char* name() const noexcept override { return "computed_torque"; }
  void compute(const trajectory::TrajectoryPoint& reference, const JointVector& q,
               const JointVector& qd, JointVector& tau) noexcept override;
  [[nodiscard]] dynamics::DynamicsModel& model() noexcept { return model_; }
  [[nodiscard]] double naturalFrequency() const noexcept { return wn_; }
  [[nodiscard]] double dampingRatio() const noexcept { return zeta_; }

 private:
  dynamics::DynamicsModel model_;
  double wn_;
  double zeta_;
};

}  // namespace amc::control
