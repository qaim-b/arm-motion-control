#include <stdexcept>
#include <utility>

#include <amc/control/joint_controllers.hpp>

namespace amc::control {

PdGains PdGains::fromBandwidth(const dynamics::DynamicsModel& model, const JointVector& q_ref,
                               double natural_frequency, double damping_ratio) {
  if (!(natural_frequency > 0.0) || !(damping_ratio > 0.0)) {
    throw std::invalid_argument("PdGains::fromBandwidth: wn and zeta must be > 0");
  }
  const JointVector inertia = model.massMatrix(q_ref).diagonal();
  PdGains g;
  g.kp = inertia * natural_frequency * natural_frequency;
  g.kd = inertia * 2.0 * damping_ratio * natural_frequency;
  return g;
}

PdGravityController::PdGravityController(dynamics::DynamicsModel model, const PdGains& gains)
    : model_(std::move(model)), gains_(gains) {}

void PdGravityController::compute(const trajectory::TrajectoryPoint& reference,
                                  const JointVector& q, const JointVector& qd,
                                  JointVector& tau) noexcept {
  tau = gains_.kp.cwiseProduct(reference.q - q) + gains_.kd.cwiseProduct(reference.qd - qd) +
        model_.gravity(q);
}

ComputedTorqueController::ComputedTorqueController(dynamics::DynamicsModel model,
                                                   double natural_frequency, double damping_ratio)
    : model_(std::move(model)), wn_(natural_frequency), zeta_(damping_ratio) {
  if (!(natural_frequency > 0.0) || !(damping_ratio > 0.0)) {
    throw std::invalid_argument("ComputedTorqueController: wn and zeta must be > 0");
  }
}

void ComputedTorqueController::compute(const trajectory::TrajectoryPoint& reference,
                                       const JointVector& q, const JointVector& qd,
                                       JointVector& tau) noexcept {
  const JointVector v =
      reference.qdd + (wn_ * wn_) * (reference.q - q) + (2.0 * zeta_ * wn_) * (reference.qd - qd);
  tau = model_.inverseDynamics(q, qd, v);
}

}  // namespace amc::control
