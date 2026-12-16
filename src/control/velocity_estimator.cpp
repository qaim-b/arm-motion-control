#include <cmath>
#include <stdexcept>

#include <amc/control/velocity_estimator.hpp>

namespace amc::control {

VelocityEstimator::VelocityEstimator(double dt, double cutoff_hz) : dt_(dt) {
  if (!(dt > 0.0) || !(cutoff_hz > 0.0)) {
    throw std::invalid_argument("VelocityEstimator: dt and cutoff must be > 0");
  }
  alpha_ = 1.0 - std::exp(-2.0 * kPi * cutoff_hz * dt);
}

void VelocityEstimator::reset(const JointVector& q) noexcept {
  q_prev_ = q;
  v_.setZero();
}

const JointVector& VelocityEstimator::update(const JointVector& q) noexcept {
  const JointVector raw = (q - q_prev_) / dt_;
  v_ += alpha_ * (raw - v_);
  q_prev_ = q;
  return v_;
}

}  // namespace amc::control
