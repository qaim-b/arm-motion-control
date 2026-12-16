#pragma once
// Joint velocity from encoder positions: backward difference, then a first-order low-pass.
//
//   raw_k = (q_k - q_{k-1}) / dt
//   v_k   = v_{k-1} + alpha (raw_k - v_{k-1}),   alpha = 1 - exp(-2 pi f_c dt)
//
// alpha is the exact discretisation of the continuous filter v' = 2 pi f_c (raw - v). The
// difference alone amplifies encoder noise by sqrt(2)/dt (white noise of std sigma becomes
// sqrt(2) sigma / dt in velocity); the filter averages it, at the cost of a lag of about
// 1 / (2 pi f_c) (1.6 ms at 100 Hz). update() is noexcept and allocation-free.

#include <amc/core/types.hpp>

namespace amc::control {

class VelocityEstimator {
 public:
  /// Throws std::invalid_argument unless dt > 0 and cutoff_hz > 0.
  VelocityEstimator(double dt, double cutoff_hz);

  /// Start from rest at q.
  void reset(const JointVector& q) noexcept;
  /// Feed the next position sample; returns the velocity estimate.
  const JointVector& update(const JointVector& q) noexcept;

  [[nodiscard]] const JointVector& velocity() const noexcept { return v_; }
  [[nodiscard]] double alpha() const noexcept { return alpha_; }

 private:
  double dt_;
  double alpha_;
  JointVector q_prev_ = JointVector::Zero();
  JointVector v_ = JointVector::Zero();
};

}  // namespace amc::control
