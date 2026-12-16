#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

#include <Eigen/Cholesky>

#include <amc/core/so3.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/jacobian.hpp>
#include <amc/kinematics/numeric_ik.hpp>

namespace amc {
namespace {

constexpr double kAtLimit = 1e-12;  // rad: a joint this close to a bound counts as on it

// SplitMix64 step: a tiny deterministic generator for restart configurations.
std::uint64_t splitMix(std::uint64_t& state) noexcept {
  std::uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
  z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31U);
}

double unitFromState(std::uint64_t& state) noexcept {
  return static_cast<double>(splitMix(state) >> 11U) * 0x1.0p-53;
}

// Restart stream derived from the seed's bits, so a solve is a pure function of its inputs.
std::uint64_t seedHash(const JointVector& seed) noexcept {
  std::uint64_t h = 0x243F6A8885A308D3ULL;
  for (int j = 0; j < kNumJoints; ++j) {
    std::uint64_t s = h ^ std::bit_cast<std::uint64_t>(seed[j]);
    h = splitMix(s);
  }
  return h;
}

// Shorten v to at most max_norm.
template <typename Vec>
void clampNorm(Vec&& v, double max_norm) noexcept {
  const double n = v.norm();
  if (n > max_norm) v *= max_norm / n;
}

}  // namespace

NumericIk::NumericIk(const RobotModel& model, const NumericIkOptions& options)
    : model_(&model), options_(options), lower_(model.lowerLimits()), upper_(model.upperLimits()) {
  for (int j = 0; j < kNumJoints; ++j) {
    periodic_[static_cast<std::size_t>(j)] = (upper_[j] - lower_[j]) >= kTwoPi - 1e-9;
  }
}

void NumericIk::applyLimits(JointVector& q) const noexcept {
  for (int j = 0; j < kNumJoints; ++j) {
    if (periodic_[static_cast<std::size_t>(j)]) {
      while (q[j] > upper_[j])
        q[j] -= kTwoPi;
      while (q[j] < lower_[j])
        q[j] += kTwoPi;
    } else {
      q[j] = std::clamp(q[j], lower_[j], upper_[j]);
    }
  }
}

NumericIkResult NumericIk::solve(const Pose& world_T_tool, const JointVector& seed) const noexcept {
  const NumericIkOptions& opt = options_;
  const bool check_position = opt.weights.head<3>().maxCoeff() > 0.0;
  const bool check_orientation = opt.weights.tail<3>().maxCoeff() > 0.0;

  NumericIkResult result;
  JointVector q = seed;
  applyLimits(q);
  FkResult fk;
  Jacobian J;

  // Best configuration seen (returned if nothing converges) and restart bookkeeping.
  JointVector best_q = q;
  double best_cost = std::numeric_limits<double>::infinity();
  double best_ep = 0;
  double best_er = 0;
  double window_cost = std::numeric_limits<double>::infinity();
  int window_start = 0;
  std::uint64_t restart_state = seedHash(seed);

  for (int iter = 0;; ++iter) {
    forwardKinematics(*model_, q, fk);
    const Vector6 e = poseError(world_T_tool, fk.tool);
    const double ep = e.head<3>().norm();
    const double er = e.tail<3>().norm();
    const bool done = (!check_position || ep <= opt.position_tolerance) &&
                      (!check_orientation || er <= opt.orientation_tolerance);
    const double cost = 0.5 * e.dot(opt.weights.cwiseProduct(e));
    if (cost < best_cost) {
      best_cost = cost;
      best_q = q;
      best_ep = ep;
      best_er = er;
    }
    if (done) {
      result.q = q;
      result.converged = true;
      result.iterations = iter;
      result.position_error = ep;
      result.orientation_error = er;
      return result;
    }
    if (iter >= opt.max_iterations) {
      result.q = best_q;
      result.converged = false;
      result.iterations = iter;
      result.position_error = best_ep;
      result.orientation_error = best_er;
      return result;
    }

    if (opt.restart_on_stagnation) {
      if (cost < opt.stagnation_ratio * window_cost) {
        window_cost = cost;
        window_start = iter;
      } else if (iter - window_start >= opt.stagnation_window) {
        for (int j = 0; j < kNumJoints; ++j) {
          q[j] = lower_[j] + (upper_[j] - lower_[j]) * unitFromState(restart_state);
        }
        ++result.restarts;
        window_cost = std::numeric_limits<double>::infinity();
        window_start = iter;
        continue;  // this iteration is spent on the restart
      }
    }

    Vector6 e_step = e;
    clampNorm(e_step.head<3>(), opt.max_position_error_step);
    clampNorm(e_step.tail<3>(), opt.max_orientation_error_step);

    toolJacobian(*model_, fk, J);
    const Vector6 we = opt.weights.cwiseProduct(e_step);
    const double E = 0.5 * e_step.dot(we);
    const double lambda = opt.damping_scale * E + opt.damping_min;
    const Matrix6 JtWJ = J.transpose() * opt.weights.asDiagonal() * J;
    const JointVector g = J.transpose() * we;

    // Damped Gauss-Newton step; joints held at a limit get dq = 0 and the rest is re-solved.
    std::array<bool, kNumJoints> locked{};
    JointVector dq;
    Eigen::LLT<Matrix6> llt;
    for (int pass = 0; pass <= kNumJoints; ++pass) {
      Matrix6 H = JtWJ + lambda * Matrix6::Identity();
      JointVector rhs = g;
      for (int j = 0; j < kNumJoints; ++j) {
        if (!locked[static_cast<std::size_t>(j)]) continue;
        H.row(j).setZero();
        H.col(j).setZero();
        H(j, j) = 1.0;
        rhs[j] = 0.0;
      }
      llt.compute(H);
      dq = llt.solve(rhs);
      // H is SPD for lambda > 0; if roundoff says otherwise, fall back to a gradient step.
      if (llt.info() != Eigen::Success || !dq.allFinite()) dq = rhs;
      if (!opt.lock_saturated_joints) break;
      bool newly_locked = false;
      for (int j = 0; j < kNumJoints; ++j) {
        const auto uj = static_cast<std::size_t>(j);
        if (periodic_[uj] || locked[uj]) continue;
        const bool pushes_up = q[j] >= upper_[j] - kAtLimit && dq[j] > 0.0;
        const bool pushes_down = q[j] <= lower_[j] + kAtLimit && dq[j] < 0.0;
        if (pushes_up || pushes_down) {
          locked[uj] = true;
          newly_locked = true;
        }
      }
      if (!newly_locked) break;
    }

    if (opt.null_space_gain > 0.0) {
      JointVector z;
      for (int j = 0; j < kNumJoints; ++j) {
        const auto uj = static_cast<std::size_t>(j);
        const double d = periodic_[uj] ? wrapToPi(seed[j] - q[j]) : seed[j] - q[j];
        z[j] = locked[uj] ? 0.0 : opt.null_space_gain * d;
      }
      // Remove the part of z the task would see: z - (H^-1 J^T W J) z.
      JointVector Pz = llt.solve(JtWJ * z);
      for (int j = 0; j < kNumJoints; ++j) {
        if (locked[static_cast<std::size_t>(j)]) Pz[j] = 0.0;
      }
      dq += z - Pz;
    }

    const double largest = dq.cwiseAbs().maxCoeff();
    if (largest > opt.max_step) dq *= opt.max_step / largest;
    q += dq;
    applyLimits(q);
  }
}

}  // namespace amc
