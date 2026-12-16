#pragma once
// Numeric IK: damped least squares (Levenberg-Marquardt) with error-adaptive damping.
//
// Each iteration, with e = [p_target - p; log(R_target R^T)] (world axes, see so3.hpp) and the
// tool Jacobian J (jacobian.hpp):
//   lambda = damping_scale * E + damping_min,   E = 0.5 e^T W e        (Sugihara 2011)
//   dq     = (J^T W J + lambda I)^-1 J^T W e
//   dq    += (I - P) * null_space_gain * (seed - q)   (optional, P = (J^T W J + lambda I)^-1 J^T W
//   J) dq    scaled so that max |dq_i| <= max_step;  q <- limits(q + dq)
// Far from the target E is large, so the step is short and gradient-like; near it lambda -> 0
// and the step becomes Gauss-Newton (quadratic convergence). damping_min is tiny (1e-12) so that
// it does not slow the final iterations at near-singular targets, where sigma_min(J)^2 can be
// ~1e-6; the max_step cap is what keeps steps bounded there.
//
// Joint limits: joints whose range spans at least 2 pi are wrapped back into the range (they are
// periodic, so nothing is lost). The others use an active set: a joint on a limit whose step
// points outward is held fixed and the step is re-solved for the rest (plain clamping would
// waste the step and pin the UR elbow at +-pi).
//
// Restarts: the pose error has genuine local minima (~10% of random seed/target pairs for the
// UR5e). If the cost E has not dropped below stagnation_ratio times its value at the start of the
// current window within `stagnation_window` iterations, the solver restarts from a pseudo-random
// configuration (deterministic: derived from the seed's bits). Every iteration of every attempt
// counts towards max_iterations. Disable restarts when the answer must stay near the seed. The
// best configuration seen is returned if nothing converges. The defaults come from the sweep in
// bench/numeric_ik_sweep.cpp (docs/results/m1_numeric_ik_sweep.csv, tuned on sampler seed 7).
//
// Noexcept and allocation-free. Keeps a pointer to the RobotModel (must outlive the solver).

#include <array>
#include <limits>

#include <amc/core/types.hpp>
#include <amc/model/robot_model.hpp>

namespace amc {

struct NumericIkOptions {
  int max_iterations = 100;
  double position_tolerance = 1e-6;     ///< m
  double orientation_tolerance = 1e-6;  ///< rad
  /// Error weights W = diag(weights). Zero orientation weights give position-only IK.
  Vector6 weights = Vector6::Ones();
  double damping_scale = 0.1;  ///< lambda = damping_scale * E + damping_min
  double damping_min = 1e-12;
  double max_step = 1.0;         ///< rad, cap on max |dq_i| per iteration
  double null_space_gain = 0.0;  ///< > 0: pull towards the seed in the task null space
  /// Error clamping: the error used for one step is shortened to at most these norms.
  double max_position_error_step = std::numeric_limits<double>::infinity();     ///< m
  double max_orientation_error_step = std::numeric_limits<double>::infinity();  ///< rad
  /// Active-set handling of non-periodic joint limits (see above); false = plain clamping.
  bool lock_saturated_joints = true;
  /// Restart from a pseudo-random configuration when stuck (see above).
  bool restart_on_stagnation = true;
  int stagnation_window = 5;      ///< iterations
  double stagnation_ratio = 0.5;  ///< required cost reduction factor per window
};

struct NumericIkResult {
  JointVector q = JointVector::Zero();
  bool converged = false;
  int iterations = 0;         ///< updates applied over all attempts (0: the seed already solves it)
  int restarts = 0;           ///< attempts started after the first
  double position_error = 0;  ///< m, at the returned q
  double orientation_error = 0;  ///< rad, at the returned q
};

class NumericIk {
 public:
  explicit NumericIk(const RobotModel& model, const NumericIkOptions& options = {});

  /// Solve for a world-frame tool pose (world_T_tool) starting from `seed`.
  [[nodiscard]] NumericIkResult solve(const Pose& world_T_tool,
                                      const JointVector& seed) const noexcept;

  [[nodiscard]] const NumericIkOptions& options() const noexcept { return options_; }

  /// Apply the joint-limit rule used by the solver (wrap periodic joints, clamp the rest).
  void applyLimits(JointVector& q) const noexcept;

 private:
  const RobotModel* model_;
  NumericIkOptions options_;
  JointVector lower_;
  JointVector upper_;
  std::array<bool, kNumJoints> periodic_{};
};

}  // namespace amc
