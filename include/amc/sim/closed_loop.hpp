#pragma once
// Run a joint controller against the plant along a sampled trajectory, and measure how well it
// tracks (M6).
//
// Per 1 ms cycle k:
//   q_meas = plant.measuredPositions()            encoder (noise, quantisation)
//   qd_est = VelocityEstimator(q_meas)            filtered backward difference
//   tau    = controller(reference[k], q_meas, qd_est)
//   error  = reference[k].q - true q              recorded (true state, evaluation only)
//   plant.step(tau)                               saturation, delay, physics
// After the trajectory ends, the final point is held for `settle_time` (errors still count).
// The tool error is |p_tool(true q) - p_tool(q_ref)|, both from our FK (M1).

#include <vector>

#include <amc/control/joint_controllers.hpp>
#include <amc/core/types.hpp>
#include <amc/sim/plant.hpp>
#include <amc/trajectory/trajectory.hpp>

namespace amc::sim {

struct TrackingOptions {
  double settle_time = 0.25;          ///< s, hold the final point after the trajectory
  double velocity_cutoff_hz = 100.0;  ///< VelocityEstimator cut-off
  bool record = false;                ///< keep every cycle in TrackingResult::samples
};

struct TrackingSample {
  double t = 0;
  JointVector q_ref = JointVector::Zero();
  JointVector error = JointVector::Zero();  ///< q_ref - true q (rad)
  double ee_error = 0;                      ///< m
  JointVector tau = JointVector::Zero();    ///< torque applied by the plant in this cycle
  bool saturated = false;                   ///< this cycle's command was clamped
};

struct TrackingResult {
  int cycles = 0;
  double rms_joint_error = 0;   ///< rad, sqrt of the mean of e_j^2 over cycles and joints
  double max_joint_error = 0;   ///< rad, max |e_j| over cycles and joints
  int worst_joint = -1;         ///< joint of max_joint_error
  double rms_ee_error = 0;      ///< m, RMS over cycles of the tool position error
  double max_ee_error = 0;      ///< m
  double final_ee_error = 0;    ///< m, at the last cycle (end of the settle time)
  double max_torque_ratio = 0;  ///< max |tau_applied_j| / tau_max_j
  /// RMS over cycles and joints of (tau_k - tau_{k-1}) / tau_max: torque jitter from noise
  /// amplification by the feedback gains (what makes motors buzz).
  double rms_torque_step = 0;
  int saturated_cycles = 0;  ///< cycles with a clamped command
  std::vector<TrackingSample> samples;
};

/// Throws std::invalid_argument if the trajectory is empty or its dt is not the plant's control
/// period. The plant is reset to the first point at rest, holding its feed-forward torque.
[[nodiscard]] TrackingResult trackTrajectory(Plant& plant, control::JointController& controller,
                                             const trajectory::SampledTrajectory& reference,
                                             const TrackingOptions& options = {});

}  // namespace amc::sim
