#pragma once
// M6 helpers shared by tests/control and bench/m6_acceptance: the benchmark trajectories (the
// M5 reference paths, timed by TOPP-RA at full speed and sampled at 1 kHz), the mismatched
// controller model, and aggregation of tracking results over many trajectories.

#include <cstdint>
#include <string>
#include <vector>

#include <amc/core/types.hpp>
#include <amc/dynamics/dynamics_model.hpp>
#include <amc/model/robot_model.hpp>
#include <amc/sim/closed_loop.hpp>
#include <amc/trajectory/trajectory.hpp>

namespace amc::testing {

/// Gains used for every M6 result: natural frequency of the closed-loop error dynamics (rad/s),
/// damping ratio 1, and the velocity filter's cut-off. 80 rad/s is chosen from the gain sweep in
/// docs/results/m6_gain_sweep.csv: the highest tried at which PD + gravity, with the same wn, does
/// not saturate (it does at 100 and above), so both controllers are compared at one bandwidth.
/// See docs/notes/M6-control.md.
inline constexpr double kControlNaturalFrequency = 80.0;
inline constexpr double kVelocityCutoffHz = 100.0;

/// The first `count` M5 reference paths (testing::referencePaths, seed 5), timed by TOPP-RA with
/// KinematicLimits::ur5e() and the nominal dynamics (no payload), sampled every 1 ms with the
/// feed-forward torque. Throws if TOPP-RA fails on one.
[[nodiscard]] std::vector<trajectory::SampledTrajectory> benchmarkTrajectories(
    const RobotModel& robot, int count = 20);

/// The controller's model with every link's mass and rotational inertia scaled by 1 + fraction or
/// 1 - fraction (centre of mass unchanged), the sign of each link drawn from `seed`. The scale
/// factors are written to `factors` if given.
[[nodiscard]] dynamics::DynamicsModel mismatchedModel(const RobotModel& robot, double fraction,
                                                      std::uint64_t seed,
                                                      JointVector* factors = nullptr);

/// Tracking metrics over several trajectories: RMS over all cycles of all runs, max over all.
struct TrackingSummary {
  int runs = 0;
  int cycles = 0;
  double rms_joint_error = 0;     ///< rad
  double max_joint_error = 0;     ///< rad
  double rms_ee_error = 0;        ///< m
  double max_ee_error = 0;        ///< m
  double max_final_ee_error = 0;  ///< m, worst error at the end of the settle time
  double max_torque_ratio = 0;
  double rms_torque_step = 0;  ///< RMS over all cycles (see TrackingResult)
  int saturated_cycles = 0;
  int worst_run = -1;  ///< run with the largest max_ee_error
  void add(const sim::TrackingResult& r);
};

[[nodiscard]] std::string toJson(const TrackingSummary& s);

}  // namespace amc::testing
