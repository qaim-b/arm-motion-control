#include "control_checks.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <random>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <amc/trajectory/spline_path.hpp>
#include <amc/trajectory/toppra.hpp>

#include "trajectory_checks.hpp"

namespace amc::testing {

std::vector<trajectory::SampledTrajectory> benchmarkTrajectories(const RobotModel& robot,
                                                                 int count) {
  const dynamics::DynamicsModel dyn(robot);
  const trajectory::Toppra toppra(trajectory::KinematicLimits::ur5e(), dyn);
  std::vector<trajectory::SampledTrajectory> out;
  for (const auto& waypoints : referencePaths(robot, count, 5)) {
    const trajectory::SplinePath path(waypoints);
    trajectory::PathParameterization p = toppra.solve(path);
    if (!p.ok()) throw std::runtime_error("benchmarkTrajectories: TOPP-RA failed");
    const trajectory::TimedPath timed(path, std::move(p));
    out.push_back(trajectory::sampleTrajectory(timed, 1e-3, &dyn));
  }
  return out;
}

dynamics::DynamicsModel mismatchedModel(const RobotModel& robot, double fraction,
                                        std::uint64_t seed, JointVector* factors) {
  dynamics::DynamicsModel model(robot);
  std::mt19937_64 rng(seed);
  for (int i = 0; i < kNumJoints; ++i) {
    const double f = (rng() & 1U) != 0U ? 1.0 + fraction : 1.0 - fraction;
    LinkInertia li = model.linkInertia(i);
    li.mass *= f;
    li.inertia_com *= f;
    model.setLinkInertia(i, li);
    if (factors != nullptr) (*factors)[i] = f;
  }
  return model;
}

void TrackingSummary::add(const sim::TrackingResult& r) {
  // Accumulate sums of squares through the RMS values (rms^2 * count).
  const double n_old = cycles;
  const double n_new = r.cycles;
  const double joint_sq = rms_joint_error * rms_joint_error * n_old * kNumJoints +
                          r.rms_joint_error * r.rms_joint_error * n_new * kNumJoints;
  const double ee_sq =
      rms_ee_error * rms_ee_error * n_old + r.rms_ee_error * r.rms_ee_error * n_new;
  const double step_sq = rms_torque_step * rms_torque_step * n_old * kNumJoints +
                         r.rms_torque_step * r.rms_torque_step * n_new * kNumJoints;
  cycles += r.cycles;
  rms_joint_error = std::sqrt(joint_sq / (static_cast<double>(cycles) * kNumJoints));
  rms_ee_error = std::sqrt(ee_sq / cycles);
  rms_torque_step = std::sqrt(step_sq / (static_cast<double>(cycles) * kNumJoints));
  max_joint_error = std::max(max_joint_error, r.max_joint_error);
  if (r.max_ee_error > max_ee_error) {
    max_ee_error = r.max_ee_error;
    worst_run = runs;
  }
  max_final_ee_error = std::max(max_final_ee_error, r.final_ee_error);
  max_torque_ratio = std::max(max_torque_ratio, r.max_torque_ratio);
  saturated_cycles += r.saturated_cycles;
  ++runs;
}

std::string toJson(const TrackingSummary& s) {
  std::ostringstream o;
  o << std::setprecision(6) << "{\"runs\": " << s.runs << ", \"cycles\": " << s.cycles
    << ", \"rms_joint_error_rad\": " << s.rms_joint_error
    << ", \"max_joint_error_rad\": " << s.max_joint_error
    << ", \"rms_ee_error_mm\": " << 1e3 * s.rms_ee_error
    << ", \"max_ee_error_mm\": " << 1e3 * s.max_ee_error
    << ", \"max_final_ee_error_mm\": " << 1e3 * s.max_final_ee_error
    << ", \"max_torque_ratio\": " << s.max_torque_ratio
    << ", \"rms_torque_step\": " << s.rms_torque_step
    << ", \"saturated_cycles\": " << s.saturated_cycles << ", \"worst_run\": " << s.worst_run
    << "}";
  return o.str();
}

}  // namespace amc::testing
