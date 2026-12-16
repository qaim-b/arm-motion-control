#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <amc/control/velocity_estimator.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/sim/closed_loop.hpp>

namespace amc::sim {

TrackingResult trackTrajectory(Plant& plant, control::JointController& controller,
                               const trajectory::SampledTrajectory& reference,
                               const TrackingOptions& options) {
  const double dt = plant.controlPeriod();
  if (reference.points.empty()) throw std::invalid_argument("trackTrajectory: empty trajectory");
  if (std::abs(reference.dt - dt) > 1e-12) {
    throw std::invalid_argument("trackTrajectory: trajectory dt differs from the control period");
  }
  const auto& points = reference.points;
  const int n_ref = static_cast<int>(points.size());
  const int n_settle = static_cast<int>(std::lround(options.settle_time / dt));
  const int total = n_ref + n_settle;

  TrackingResult r;
  if (options.record) r.samples.reserve(static_cast<std::size_t>(total));
  const RobotModel& robot = plant.robot();
  const JointVector& tau_max = plant.torqueLimits();

  plant.reset(points.front().q, points.front().tau);
  control::VelocityEstimator estimator(dt, options.velocity_cutoff_hz);
  JointVector q_meas = plant.measuredPositions();
  estimator.reset(q_meas);

  trajectory::TrajectoryPoint ref = points.front();
  JointVector tau = JointVector::Zero();
  double sum_sq_joint = 0;
  double sum_sq_ee = 0;
  double sum_sq_step = 0;
  JointVector tau_prev = plant.appliedTorque();
  for (int k = 0; k < total; ++k) {
    if (k < n_ref) {
      ref = points[static_cast<std::size_t>(k)];
    } else {  // hold the final point (the trajectory ends at rest)
      ref.t = k * dt;
      ref.qd.setZero();
      ref.qdd.setZero();
    }
    if (k > 0) {
      q_meas = plant.measuredPositions();
      estimator.update(q_meas);
    }
    controller.compute(ref, q_meas, estimator.velocity(), tau);

    const JointVector q_true = plant.positions();
    const JointVector e = ref.q - q_true;
    const double ee =
        (toolPose(robot, q_true).translation() - toolPose(robot, ref.q).translation()).norm();
    plant.step(tau);

    Eigen::Index j = 0;
    const double e_max = e.cwiseAbs().maxCoeff(&j);
    if (e_max > r.max_joint_error) {
      r.max_joint_error = e_max;
      r.worst_joint = static_cast<int>(j);
    }
    sum_sq_joint += e.squaredNorm();
    sum_sq_ee += ee * ee;
    r.max_ee_error = std::max(r.max_ee_error, ee);
    r.final_ee_error = ee;
    r.max_torque_ratio = std::max(
        r.max_torque_ratio, plant.appliedTorque().cwiseAbs().cwiseQuotient(tau_max).maxCoeff());
    if (plant.saturated()) ++r.saturated_cycles;
    sum_sq_step += (plant.appliedTorque() - tau_prev).cwiseQuotient(tau_max).squaredNorm();
    tau_prev = plant.appliedTorque();
    if (options.record) {
      TrackingSample& s = r.samples.emplace_back();
      s.t = k * dt;
      s.q_ref = ref.q;
      s.error = e;
      s.ee_error = ee;
      s.tau = plant.appliedTorque();
      s.saturated = plant.saturated();
    }
  }
  r.cycles = total;
  r.rms_joint_error = std::sqrt(sum_sq_joint / (static_cast<double>(total) * kNumJoints));
  r.rms_ee_error = std::sqrt(sum_sq_ee / total);
  r.rms_torque_step = std::sqrt(sum_sq_step / (static_cast<double>(total) * kNumJoints));
  return r;
}

}  // namespace amc::sim
