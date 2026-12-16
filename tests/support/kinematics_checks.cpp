#include "kinematics_checks.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

#include <amc/core/so3.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/jacobian.hpp>

namespace amc::testing {

ConfigSampler::ConfigSampler(const RobotModel& robot, std::uint64_t seed)
    : engine_(seed), lower_(robot.lowerLimits()), upper_(robot.upperLimits()) {}

double ConfigSampler::unit() {
  return static_cast<double>(engine_() >> 11U) * 0x1.0p-53;
}

JointVector ConfigSampler::sample() {
  JointVector q;
  for (int j = 0; j < kNumJoints; ++j)
    q[j] = lower_[j] + (upper_[j] - lower_[j]) * unit();
  return q;
}

double positionError(const Pose& a, const Pose& b) {
  return (a.translation() - b.translation()).norm();
}

double rotationError(const Pose& a, const Pose& b) {
  return logSO3(a.linear() * b.linear().transpose()).norm();
}

FkCheck checkForwardKinematics(const RobotModel& robot, MujocoReference& reference, int samples,
                               std::uint64_t seed) {
  FkCheck check;
  check.samples = samples;
  check.frames_per_sample = kNumJoints + 2;
  ConfigSampler sampler(robot, seed);
  FkResult fk;
  for (int n = 0; n < samples; ++n) {
    const JointVector q = sampler.sample();
    forwardKinematics(robot, q, fk);
    reference.setArm(robot, q);
    const auto compare = [&](const Pose& ours, const Pose& theirs) {
      check.max_position_error = std::max(check.max_position_error, positionError(ours, theirs));
      check.max_rotation_error = std::max(check.max_rotation_error, rotationError(ours, theirs));
    };
    for (int i = 0; i < kNumJoints; ++i) {
      compare(fk.link[static_cast<std::size_t>(i)], reference.bodyPose(robot.link(i).mj_body_id));
    }
    compare(fk.flange, reference.sitePose(robot.mjFlangeSiteId()));
    compare(fk.tool, reference.sitePose(robot.mjToolSiteId()));
  }
  return check;
}

JacobianCheck checkJacobian(const RobotModel& robot, MujocoReference& reference, int samples,
                            std::uint64_t seed) {
  JacobianCheck check;
  check.samples = samples;
  ConfigSampler sampler(robot, seed);
  const double h = check.fd_step;
  Jacobian J;
  Jacobian J_fd;
  for (int n = 0; n < samples; ++n) {
    const JointVector q = sampler.sample();
    toolJacobian(robot, q, J);
    for (int j = 0; j < kNumJoints; ++j) {
      JointVector qp = q;
      JointVector qm = q;
      qp[j] += h;
      qm[j] -= h;
      const Pose Tp = toolPose(robot, qp);
      const Pose Tm = toolPose(robot, qm);
      J_fd.col(j).head<3>() = (Tp.translation() - Tm.translation()) / (2.0 * h);
      J_fd.col(j).tail<3>() = logSO3(Tp.linear() * Tm.linear().transpose()) / (2.0 * h);
    }
    check.max_error_vs_finite_difference =
        std::max(check.max_error_vs_finite_difference, (J - J_fd).cwiseAbs().maxCoeff());
    reference.setArm(robot, q);
    const Jacobian J_mj = reference.siteJacobian(robot, robot.mjToolSiteId());
    check.max_error_vs_mujoco =
        std::max(check.max_error_vs_mujoco, (J - J_mj).cwiseAbs().maxCoeff());
  }
  return check;
}

AnalyticIkCheck checkAnalyticIk(const RobotModel& robot, const UrAnalyticIk& ik, int samples,
                                std::uint64_t seed, const NonSingularThresholds& thresholds) {
  AnalyticIkCheck check;
  check.thresholds = thresholds;
  ConfigSampler sampler(robot, seed);
  while (check.samples < samples) {
    const JointVector q = sampler.sample();
    const UrSingularityMeasures s = ik.singularity(q);
    if (s.wrist < thresholds.wrist || s.elbow < thresholds.elbow ||
        s.shoulder < thresholds.shoulder) {
      ++check.rejected_singular;
      continue;
    }
    ++check.samples;
    const Pose target = toolPose(robot, q);
    const IkSolutions sols = ik.solve(target);
    check.total_solutions += sols.size();
    check.min_solutions = std::min(check.min_solutions, sols.size());
    check.max_solutions = std::max(check.max_solutions, sols.size());

    double best = std::numeric_limits<double>::infinity();
    std::array<int, 8> branch_count{};
    for (const IkSolution& sol : sols) {
      const Pose T = toolPose(robot, sol.q);
      check.max_position_error = std::max(check.max_position_error, positionError(T, target));
      check.max_rotation_error = std::max(check.max_rotation_error, rotationError(T, target));
      if (!sol.within_limits) ++check.solutions_outside_limits;
      if (ik.branchOf(sol.q) != sol.branch) ++check.branch_mismatches;
      ++branch_count[static_cast<std::size_t>(sol.branch.index())];
      double diff = 0;
      for (int j = 0; j < kNumJoints; ++j)
        diff = std::max(diff, std::abs(wrapToPi(sol.q[j] - q[j])));
      best = std::min(best, diff);
    }
    if (*std::max_element(branch_count.begin(), branch_count.end()) > 1) ++check.duplicate_branches;
    if (best <= check.config_tolerance) {
      ++check.original_found;
      check.max_original_config_error = std::max(check.max_original_config_error, best);
    }
  }
  return check;
}

NumericIkCheck checkNumericIk(const RobotModel& robot, const NumericIk& ik, int samples,
                              std::uint64_t seed) {
  NumericIkCheck check;
  check.samples = samples;
  check.max_iterations = ik.options().max_iterations;
  check.iteration_histogram.assign(static_cast<std::size_t>(check.max_iterations) + 1, 0);
  ConfigSampler sampler(robot, seed);
  std::vector<int> iterations;
  iterations.reserve(static_cast<std::size_t>(samples));
  for (int n = 0; n < samples; ++n) {
    const JointVector q_target = sampler.sample();
    const JointVector seed_q = sampler.sample();
    const NumericIkResult r = ik.solve(toolPose(robot, q_target), seed_q);
    if (!r.converged) continue;
    ++check.converged;
    iterations.push_back(r.iterations);
    ++check.iteration_histogram[static_cast<std::size_t>(r.iterations)];
    check.max_converged_position_error =
        std::max(check.max_converged_position_error, r.position_error);
    check.max_converged_orientation_error =
        std::max(check.max_converged_orientation_error, r.orientation_error);
  }
  if (!iterations.empty()) {
    std::sort(iterations.begin(), iterations.end());
    double sum = 0;
    for (const int it : iterations)
      sum += it;
    check.mean_iterations = sum / static_cast<double>(iterations.size());
    const auto at = [&](double p) {
      const auto idx = static_cast<std::size_t>(p * static_cast<double>(iterations.size() - 1));
      return iterations[idx];
    };
    check.p50_iterations = at(0.5);
    check.p95_iterations = at(0.95);
    check.worst_iterations = iterations.back();
  }
  return check;
}

namespace {

std::string num(double v) {
  std::ostringstream s;
  s << std::setprecision(6) << v;
  return s.str();
}

const char* boolean(bool b) {
  return b ? "true" : "false";
}

}  // namespace

std::string toJson(const FkCheck& c) {
  std::ostringstream s;
  s << "{\"samples\": " << c.samples << ", \"frames_per_sample\": " << c.frames_per_sample
    << ", \"max_position_error_m\": " << num(c.max_position_error)
    << ", \"max_rotation_error_rad\": " << num(c.max_rotation_error)
    << ", \"position_tolerance_m\": " << num(c.position_tolerance)
    << ", \"rotation_tolerance_rad\": " << num(c.rotation_tolerance)
    << ", \"pass\": " << boolean(c.pass()) << "}";
  return s.str();
}

std::string toJson(const JacobianCheck& c) {
  std::ostringstream s;
  s << "{\"samples\": " << c.samples << ", \"fd_step\": " << num(c.fd_step)
    << ", \"max_error_vs_central_fd\": " << num(c.max_error_vs_finite_difference)
    << ", \"max_error_vs_mujoco_jacsite\": " << num(c.max_error_vs_mujoco)
    << ", \"tolerance\": " << num(c.tolerance) << ", \"pass\": " << boolean(c.pass()) << "}";
  return s.str();
}

std::string toJson(const AnalyticIkCheck& c) {
  std::ostringstream s;
  s << "{\"samples\": " << c.samples << ", \"rejected_singular_draws\": " << c.rejected_singular
    << ", \"non_singular_thresholds\": {\"wrist_abs_sin_q5\": " << num(c.thresholds.wrist)
    << ", \"elbow_abs_sin\": " << num(c.thresholds.elbow)
    << ", \"shoulder_m\": " << num(c.thresholds.shoulder) << "}"
    << ", \"total_solutions\": " << c.total_solutions << ", \"min_solutions\": " << c.min_solutions
    << ", \"max_solutions\": " << c.max_solutions
    << ", \"solutions_outside_joint_limits\": " << c.solutions_outside_limits
    << ", \"max_position_error_m\": " << num(c.max_position_error)
    << ", \"max_rotation_error_rad\": " << num(c.max_rotation_error)
    << ", \"original_found\": " << c.original_found
    << ", \"original_found_rate\": " << num(c.foundRate())
    << ", \"max_original_config_error_rad\": " << num(c.max_original_config_error)
    << ", \"branch_mismatches\": " << c.branch_mismatches
    << ", \"samples_with_duplicate_branch\": " << c.duplicate_branches
    << ", \"pose_tolerance\": " << num(c.pose_tolerance)
    << ", \"config_tolerance_rad\": " << num(c.config_tolerance)
    << ", \"required_found_rate\": " << num(c.required_found_rate)
    << ", \"pass\": " << boolean(c.pass()) << "}";
  return s.str();
}

std::string toJson(const NumericIkCheck& c) {
  std::ostringstream s;
  s << "{\"samples\": " << c.samples << ", \"converged\": " << c.converged
    << ", \"convergence_rate\": " << num(c.rate()) << ", \"max_iterations\": " << c.max_iterations
    << ", \"mean_iterations_converged\": " << num(c.mean_iterations)
    << ", \"p50_iterations\": " << c.p50_iterations << ", \"p95_iterations\": " << c.p95_iterations
    << ", \"worst_iterations_converged\": " << c.worst_iterations
    << ", \"max_converged_position_error_m\": " << num(c.max_converged_position_error)
    << ", \"max_converged_orientation_error_rad\": " << num(c.max_converged_orientation_error)
    << ", \"required_rate\": " << num(c.required_rate) << ", \"pass\": " << boolean(c.pass())
    << "}";
  return s.str();
}

}  // namespace amc::testing
