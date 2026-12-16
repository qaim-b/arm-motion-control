#pragma once
// M1 acceptance checks (PLAN.md, M1), shared by the GoogleTest suite and bench/m1_acceptance,
// so the numbers in docs/results come from exactly the code that ctest runs.

#include <array>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include <amc/core/types.hpp>
#include <amc/kinematics/numeric_ik.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/model/robot_model.hpp>

#include "mujoco_reference.hpp"

namespace amc::testing {

/// Uniform random joint vectors inside the joint limits. Portable: mt19937_64 + fixed mapping.
class ConfigSampler {
 public:
  ConfigSampler(const RobotModel& robot, std::uint64_t seed);
  [[nodiscard]] JointVector sample();
  [[nodiscard]] double unit();  ///< [0, 1)

 private:
  std::mt19937_64 engine_;
  JointVector lower_;
  JointVector upper_;
};

/// Max position / rotation difference between two poses.
[[nodiscard]] double positionError(const Pose& a, const Pose& b);
[[nodiscard]] double rotationError(const Pose& a, const Pose& b);

// ---------------------------------------------------------------- FK vs MuJoCo
struct FkCheck {
  int samples = 0;
  int frames_per_sample = 0;  ///< 6 link bodies + flange site + tool site
  double max_position_error = 0;
  double max_rotation_error = 0;
  double position_tolerance = 1e-6;
  double rotation_tolerance = 1e-6;
  [[nodiscard]] bool pass() const {
    return samples > 0 && max_position_error <= position_tolerance &&
           max_rotation_error <= rotation_tolerance;
  }
};
[[nodiscard]] FkCheck checkForwardKinematics(const RobotModel& robot, MujocoReference& reference,
                                             int samples, std::uint64_t seed);

// ---------------------------------------------------------------- Jacobian
struct JacobianCheck {
  int samples = 0;
  double fd_step = 1e-6;
  double max_error_vs_finite_difference = 0;  ///< max |J - J_fd| over all entries
  double max_error_vs_mujoco = 0;             ///< max |J - mj_jacSite(tcp)|
  double tolerance = 1e-6;
  [[nodiscard]] bool pass() const {
    return samples > 0 && max_error_vs_finite_difference <= tolerance &&
           max_error_vs_mujoco <= tolerance;
  }
};
[[nodiscard]] JacobianCheck checkJacobian(const RobotModel& robot, MujocoReference& reference,
                                          int samples, std::uint64_t seed);

// ---------------------------------------------------------------- analytic IK
/// "Non-singular": all three UrSingularityMeasures at or above these thresholds.
struct NonSingularThresholds {
  double wrist = 1e-3;     ///< |sin q5|
  double elbow = 1e-3;     ///< |sin(elbow angle)|
  double shoulder = 1e-3;  ///< m, |x1(W)|
};

struct AnalyticIkCheck {
  int samples = 0;            ///< non-singular configurations tested
  int rejected_singular = 0;  ///< random draws rejected as near-singular before reaching `samples`
  NonSingularThresholds thresholds;
  long total_solutions = 0;
  int min_solutions = 8;
  int max_solutions = 0;
  int solutions_outside_limits = 0;
  double max_position_error = 0;  ///< m, FK(solution) vs target, over ALL solutions
  double max_rotation_error = 0;  ///< rad
  int original_found = 0;         ///< original q among solutions (mod 2 pi) within config tolerance
  double max_original_config_error = 0;  ///< rad, best-matching solution, over found samples
  int branch_mismatches = 0;             ///< solutions with branchOf(q) != reported branch
  int duplicate_branches = 0;            ///< samples where two solutions report the same branch
  double pose_tolerance = 1e-6;
  double config_tolerance = 1e-6;
  double required_found_rate = 0.999;
  [[nodiscard]] double foundRate() const {
    return samples > 0 ? static_cast<double>(original_found) / samples : 0.0;
  }
  [[nodiscard]] bool pass() const {
    return samples > 0 && max_position_error <= pose_tolerance &&
           max_rotation_error <= pose_tolerance && foundRate() >= required_found_rate;
  }
};
[[nodiscard]] AnalyticIkCheck checkAnalyticIk(const RobotModel& robot, const UrAnalyticIk& ik,
                                              int samples, std::uint64_t seed,
                                              const NonSingularThresholds& thresholds = {});

// ---------------------------------------------------------------- numeric IK
struct NumericIkCheck {
  int samples = 0;
  int converged = 0;
  int max_iterations = 0;      ///< solver budget
  double mean_iterations = 0;  ///< over converged runs
  int p50_iterations = 0;
  int p95_iterations = 0;
  int worst_iterations = 0;
  double max_converged_position_error = 0;
  double max_converged_orientation_error = 0;
  std::vector<int> iteration_histogram;  ///< index = iterations (converged runs only)
  double required_rate = 0.99;
  [[nodiscard]] double rate() const {
    return samples > 0 ? static_cast<double>(converged) / samples : 0.0;
  }
  [[nodiscard]] bool pass() const { return samples > 0 && rate() >= required_rate; }
};
/// Targets: FK of uniform random configurations. Seeds: independent uniform random configurations.
[[nodiscard]] NumericIkCheck checkNumericIk(const RobotModel& robot, const NumericIk& ik,
                                            int samples, std::uint64_t seed);

// ---------------------------------------------------------------- reporting
[[nodiscard]] std::string toJson(const FkCheck& c);
[[nodiscard]] std::string toJson(const JacobianCheck& c);
[[nodiscard]] std::string toJson(const AnalyticIkCheck& c);
[[nodiscard]] std::string toJson(const NumericIkCheck& c);

}  // namespace amc::testing
