// Numeric IK design study: convergence rate from random seeds for different solver settings,
// and what the failures look like. Output: CSV on stdout (bench/run_all.sh saves it to
// docs/results/m1_numeric_ik_sweep.csv).
//
//   numeric_ik_sweep [samples=10000] [sampler_seed=7]
//
// The defaults were tuned with sampler seed 7; the acceptance check (m1_acceptance and
// test_numeric_ik) uses seed 4, so the reported rate is not measured on the tuning set.
//
// Columns: fail_far = final error > 1 cm or > 0.01 rad (local minimum); fail_near = closer than
// that (slow convergence); fail_near_singular_target = fail_near whose target configuration has
// a UrSingularityMeasures entry below 0.01; fail_elbow_at_limit = elbow pinned at its limit.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/numeric_ik.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace {

struct Variant {
  std::string name;
  amc::NumericIkOptions options;
};

}  // namespace

int main(int argc, char** argv) {
  using namespace amc;
  const int samples = argc > 1 ? std::atoi(argv[1]) : 10000;
  const auto sampler_seed = static_cast<std::uint64_t>(argc > 2 ? std::atoll(argv[2]) : 7);
  const RobotModel robot = RobotModel::fromXmlFile(testing::cellXmlPath());
  const UrAnalyticIk analytic(robot);

  std::vector<Variant> variants;
  // Every variant sets every tuned field explicitly (not via the defaults), so a row means the
  // same thing if the defaults change. The first rows are an ablation ladder: each adds one
  // change to the row above, starting from the first design (plain clamping, damping 1).
  struct Tuned {
    bool active_set;
    double damping_scale;
    double damping_min;
    double max_step;
    bool restarts;
    int window;
    double ratio;
    double max_position_error_step;
  };
  const auto add = [&](const std::string& name, const Tuned& t) {
    NumericIkOptions o;
    o.lock_saturated_joints = t.active_set;
    o.damping_scale = t.damping_scale;
    o.damping_min = t.damping_min;
    o.max_step = t.max_step;
    o.restart_on_stagnation = t.restarts;
    o.stagnation_window = t.window;
    o.stagnation_ratio = t.ratio;
    o.max_position_error_step = t.max_position_error_step;
    o.max_orientation_error_step =
        std::isinf(t.max_position_error_step) ? t.max_position_error_step : 0.5;
    variants.push_back({name, o});
  };
  constexpr double kInf = std::numeric_limits<double>::infinity();
  // Ablation ladder.
  add("1_single_clamp_damping_1", {false, 1.0, 1e-6, 0.5, false, 8, 0.95, kInf});
  add("2_+active_set", {true, 1.0, 1e-6, 0.5, false, 8, 0.95, kInf});
  add("3_+damping_scale_0.1", {true, 0.1, 1e-6, 0.5, false, 8, 0.95, kInf});
  add("4_+damping_min_1e-12", {true, 0.1, 1e-12, 0.5, false, 8, 0.95, kInf});
  add("5_+max_step_1.0", {true, 0.1, 1e-12, 1.0, false, 8, 0.95, kInf});
  add("6_+restarts_w8_r0.95", {true, 0.1, 1e-12, 1.0, true, 8, 0.95, kInf});
  add("7_restarts_w5_r0.5", {true, 0.1, 1e-12, 1.0, true, 5, 0.5, kInf});
  // Alternatives to single steps of the ladder.
  add("alt_single_damping_scale_0.01", {true, 0.01, 1e-6, 0.5, false, 8, 0.95, kInf});
  add("alt_single_error_clamp_0.2m_0.5rad", {true, 0.1, 1e-6, 0.5, false, 8, 0.95, 0.2});
  add("alt_restarts_w8_r0.95_damping_min_1e-6", {true, 0.1, 1e-6, 1.0, true, 8, 0.95, kInf});
  // Restart rule grid (damping_min 1e-12, max_step 1.0).
  add("grid_w4_r0.5", {true, 0.1, 1e-12, 1.0, true, 4, 0.5, kInf});
  add("grid_w4_r0.9", {true, 0.1, 1e-12, 1.0, true, 4, 0.9, kInf});
  add("grid_w5_r0.8", {true, 0.1, 1e-12, 1.0, true, 5, 0.8, kInf});
  add("grid_w5_r0.9", {true, 0.1, 1e-12, 1.0, true, 5, 0.9, kInf});
  add("grid_w5_r0.95", {true, 0.1, 1e-12, 1.0, true, 5, 0.95, kInf});
  add("grid_w6_r0.9", {true, 0.1, 1e-12, 1.0, true, 6, 0.9, kInf});
  // Step cap (restarts w5 r0.5).
  add("step_0.3", {true, 0.1, 1e-12, 0.3, true, 5, 0.5, kInf});
  add("step_0.5", {true, 0.1, 1e-12, 0.5, true, 5, 0.5, kInf});
  add("step_2.0", {true, 0.1, 1e-12, 2.0, true, 5, 0.5, kInf});
  add("step_pi", {true, 0.1, 1e-12, kPi, true, 5, 0.5, kInf});
  // The library defaults, whatever they are.
  variants.push_back({"default_options", NumericIkOptions{}});

  std::printf(
      "variant,sampler_seed,active_set,damping_scale,damping_min,max_step,error_clamp_m,restarts,"
      "window,ratio,"
      "samples,converged,rate,mean_iter,p95_iter,mean_restarts,fail_far,fail_near,"
      "fail_near_singular_target,fail_elbow_at_limit\n");
  for (const Variant& v : variants) {
    const NumericIk ik(robot, v.options);
    testing::ConfigSampler sampler(robot, sampler_seed);
    int converged = 0;
    int far_fail = 0;
    int near_fail = 0;
    int near_singular = 0;
    int elbow_limit = 0;
    long restarts = 0;
    std::vector<int> its;
    for (int n = 0; n < samples; ++n) {
      const JointVector qt = sampler.sample();
      const JointVector seed = sampler.sample();
      const NumericIkResult r = ik.solve(toolPose(robot, qt), seed);
      restarts += r.restarts;
      if (r.converged) {
        ++converged;
        its.push_back(r.iterations);
        continue;
      }
      if (r.position_error > 0.01 || r.orientation_error > 0.01) {
        ++far_fail;
      } else {
        ++near_fail;
        const UrSingularityMeasures m = analytic.singularity(qt);
        if (std::min({m.wrist, m.elbow, m.shoulder}) < 0.01) ++near_singular;
      }
      if (std::abs(std::abs(r.q[2]) - robot.link(2).upper) < 1e-6) ++elbow_limit;
    }
    std::sort(its.begin(), its.end());
    double mean = 0;
    for (const int i : its)
      mean += i;
    mean = its.empty() ? 0 : mean / static_cast<double>(its.size());
    const int p95 =
        its.empty() ? 0 : its[static_cast<std::size_t>(0.95 * static_cast<double>(its.size() - 1))];
    const NumericIkOptions& o = v.options;
    std::printf("%s,%llu,%d,%g,%g,%g,%g,%d,%d,%g,%d,%d,%.4f,%.2f,%d,%.3f,%d,%d,%d,%d\n",
                v.name.c_str(), static_cast<unsigned long long>(sampler_seed),
                o.lock_saturated_joints ? 1 : 0, o.damping_scale, o.damping_min, o.max_step,
                o.max_position_error_step, o.restart_on_stagnation ? 1 : 0, o.stagnation_window,
                o.stagnation_ratio, samples, converged, static_cast<double>(converged) / samples,
                mean, p95, static_cast<double>(restarts) / samples, far_fail, near_fail,
                near_singular, elbow_limit);
    std::fflush(stdout);
  }
  return 0;
}
