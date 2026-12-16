// Numeric IK design study: convergence rate from random seeds for different solver settings,
// and what the failures look like. Output: CSV on stdout (bench/run_all.sh saves it to
// docs/results/m1_numeric_ik_sweep.csv).
//
//   numeric_ik_sweep [samples=4000] [sampler_seed=7]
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
  const int samples = argc > 1 ? std::atoi(argv[1]) : 4000;
  const auto sampler_seed = static_cast<std::uint64_t>(argc > 2 ? std::atoll(argv[2]) : 7);
  const RobotModel robot = RobotModel::fromXmlFile(testing::cellXmlPath());
  const UrAnalyticIk analytic(robot);

  std::vector<Variant> variants;
  const auto add = [&](const std::string& name, auto&& edit) {
    NumericIkOptions o;
    edit(o);
    variants.push_back({name, o});
  };
  const auto single = [](NumericIkOptions& o) { o.restart_on_stagnation = false; };
  // Single start (restarts off): how good is the local method alone?
  add("single_clamp_only_damping_1", [&](NumericIkOptions& o) {
    single(o);
    o.lock_saturated_joints = false;
    o.damping_scale = 1.0;
    o.damping_min = 1e-6;
  });
  add("single_active_set_damping_1", [&](NumericIkOptions& o) {
    single(o);
    o.damping_scale = 1.0;
    o.damping_min = 1e-6;
  });
  add("single_active_set_damping_0.1", [&](NumericIkOptions& o) {
    single(o);
    o.damping_min = 1e-6;
  });
  add("single_active_set_damping_0.01", [&](NumericIkOptions& o) {
    single(o);
    o.damping_scale = 0.01;
    o.damping_min = 1e-6;
  });
  add("single_error_clamp_0.2m_0.5rad", [&](NumericIkOptions& o) {
    single(o);
    o.damping_min = 1e-6;
    o.max_position_error_step = 0.2;
    o.max_orientation_error_step = 0.5;
  });
  add("single_damping_min_1e-12", [&](NumericIkOptions& o) {
    single(o);
    o.damping_min = 1e-12;
  });
  // Restarts on stagnation (shared iteration budget).
  const auto restart = [&](const std::string& name, int window, double ratio, double dmin) {
    add(name, [=](NumericIkOptions& o) {
      o.stagnation_window = window;
      o.stagnation_ratio = ratio;
      o.damping_min = dmin;
    });
  };
  restart("restart_w8_r0.95_dmin_1e-6", 8, 0.95, 1e-6);
  restart("restart_w5_r0.95_dmin_1e-6", 5, 0.95, 1e-6);
  restart("restart_w8_r0.95_dmin_1e-12", 8, 0.95, 1e-12);
  restart("restart_w5_r0.95_dmin_1e-12", 5, 0.95, 1e-12);
  restart("restart_w4_r0.9_dmin_1e-12", 4, 0.9, 1e-12);
  restart("restart_w5_r0.9_dmin_1e-12", 5, 0.9, 1e-12);
  restart("restart_w6_r0.9_dmin_1e-12", 6, 0.9, 1e-12);
  restart("restart_w5_r0.8_dmin_1e-12", 5, 0.8, 1e-12);
  restart("restart_w5_r0.5_dmin_1e-12", 5, 0.5, 1e-12);
  add("restart_w5_r0.9_dmin_1e-12_step_0.3", [](NumericIkOptions& o) {
    o.stagnation_window = 5;
    o.stagnation_ratio = 0.9;
    o.damping_min = 1e-12;
    o.max_step = 0.3;
  });
  add("restart_w5_r0.9_dmin_1e-12_step_1.0", [](NumericIkOptions& o) {
    o.stagnation_window = 5;
    o.stagnation_ratio = 0.9;
    o.damping_min = 1e-12;
    o.max_step = 1.0;
  });
  const auto full = [&](const std::string& name, int window, double ratio, double step) {
    add(name, [=](NumericIkOptions& o) {
      o.stagnation_window = window;
      o.stagnation_ratio = ratio;
      o.damping_min = 1e-12;
      o.max_step = step;
    });
  };
  full("restart_w5_r0.5_dmin_1e-12_step_1.0", 5, 0.5, 1.0);
  full("restart_w4_r0.5_dmin_1e-12_step_1.0", 4, 0.5, 1.0);
  full("restart_w4_r0.9_dmin_1e-12_step_1.0", 4, 0.9, 1.0);
  full("restart_w5_r0.9_dmin_1e-12_step_2.0", 5, 0.9, 2.0);
  full("restart_w5_r0.5_dmin_1e-12_step_2.0", 5, 0.5, 2.0);
  full("restart_w5_r0.9_dmin_1e-12_step_pi", 5, 0.9, kPi);
  add("default", [](NumericIkOptions&) {});

  std::printf(
      "variant,sampler_seed,damping_scale,damping_min,max_step,restarts,window,ratio,"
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
    std::printf("%s,%llu,%g,%g,%g,%d,%d,%g,%d,%d,%.4f,%.2f,%d,%.3f,%d,%d,%d,%d\n", v.name.c_str(),
                static_cast<unsigned long long>(sampler_seed), o.damping_scale, o.damping_min,
                o.max_step, o.restart_on_stagnation ? 1 : 0, o.stagnation_window,
                o.stagnation_ratio, samples, converged, static_cast<double>(converged) / samples,
                mean, p95, static_cast<double>(restarts) / samples, far_fail, near_fail,
                near_singular, elbow_limit);
    std::fflush(stdout);
  }
  return 0;
}
