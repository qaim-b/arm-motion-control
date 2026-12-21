// M1 acceptance runner: the same checks (same code, same seeds) as the GoogleTest acceptance
// tests, at the full acceptance sample counts, with the measured numbers written to files.
//
//   m1_acceptance [out_dir=docs/results] [samples=10000]
//
// Writes <out_dir>/m1_acceptance.json (all fields), m1_acceptance.txt (one line per check with
// PASS/FAIL) and m1_numeric_ik_iterations.csv (iteration histogram of converged runs).
// Exit code 0 only if every check passes.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include <amc/kinematics/numeric_ik.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point t0) {
  return std::chrono::duration<double>(Clock::now() - t0).count();
}

const char* verdict(bool pass) {
  return pass ? "PASS" : "FAIL";
}

}  // namespace

int main(int argc, char** argv) {
  using namespace amc;
  const std::string out_dir = argc > 1 ? argv[1] : testing::resultsDir();
  const int n = argc > 2 ? std::atoi(argv[2]) : 10000;

  const RobotModel robot = RobotModel::fromXmlFile(testing::cellXmlPath());
  testing::MujocoReference reference(testing::cellXmlPath());
  const UrAnalyticIk analytic(robot);
  const NumericIk numeric(robot);
  NumericIkOptions single_options;
  single_options.restart_on_stagnation = false;
  const NumericIk numeric_single(robot, single_options);

  // Seeds match tests/kinematics/test_*.cpp.
  auto t0 = Clock::now();
  const testing::FkCheck fk = testing::checkForwardKinematics(robot, reference, n, 1);
  const double fk_s = secondsSince(t0);
  t0 = Clock::now();
  const testing::JacobianCheck jac = testing::checkJacobian(robot, reference, n, 2);
  const double jac_s = secondsSince(t0);
  t0 = Clock::now();
  const testing::AnalyticIkCheck aik = testing::checkAnalyticIk(robot, analytic, n, 3);
  const double aik_s = secondsSince(t0);
  t0 = Clock::now();
  const testing::NumericIkCheck nik = testing::checkNumericIk(robot, numeric, n, 4);
  const double nik_s = secondsSince(t0);
  // Not an acceptance check: the local method alone (no restarts), same targets and seeds.
  const testing::NumericIkCheck nik1 = testing::checkNumericIk(robot, numeric_single, n, 4);

  const NumericIkOptions& o = numeric.options();
  std::ostringstream json;
  json << "{\n\"generated_by\": \"bench/m1_acceptance\",\n\"samples\": " << n
       << ",\n\"forward_kinematics\": " << testing::toJson(fk)
       << ",\n\"jacobian\": " << testing::toJson(jac)
       << ",\n\"analytic_ik\": " << testing::toJson(aik)
       << ",\n\"numeric_ik\": " << testing::toJson(nik)
       << ",\n\"numeric_ik_single_start_info_only\": " << testing::toJson(nik1)
       << ",\n\"numeric_ik_options\": {\"max_iterations\": " << o.max_iterations
       << ", \"damping_scale\": " << o.damping_scale << ", \"damping_min\": " << o.damping_min
       << ", \"max_step\": " << o.max_step << ", \"stagnation_window\": " << o.stagnation_window
       << ", \"stagnation_ratio\": " << o.stagnation_ratio << "}\n}\n";

  char buf[4096];
  std::string txt = "M1 acceptance (bench/m1_acceptance, " + std::to_string(n) + " samples each)\n";
  std::snprintf(buf, sizeof(buf),
                "%s  FK vs MuJoCo: max position error %.3e m, max rotation error %.3e rad over "
                "%d configs x %d frames (tol 1e-6) [%.1f s]\n",
                verdict(fk.pass()), fk.max_position_error, fk.max_rotation_error, fk.samples,
                fk.frames_per_sample, fk_s);
  txt += buf;
  std::snprintf(buf, sizeof(buf),
                "%s  Jacobian: max |J - J_fd| %.3e (central differences, h = %g), max |J - "
                "mj_jacSite| %.3e over %d configs (tol 1e-6) [%.1f s]\n",
                verdict(jac.pass()), jac.max_error_vs_finite_difference, jac.fd_step,
                jac.max_error_vs_mujoco, jac.samples, jac_s);
  txt += buf;
  std::snprintf(
      buf, sizeof(buf),
      "%s  Analytic IK: %d non-singular configs (%d near-singular draws rejected; thresholds "
      "|sin q5| >= %g, |sin elbow| >= %g, |x1(W)| >= %g m); %ld solutions (%d..%d per pose); "
      "max round-trip error %.3e m / %.3e rad (tol 1e-6); original recovered %d/%d = %.4f "
      "(need >= 0.999; worst match %.3e rad); branch mismatches %d, duplicate branches %d "
      "[%.1f s]\n",
      verdict(aik.pass()), aik.samples, aik.rejected_singular, aik.thresholds.wrist,
      aik.thresholds.elbow, aik.thresholds.shoulder, aik.total_solutions, aik.min_solutions,
      aik.max_solutions, aik.max_position_error, aik.max_rotation_error, aik.original_found,
      aik.samples, aik.foundRate(), aik.max_original_config_error, aik.branch_mismatches,
      aik.duplicate_branches, aik_s);
  txt += buf;
  std::snprintf(buf, sizeof(buf),
                "%s  Numeric IK (default options, random seeds): converged %d/%d = %.4f within "
                "%d iterations (need >= 0.99); iterations mean %.1f, p50 %d, p95 %d, max %d; max "
                "converged error %.2e m / %.2e rad [%.1f s]\n",
                verdict(nik.pass()), nik.converged, nik.samples, nik.rate(), nik.max_iterations,
                nik.mean_iterations, nik.p50_iterations, nik.p95_iterations, nik.worst_iterations,
                nik.max_converged_position_error, nik.max_converged_orientation_error, nik_s);
  txt += buf;
  std::snprintf(buf, sizeof(buf),
                "info  Numeric IK single start (restarts off): converged %d/%d = %.4f; "
                "iterations mean %.1f, p95 %d\n",
                nik1.converged, nik1.samples, nik1.rate(), nik1.mean_iterations,
                nik1.p95_iterations);
  txt += buf;
  const bool all = fk.pass() && jac.pass() && aik.pass() && nik.pass();
  txt += std::string("Overall: ") + verdict(all) + "\n";

  std::ofstream(out_dir + "/m1_acceptance.json") << json.str();
  std::ofstream(out_dir + "/m1_acceptance.txt") << txt;
  std::ofstream hist(out_dir + "/m1_numeric_ik_iterations.csv");
  hist << "iterations,converged_runs_default,converged_runs_single_start\n";
  const std::size_t bins =
      std::max(nik.iteration_histogram.size(), nik1.iteration_histogram.size());
  for (std::size_t i = 0; i < bins; ++i) {
    const int a = i < nik.iteration_histogram.size() ? nik.iteration_histogram[i] : 0;
    const int b = i < nik1.iteration_histogram.size() ? nik1.iteration_histogram[i] : 0;
    hist << i << "," << a << "," << b << "\n";
  }
  std::fputs(txt.c_str(), stdout);
  return all ? 0 : 1;
}
