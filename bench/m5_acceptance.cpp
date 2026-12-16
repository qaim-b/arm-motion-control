// M5 acceptance runner: TOPP-RA on the 20 reference paths (same seed and code as
// tests/trajectory/test_toppra.cpp), with and without the 4 kg payload, plus the payload
// demonstration path and a stress set of uncorrelated (zig-zag) waypoints.
//
//   m5_acceptance [out_dir=docs/results] [work_dir=out_dir] [a_big a_wrist [N]]
//
// The optional acceleration limits and grid size are for exploration only; bench/run_m4_m5.sh
// uses the defaults (KinematicLimits::ur5e(), N = 1000).
//
// Writes to out_dir:
//   m5_acceptance.{json,txt}   limit check at 1 kHz (our RNEA), trapezoid ratio, payload effect
//   m5_grid_sweep.csv          duration / violation / solve time vs grid size and discretisation
//   m5_phase_plane.csv         phase plane of the payload demonstration path (for the plot)
//   m5_payload_torque.csv      torque / limit at 1 kHz on that path, with and without payload
// and to work_dir (input of scripts/m5_toppra_compare.py, not committed):
//   m5_reference_paths.json    knots, waypoints, grid, limits, payload, our results
// Exit code 0 only if every check passes. The comparison with the Python toppra package is a
// separate step (bench/run_m4_m5.sh).

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <amc/dynamics/dynamics_model.hpp>
#include <amc/trajectory/spline_path.hpp>
#include <amc/trajectory/toppra.hpp>
#include <amc/trajectory/trajectory.hpp>
#include <amc/trajectory/trapezoidal.hpp>

#include "dynamics_checks.hpp"
#include "mujoco_reference.hpp"
#include "trajectory_checks.hpp"

namespace {

using namespace amc;
using namespace amc::trajectory;
using Clock = std::chrono::steady_clock;

constexpr std::uint64_t kReferenceSeed = 5;  // same as tests/trajectory/test_toppra.cpp
constexpr int kPaths = 20;
constexpr double kDt = 1e-3;
constexpr double kTorqueActive = 0.99;  // "torque limit active": a sample reaches 99% of a limit

double msSince(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

const char* verdict(bool pass) {
  return pass ? "PASS" : "FAIL";
}

std::string num(double v, int digits = 10) {
  std::ostringstream s;
  s << std::setprecision(digits) << v;
  return s.str();
}

std::string vec(const JointVector& v, int digits = 17) {
  std::ostringstream s;
  s << "[";
  for (int j = 0; j < kNumJoints; ++j)
    s << (j ? ", " : "") << std::setprecision(digits) << v[j];
  s << "]";
  return s.str();
}

std::string list(const std::vector<double>& v, int digits = 17) {
  std::ostringstream s;
  s << "[";
  for (std::size_t i = 0; i < v.size(); ++i)
    s << (i ? ", " : "") << std::setprecision(digits) << v[i];
  s << "]";
  return s.str();
}

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  const std::size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

struct Run {
  PathParameterization p;
  testing::LimitCheck check;
  double solve_ms = 0;
  int torque_stages = 0;  // forward-pass stages whose u was set by a torque row
  SampledTrajectory traj;
  [[nodiscard]] bool ok() const { return p.ok(); }
  [[nodiscard]] bool torqueActive() const { return check.max_torque_ratio >= kTorqueActive; }
};

Run run(const Toppra& toppra, const SplinePath& path, const dynamics::DynamicsModel& dyn,
        const RobotModel& robot, const KinematicLimits& limits, bool keep_samples) {
  Run r;
  const auto t0 = Clock::now();
  r.p = toppra.solve(path);
  r.solve_ms = msSince(t0);
  if (!r.p.ok()) return r;
  r.torque_stages =
      static_cast<int>(std::count(r.p.active.begin(), r.p.active.end(), ActiveConstraint::kTorque));
  const TimedPath timed(path, r.p);
  SampledTrajectory traj = sampleTrajectory(timed, kDt, &dyn);
  r.check = testing::checkLimits(traj, robot, limits, toppra.torqueLimits(), dyn);
  if (keep_samples) r.traj = std::move(traj);
  return r;
}

// Max |tau| / limit of the trapezoidal baseline at 1 kHz (it ignores torque limits).
double trapezoidTorqueRatio(const TrapezoidalTrajectory& trap, const dynamics::DynamicsModel& dyn,
                            const JointVector& tau_max) {
  double worst = 0;
  JointVector q, qd, qdd;
  const auto K = static_cast<int>(std::ceil(trap.duration() / kDt));
  for (int k = 0; k <= K; ++k) {
    trap.evaluate(k * kDt, q, qd, qdd);
    worst = std::max(worst,
                     dyn.inverseDynamics(q, qd, qdd).cwiseAbs().cwiseQuotient(tau_max).maxCoeff());
  }
  return worst;
}

const char* activeName(ActiveConstraint a) {
  switch (a) {
    case ActiveConstraint::kNone:
      return "none";
    case ActiveConstraint::kVelocity:
      return "velocity";
    case ActiveConstraint::kAcceleration:
      return "acceleration";
    case ActiveConstraint::kTorque:
      return "torque";
    case ActiveConstraint::kControllableSet:
      return "controllable_set";
  }
  return "?";
}

std::string pathJson(const SplinePath& path, const Run& nom, const Run& pay) {
  std::ostringstream ex;
  ex << "{\"knots\": " << list(path.knots()) << ", \"waypoints\": [";
  for (std::size_t w = 0; w < path.waypoints().size(); ++w)
    ex << (w ? ", " : "") << vec(path.waypoints()[w]);
  // Our spline at 11 points, so the script can check that scipy builds the same curve.
  std::vector<double> s_check;
  std::vector<JointVector> qs, dqs, ddqs;
  for (int m = 0; m <= 10; ++m) {
    JointVector q, dq, ddq;
    path.evaluate(m / 10.0, q, dq, ddq);
    s_check.push_back(m / 10.0);
    qs.push_back(q);
    dqs.push_back(dq);
    ddqs.push_back(ddq);
  }
  ex << "], \"check_s\": " << list(s_check);
  const auto dump = [&](const char* name, const std::vector<JointVector>& v) {
    ex << ", \"" << name << "\": [";
    for (std::size_t m = 0; m < v.size(); ++m)
      ex << (m ? ", " : "") << vec(v[m]);
    ex << "]";
  };
  dump("check_q", qs);
  dump("check_dq", dqs);
  dump("check_ddq", ddqs);
  std::vector<double> sd_n(nom.p.x.size());
  std::vector<double> sd_p(pay.p.x.size());
  for (std::size_t i = 0; i < sd_n.size(); ++i)
    sd_n[i] = std::sqrt(nom.p.x[i]);
  for (std::size_t i = 0; i < sd_p.size(); ++i)
    sd_p[i] = std::sqrt(pay.p.x[i]);
  ex << ", \"duration\": " << num(nom.p.duration(), 17)
     << ", \"payload_duration\": " << num(pay.p.duration(), 17) << ", \"sd\": " << list(sd_n, 12)
     << ", \"payload_sd\": " << list(sd_p, 12) << "}";
  return ex.str();
}

}  // namespace

int main(int argc, char** argv) {
  const std::string out_dir = argc > 1 ? argv[1] : testing::resultsDir();
  const std::string work_dir = argc > 2 ? argv[2] : out_dir;

  const RobotModel robot = RobotModel::fromXmlFile(testing::cellXmlPath());
  const dynamics::Payload payload = testing::testPayload(4.0);
  const dynamics::DynamicsModel nominal(robot);
  dynamics::DynamicsModel loaded(robot);
  loaded.setPayload(payload);
  KinematicLimits limits = KinematicLimits::ur5e();
  if (argc > 4) {  // exploration only
    const double a_big = std::atof(argv[3]);
    const double a_wrist = std::atof(argv[4]);
    limits.acceleration << a_big, a_big, a_big, a_wrist, a_wrist, a_wrist;
  }
  ToppraOptions options;  // N = 1000, interpolation
  if (argc > 5) options.grid_intervals = std::atoi(argv[5]);
  const Toppra toppra_nominal(limits, nominal, options);
  const Toppra toppra_loaded(limits, loaded, options);
  const JointVector tau_max = toppra_nominal.torqueLimits();

  int rejected = 0;
  const auto paths = testing::referencePaths(robot, kPaths, kReferenceSeed, {}, &rejected);

  // ---- 1. Reference set: limits, trapezoid baseline, payload effect.
  std::vector<Run> nom(kPaths);
  std::vector<Run> pay(kPaths);
  std::vector<double> trap_ratio(kPaths, 0.0);
  std::vector<double> trap_torque(kPaths, 0.0);
  std::vector<double> slowdown(kPaths, 0.0);
  bool limits_ok = true;
  bool all_solved = true;
  int faster = 0;
  int torque_active_nominal = 0;
  int torque_active_payload = 0;
  int slower_payload = 0;
  double worst_nominal = 0;
  double worst_payload = 0;
  double worst_position = 0;
  double worst_ff_mismatch = 0;
  double total_toppra = 0;
  double total_trap = 0;
  std::vector<double> solve_ms;
  std::ostringstream per_path;
  for (int k = 0; k < kPaths; ++k) {
    const auto ks = static_cast<std::size_t>(k);
    const SplinePath path(paths[ks]);
    nom[ks] = run(toppra_nominal, path, nominal, robot, limits, false);
    pay[ks] = run(toppra_loaded, path, loaded, robot, limits, false);
    all_solved = all_solved && nom[ks].ok() && pay[ks].ok();
    if (!nom[ks].ok() || !pay[ks].ok()) continue;
    limits_ok = limits_ok && nom[ks].check.pass() && pay[ks].check.pass();
    worst_nominal = std::max(worst_nominal, nom[ks].check.maxRatio());
    worst_payload = std::max(worst_payload, pay[ks].check.maxRatio());
    worst_position = std::max({worst_position, nom[ks].check.max_position_violation,
                               pay[ks].check.max_position_violation});
    worst_ff_mismatch = std::max({worst_ff_mismatch, nom[ks].check.max_feedforward_mismatch,
                                  pay[ks].check.max_feedforward_mismatch});
    solve_ms.push_back(nom[ks].solve_ms);
    solve_ms.push_back(pay[ks].solve_ms);
    const TrapezoidalTrajectory trap(paths[ks], limits);
    trap_ratio[ks] = trap.duration() / nom[ks].p.duration();
    trap_torque[ks] = trapezoidTorqueRatio(trap, nominal, tau_max);
    total_toppra += nom[ks].p.duration();
    total_trap += trap.duration();
    if (nom[ks].p.duration() < trap.duration()) ++faster;
    slowdown[ks] = pay[ks].p.duration() / nom[ks].p.duration();
    if (nom[ks].torqueActive()) ++torque_active_nominal;
    if (pay[ks].torqueActive()) ++torque_active_payload;
    if (pay[ks].p.duration() > nom[ks].p.duration()) ++slower_payload;
    per_path << (k ? ",\n  " : "  ") << "{\"path\": " << k
             << ", \"waypoints\": " << paths[ks].size()
             << ", \"chord_length_rad\": " << num(path.chordLength(), 6)
             << ", \"duration_s\": " << num(nom[ks].p.duration())
             << ", \"trapezoid_duration_s\": " << num(trap.duration())
             << ", \"trapezoid_ratio\": " << num(trap_ratio[ks], 6)
             << ", \"trapezoid_max_torque_ratio\": " << num(trap_torque[ks], 6)
             << ", \"limits\": " << testing::toJson(nom[ks].check)
             << ", \"payload_duration_s\": " << num(pay[ks].p.duration())
             << ", \"payload_slowdown\": " << num(slowdown[ks], 6)
             << ", \"payload_torque_limited_stages\": " << pay[ks].torque_stages
             << ", \"payload_limits\": " << testing::toJson(pay[ks].check)
             << ", \"solve_ms\": " << num(nom[ks].solve_ms, 4) << "}";
  }

  std::fprintf(stderr, "m5_acceptance: reference set done\n");
  // ---- 2. Stress set: uncorrelated (zig-zag) waypoints, information only.
  testing::ReferencePathOptions zig;
  zig.style = testing::ReferencePathOptions::Style::kUncorrelated;
  const auto zig_paths = testing::referencePaths(robot, kPaths, kReferenceSeed, zig);
  std::vector<double> zig_ratio;
  double zig_worst = 0;
  int zig_faster = 0;
  for (const auto& w : zig_paths) {
    const SplinePath path(w);
    const Run r = run(toppra_nominal, path, nominal, robot, limits, false);
    if (!r.ok()) continue;
    zig_worst = std::max(zig_worst, r.check.maxRatio());
    const TrapezoidalTrajectory trap(w, limits);
    zig_ratio.push_back(trap.duration() / r.p.duration());
    if (r.p.duration() < trap.duration()) ++zig_faster;
  }

  std::fprintf(stderr, "m5_acceptance: stress set done\n");
  // ---- 3. Payload demonstration path: phase plane and torque profiles.
  const std::vector<JointVector> demo_waypoints = testing::payloadDemoPath(robot);
  const SplinePath demo_path(demo_waypoints);
  const Run demo_nom = run(toppra_nominal, demo_path, nominal, robot, limits, true);
  const Run demo_pay = run(toppra_loaded, demo_path, loaded, robot, limits, true);
  const bool demo_ok = demo_nom.ok() && demo_pay.ok() && demo_pay.torqueActive() &&
                       demo_pay.torque_stages > 0 && demo_pay.check.pass() &&
                       demo_nom.check.pass() && demo_pay.p.duration() > demo_nom.p.duration();
  if (demo_nom.ok() && demo_pay.ok()) {
    std::ofstream csv(out_dir + "/m5_phase_plane.csv");
    csv << "# bench/m5_acceptance: payload demonstration path (testing::payloadDemoPath), N = "
        << options.grid_intervals
        << ". sd = sqrt(x) = ds/dt (1/s); t = time at the grid point (s); active = what set "
           "u_i.\n"
        << "s,sd_velocity_limit,sd_controllable_nominal,sd_nominal,t_nominal,"
           "sd_controllable_payload,sd_payload,t_payload,active_nominal,active_payload\n";
    for (std::size_t i = 0; i < demo_nom.p.s.size(); ++i) {
      const std::size_t st = std::min(i, demo_nom.p.active.size() - 1);
      csv << num(demo_nom.p.s[i], 8) << ',' << num(std::sqrt(demo_nom.p.x_max_velocity[i]), 6)
          << ',' << num(std::sqrt(demo_nom.p.k_upper[i]), 6) << ','
          << num(std::sqrt(demo_nom.p.x[i]), 6) << ',' << num(demo_nom.p.t[i], 8) << ','
          << num(std::sqrt(demo_pay.p.k_upper[i]), 6) << ',' << num(std::sqrt(demo_pay.p.x[i]), 6)
          << ',' << num(demo_pay.p.t[i], 8) << ',' << activeName(demo_nom.p.active[st]) << ','
          << activeName(demo_pay.p.active[st]) << '\n';
    }
    std::ofstream tcsv(out_dir + "/m5_payload_torque.csv");
    tcsv << "# bench/m5_acceptance: payload demonstration path, tau / tau_max per joint at 1 kHz "
            "(our RNEA); case = nominal | payload_4kg\n"
         << "case,t,j1,j2,j3,j4,j5,j6\n";
    for (const auto& [name, r] : {std::pair<const char*, const Run*>{"nominal", &demo_nom},
                                  std::pair<const char*, const Run*>{"payload_4kg", &demo_pay}}) {
      for (const TrajectoryPoint& pt : r->traj.points) {
        tcsv << name << ',' << num(pt.t, 6);
        for (int j = 0; j < kNumJoints; ++j)
          tcsv << ',' << num(pt.tau[j] / tau_max[j], 4);
        tcsv << '\n';
      }
    }
  }

  std::fprintf(stderr, "m5_acceptance: demo path done\n");
  // ---- 4. Grid sweep (reference set, nominal and payload: 40 runs per grid size).
  {
    std::ofstream csv(out_dir + "/m5_grid_sweep.csv");
    csv << "# bench/m5_acceptance: 20 reference paths, nominal and 4 kg payload (40 runs). "
           "Duration "
           "error vs interpolation at N = 8000; max limit ratio over every 1 kHz sample (our "
           "RNEA). failed = runs without a finite timing (status != success); the means are over "
           "the others.\n"
        << "discretization,grid_intervals,failed,mean_duration_s,mean_rel_duration_error,"
           "max_rel_duration_error,max_limit_ratio,mean_solve_ms\n";
    const std::vector<int> grids{8000, 4000, 2000, 1000, 500, 200, 100, 50, 25};
    std::vector<double> reference(2 * kPaths, 0.0);
    for (const Discretization scheme :
         {Discretization::kInterpolation, Discretization::kCollocation}) {
      for (const int n : grids) {
        ToppraOptions o = options;
        o.grid_intervals = n;
        o.discretization = scheme;
        const Toppra tn(limits, nominal, o);
        const Toppra tp(limits, loaded, o);
        double sum_t = 0;
        double sum_err = 0;
        double max_err = 0;
        double max_ratio = 0;
        double sum_ms = 0;
        int failed = 0;
        for (int k = 0; k < 2 * kPaths; ++k) {
          const auto ks = static_cast<std::size_t>(k);
          const SplinePath path(paths[ks % kPaths]);
          const bool with_payload = k >= kPaths;
          const Run r = run(with_payload ? tp : tn, path, with_payload ? loaded : nominal, robot,
                            limits, false);
          sum_ms += r.solve_ms;
          if (!r.ok()) {
            ++failed;
            continue;
          }
          const double T = r.p.duration();
          if (scheme == Discretization::kInterpolation && n == grids.front()) reference[ks] = T;
          const double err = std::abs(T / reference[ks] - 1.0);
          sum_t += T;
          sum_err += err;
          max_err = std::max(max_err, err);
          max_ratio = std::max(max_ratio, r.check.maxRatio());
        }
        const double ok_runs = 2 * kPaths - failed;
        csv << (scheme == Discretization::kInterpolation ? "interpolation" : "collocation") << ','
            << n << ',' << failed << ',' << num(sum_t / ok_runs, 8) << ','
            << num(sum_err / ok_runs, 4) << ',' << num(max_err, 4) << ',' << num(max_ratio, 6)
            << ',' << num(sum_ms / (2 * kPaths), 4) << '\n';
        std::fprintf(stderr, "m5_acceptance: grid %d done\n", n);
      }
    }
  }

  // ---- 5. Export for scripts/m5_toppra_compare.py.
  {
    std::ofstream ex(work_dir + "/m5_reference_paths.json");
    const Pose& tool = robot.tipTTool();
    const Eigen::Quaterniond tq(tool.linear());
    ex << "{\n\"generated_by\": \"bench/m5_acceptance\",\n\"model_xml\": \""
       << testing::cellXmlPath() << "\",\n\"joint_names\": [";
    for (int j = 0; j < kNumJoints; ++j)
      ex << (j ? ", " : "") << '"' << robot.link(j).joint_name << '"';
    ex << "],\n\"tip_body\": \"" << robot.link(kNumJoints - 1).body_name << "\""
       << ",\n\"velocity_limits\": " << vec(limits.velocity)
       << ",\n\"acceleration_limits\": " << vec(limits.acceleration)
       << ",\n\"torque_limits\": " << vec(tau_max) << ",\n\"spline_boundary\": \"natural\""
       << ",\n\"discretization\": \""
       << (options.discretization == Discretization::kInterpolation ? "interpolation"
                                                                    : "collocation")
       << "\",\n\"payload\": {\"mass\": " << num(payload.mass, 17) << ", \"com_tool\": ["
       << num(payload.com.x(), 17) << ", " << num(payload.com.y(), 17) << ", "
       << num(payload.com.z(), 17) << "], \"inertia_com_tool\": [";
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        ex << (r + c ? ", " : "") << num(payload.inertia_com(r, c), 17);
    ex << "], \"tip_T_tool_pos\": [" << num(tool.translation().x(), 17) << ", "
       << num(tool.translation().y(), 17) << ", " << num(tool.translation().z(), 17)
       << "], \"tip_T_tool_quat_wxyz\": [" << num(tq.w(), 17) << ", " << num(tq.x(), 17) << ", "
       << num(tq.y(), 17) << ", " << num(tq.z(), 17) << "]}" << ",\n\"grid\": " << list(nom[0].p.s)
       << ",\n\"paths\": [\n";
    for (int k = 0; k < kPaths; ++k) {
      const auto ks = static_cast<std::size_t>(k);
      ex << (k ? ",\n" : "") << pathJson(SplinePath(paths[ks]), nom[ks], pay[ks]);
    }
    ex << "\n],\n\"demo_path\": " << pathJson(demo_path, demo_nom, demo_pay) << "\n}\n";
  }

  // ---- summary
  const double ratio_min = *std::min_element(trap_ratio.begin(), trap_ratio.end());
  const double ratio_max = *std::max_element(trap_ratio.begin(), trap_ratio.end());
  const double ratio_med = median(trap_ratio);
  const double slow_max = *std::max_element(slowdown.begin(), slowdown.end());
  const double mean_ms =
      std::accumulate(solve_ms.begin(), solve_ms.end(), 0.0) / static_cast<double>(solve_ms.size());
  const bool faster_all = all_solved && faster == kPaths;
  const bool limits_pass = limits_ok && all_solved;
  const double zig_min =
      zig_ratio.empty() ? 0.0 : *std::min_element(zig_ratio.begin(), zig_ratio.end());

  std::array<char, 4096> buf{};
  std::string txt =
      "M5 acceptance (bench/m5_acceptance): 20 reference paths (via-point style, "
      "seed 5, " +
      std::to_string(rejected) +
      " candidates redrawn because the spline left the joint limits); TOPP-RA N = " +
      std::to_string(options.grid_intervals) +
      ", interpolation discretisation; limits v = pi rad/s, a = 15 (joints 1-3) / "
      "25 (wrists) rad/s^2, tau = model (150/28 N m); payload = 4 kg box\n";
  std::snprintf(buf.data(), buf.size(),
                "%s  Limits at 1 kHz (our RNEA): worst max(|qd|/v, |qdd|/a, |tau|/tau_max) = "
                "%.5f without payload, %.5f with 4 kg (need <= 1.01); position-limit violation "
                "%.1e rad; all 40 solved: %s\n",
                verdict(limits_pass), worst_nominal, worst_payload, worst_position,
                all_solved ? "yes" : "NO");
  txt += buf.data();
  std::snprintf(buf.data(), buf.size(),
                "%s  Faster than the per-segment trapezoid on %d/20 paths: duration ratio "
                "trapezoid / TOPP-RA min %.3f, median %.3f, max %.3f; total %.2f s vs %.2f s "
                "(x%.3f). The trapezoid ignores torque; its worst |tau|/tau_max = %.3f\n",
                verdict(faster_all), faster, ratio_min, ratio_med, ratio_max, total_trap,
                total_toppra, total_trap / total_toppra,
                *std::max_element(trap_torque.begin(), trap_torque.end()));
  txt += buf.data();
  std::snprintf(buf.data(), buf.size(),
                "%s  4 kg payload, demonstration path (depalletising lift): %.3f s -> %.3f s "
                "(x%.3f); torque reaches %.4f of its limit (joint %d) on %d torque-limited "
                "stages; without payload max %.3f. Phase plane: m5_phase_plane.png\n",
                verdict(demo_ok), demo_nom.p.duration(), demo_pay.p.duration(),
                demo_pay.p.duration() / demo_nom.p.duration(), demo_pay.check.max_torque_ratio,
                demo_pay.check.worst_torque_joint + 1, demo_pay.torque_stages,
                demo_nom.check.max_torque_ratio);
  txt += buf.data();
  std::snprintf(buf.data(), buf.size(),
                "info  4 kg payload on the 20 reference paths: a torque limit reached (>= 99%%) "
                "on %d/20 (without payload: %d/20); slower on %d/20, largest slowdown x%.3f\n",
                torque_active_payload, torque_active_nominal, slower_payload, slow_max);
  txt += buf.data();
  std::snprintf(buf.data(), buf.size(),
                "info  Stress set, uncorrelated zig-zag waypoints (same seed): faster than the "
                "trapezoid on %d/%zu, ratio min %.3f, median %.3f; worst limit ratio %.5f\n",
                zig_faster, zig_ratio.size(), zig_min, zig_ratio.empty() ? 0.0 : median(zig_ratio),
                zig_worst);
  txt += buf.data();
  std::snprintf(buf.data(), buf.size(),
                "info  TOPP-RA solve time (N = %d, 3 RNEA + 2 LPs per grid point): mean %.2f ms "
                "(Release); feed-forward torque vs re-computed RNEA max diff %.1e N m\n",
                options.grid_intervals, mean_ms, worst_ff_mismatch);
  txt += buf.data();

  std::ostringstream json;
  json << "{\n\"generated_by\": \"bench/m5_acceptance\",\n\"reference_seed\": " << kReferenceSeed
       << ",\n\"paths\": " << kPaths << ",\n\"rejected_candidate_paths\": " << rejected
       << ",\n\"grid_intervals\": " << options.grid_intervals
       << ",\n\"discretization\": \"interpolation\""
       << ",\n\"velocity_limits\": " << vec(limits.velocity, 6)
       << ",\n\"acceleration_limits\": " << vec(limits.acceleration, 6)
       << ",\n\"torque_limits\": " << vec(tau_max, 6)
       << ",\n\"limits_check\": {\"worst_ratio_nominal\": " << num(worst_nominal, 6)
       << ", \"worst_ratio_payload\": " << num(worst_payload, 6)
       << ", \"tolerance\": 0.01, \"pass\": " << (limits_pass ? "true" : "false")
       << "},\n\"trapezoid\": {\"faster_paths\": " << faster
       << ", \"ratio_min\": " << num(ratio_min, 6) << ", \"ratio_median\": " << num(ratio_med, 6)
       << ", \"ratio_max\": " << num(ratio_max, 6)
       << ", \"total_ratio\": " << num(total_trap / total_toppra, 6)
       << ", \"pass\": " << (faster_all ? "true" : "false")
       << "},\n\"payload_demo\": {\"mass_kg\": " << payload.mass
       << ", \"duration_nominal_s\": " << num(demo_nom.p.duration(), 6)
       << ", \"duration_payload_s\": " << num(demo_pay.p.duration(), 6)
       << ", \"torque_limited_stages\": " << demo_pay.torque_stages
       << ", \"limits_nominal\": " << testing::toJson(demo_nom.check)
       << ", \"limits_payload\": " << testing::toJson(demo_pay.check)
       << ", \"pass\": " << (demo_ok ? "true" : "false")
       << "},\n\"payload_reference_paths\": {\"torque_active_paths\": " << torque_active_payload
       << ", \"torque_active_paths_nominal\": " << torque_active_nominal
       << ", \"slower_paths\": " << slower_payload << ", \"max_slowdown\": " << num(slow_max, 6)
       << "},\n\"stress_uncorrelated\": {\"faster_paths\": " << zig_faster
       << ", \"ratio_min\": " << num(zig_min, 6)
       << ", \"ratio_median\": " << num(zig_ratio.empty() ? 0.0 : median(zig_ratio), 6)
       << ", \"worst_limit_ratio\": " << num(zig_worst, 6)
       << "},\n\"mean_solve_ms\": " << num(mean_ms, 4) << ",\n\"per_path\": [\n"
       << per_path.str() << "\n]\n}\n";

  std::ofstream(out_dir + "/m5_acceptance.json") << json.str();
  std::ofstream(out_dir + "/m5_acceptance.txt") << txt;
  std::fputs(txt.c_str(), stdout);
  return limits_pass && faster_all && demo_ok ? 0 : 1;
}
