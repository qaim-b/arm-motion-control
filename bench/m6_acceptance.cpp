// M6 acceptance runner: PD + gravity compensation and computed-torque control tracking the 20
// benchmark trajectories (M5 reference paths at full TOPP-RA speed) on the MuJoCo plant with
// friction, damping, encoder noise, a one-cycle delay and torque saturation; with the nominal
// controller model and with link masses +-10% (model mismatch: random signs per link, and every
// link x0.9 and x1.1).
//
//   m6_acceptance [out_dir=docs/results] [wn=kControlNaturalFrequency] [cutoff_hz]
// (the optional gains are for exploration; bench/run_m6.sh uses the defaults)
//
// Writes to out_dir:
//   m6_acceptance.{json,txt}   RMS / max joint and tool errors per controller and model
//   m6_gain_sweep.csv          the same metrics against the natural frequency wn
//   m6_tracking.csv            per-cycle tool error of every controller/model on the path where
//                              computed torque (nominal) has its largest error, and the applied
//                              torque / limit of computed torque there (for scripts/plot_m6.py)
// Exit code 0 only if the PLAN target holds: computed torque, nominal model, max tool error
// < 5 mm.

#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <amc/control/joint_controllers.hpp>
#include <amc/sim/closed_loop.hpp>
#include <amc/sim/plant.hpp>
#include <amc/sim/simulation.hpp>

#include "control_checks.hpp"
#include "mujoco_reference.hpp"

namespace {

using namespace amc;
using Clock = std::chrono::steady_clock;

constexpr double kTargetMaxEe = 5e-3;  // m, PLAN.md M6
constexpr std::uint64_t kMismatchSeed = 3;

struct Config {
  std::string controller;  // "pd_gravity" | "computed_torque"
  std::string model;       // "nominal" | "mismatch"
  testing::TrackingSummary summary;
  std::vector<sim::TrackingResult> runs;  // recorded only for the plotted path
};

std::unique_ptr<control::JointController> makeController(const std::string& kind,
                                                         const dynamics::DynamicsModel& model,
                                                         double wn) {
  if (kind == "pd_gravity") {
    const control::PdGains gains =
        control::PdGains::fromBandwidth(model, sim::homeConfiguration(), wn);
    return std::make_unique<control::PdGravityController>(model, gains);
  }
  return std::make_unique<control::ComputedTorqueController>(model, wn, 1.0);
}

// Every link's mass and rotational inertia scaled by the same factor (the random-sign mismatch
// mostly cancels or mostly adds up depending on the seed; this shows each direction alone).
dynamics::DynamicsModel scaledModel(const RobotModel& robot, double factor) {
  dynamics::DynamicsModel model(robot);
  for (int i = 0; i < kNumJoints; ++i) {
    LinkInertia li = model.linkInertia(i);
    li.mass *= factor;
    li.inertia_com *= factor;
    model.setLinkInertia(i, li);
  }
  return model;
}

std::string vec(const JointVector& v, int digits = 6) {
  std::ostringstream s;
  s << std::setprecision(digits) << "[";
  for (int j = 0; j < kNumJoints; ++j)
    s << (j ? ", " : "") << v[j];
  s << "]";
  return s.str();
}

}  // namespace

int main(int argc, char** argv) {
  const std::string out_dir = argc > 1 ? argv[1] : testing::resultsDir();
  const double wn = argc > 2 ? std::atof(argv[2]) : testing::kControlNaturalFrequency;
  const double cutoff = argc > 3 ? std::atof(argv[3]) : testing::kVelocityCutoffHz;

  const sim::PlantOptions plant_options;  // realistic defaults
  sim::Plant plant(sim::Simulation::fromXmlFile(testing::cellXmlPath()), plant_options);
  sim::Plant ideal_plant(sim::Simulation::fromXmlFile(testing::cellXmlPath()),
                         sim::PlantOptions::ideal());
  const RobotModel& robot = plant.robot();
  const auto t0 = Clock::now();
  const auto trajectories = testing::benchmarkTrajectories(robot, 20);
  double total_duration = 0;
  for (const auto& tr : trajectories)
    total_duration += tr.duration;

  const dynamics::DynamicsModel nominal(robot);
  JointVector factors;
  const dynamics::DynamicsModel mismatch =
      testing::mismatchedModel(robot, 0.10, kMismatchSeed, &factors);

  sim::TrackingOptions options;
  options.velocity_cutoff_hz = cutoff;

  std::vector<Config> configs;
  for (const char* model : {"nominal", "mismatch"})
    for (const char* controller : {"pd_gravity", "computed_torque"})
      configs.push_back({controller, model, {}, {}});

  for (Config& c : configs) {
    auto ctrl = makeController(c.controller, c.model == "nominal" ? nominal : mismatch, wn);
    for (const auto& tr : trajectories)
      c.summary.add(sim::trackTrajectory(plant, *ctrl, tr, options));
  }
  // Gain sweep, nominal model, realistic plant: how the natural frequency trades friction error
  // (falls as 1 / wn^2) against noise amplification and delay (torque jitter, then instability).
  {
    std::ofstream csv(out_dir + "/m6_gain_sweep.csv");
    csv << "# bench/m6_acceptance: 20 benchmark trajectories, realistic plant, nominal model, "
           "zeta = 1, velocity filter "
        << cutoff
        << " Hz. torque_step = RMS of (tau_k - tau_{k-1}) / tau_max (jitter).\n"
           "controller,wn,rms_ee_mm,max_ee_mm,final_ee_mm,max_joint_error_rad,max_torque_ratio,"
           "rms_torque_step,saturated_cycles\n";
    for (const double w : {10.0, 20.0, 40.0, 60.0, 80.0, 100.0, 120.0, 160.0, 240.0}) {
      for (const char* kind : {"pd_gravity", "computed_torque"}) {
        auto ctrl = makeController(kind, nominal, w);
        testing::TrackingSummary s;
        for (const auto& tr : trajectories)
          s.add(sim::trackTrajectory(plant, *ctrl, tr, options));
        csv << kind << ',' << w << ',' << std::setprecision(5) << 1e3 * s.rms_ee_error << ','
            << 1e3 * s.max_ee_error << ',' << 1e3 * s.max_final_ee_error << ',' << s.max_joint_error
            << ',' << s.max_torque_ratio << ',' << s.rms_torque_step << ',' << s.saturated_cycles
            << '\n';
      }
      std::fprintf(stderr, "m6_acceptance: sweep wn = %.0f done\n", w);
    }
  }
  // Ideal plant (no friction, damping, noise, quantisation, delay), nominal model: what is left
  // is the controller plus integration error.
  testing::TrackingSummary ideal_ct;
  testing::TrackingSummary ideal_pd;
  {
    auto ct = makeController("computed_torque", nominal, wn);
    auto pd = makeController("pd_gravity", nominal, wn);
    for (const auto& tr : trajectories) {
      ideal_ct.add(sim::trackTrajectory(ideal_plant, *ct, tr, options));
      ideal_pd.add(sim::trackTrajectory(ideal_plant, *pd, tr, options));
    }
  }
  // Uniform mismatch: every link x0.9 (model too light) and x1.1 (too heavy).
  std::array<testing::TrackingSummary, 2> light;  // {pd, ct}
  std::array<testing::TrackingSummary, 2> heavy;
  for (auto [factor, out] : {std::pair{0.9, &light}, std::pair{1.1, &heavy}}) {
    const dynamics::DynamicsModel scaled = scaledModel(robot, factor);
    auto pd = makeController("pd_gravity", scaled, wn);
    auto ct = makeController("computed_torque", scaled, wn);
    for (const auto& tr : trajectories) {
      (*out)[0].add(sim::trackTrajectory(plant, *pd, tr, options));
      (*out)[1].add(sim::trackTrajectory(plant, *ct, tr, options));
    }
  }
  const double wall_s = std::chrono::duration<double>(Clock::now() - t0).count();

  // Recorded runs on the plotted path: computed torque's worst path with the nominal model.
  const testing::TrackingSummary& ct_nominal = configs[1].summary;
  const int plot_path = ct_nominal.worst_run;
  sim::TrackingOptions record = options;
  record.record = true;
  for (Config& c : configs) {
    auto ctrl = makeController(c.controller, c.model == "nominal" ? nominal : mismatch, wn);
    c.runs.push_back(sim::trackTrajectory(
        plant, *ctrl, trajectories[static_cast<std::size_t>(plot_path)], record));
  }
  {
    std::ofstream csv(out_dir + "/m6_tracking.csv");
    csv << "# bench/m6_acceptance: benchmark path " << plot_path
        << " (computed torque's worst, nominal model), realistic plant. ee_* = tool position "
           "error (mm); tau_j = computed-torque (nominal) applied torque / limit\n"
        << "t,ee_pd_nominal,ee_ct_nominal,ee_pd_mismatch,ee_ct_mismatch,tau1,tau2,tau3,tau4,tau5,"
           "tau6\n";
    const auto& ct = configs[1].runs.front().samples;
    for (std::size_t k = 0; k < ct.size(); ++k) {
      csv << std::setprecision(6) << ct[k].t << ','
          << 1e3 * configs[0].runs.front().samples[k].ee_error << ',' << 1e3 * ct[k].ee_error << ','
          << 1e3 * configs[2].runs.front().samples[k].ee_error << ','
          << 1e3 * configs[3].runs.front().samples[k].ee_error;
      for (int j = 0; j < kNumJoints; ++j)
        csv << ',' << std::setprecision(4) << ct[k].tau[j] / plant.torqueLimits()[j];
      csv << '\n';
    }
  }

  const bool pass = ct_nominal.max_ee_error < kTargetMaxEe;
  std::ostringstream txt;
  txt << std::fixed;
  txt << "M6 acceptance (bench/m6_acceptance): 20 benchmark trajectories (M5 reference paths, "
         "TOPP-RA at full speed, "
      << std::setprecision(2) << total_duration
      << " s in total) + 0.25 s hold, 1 kHz; gains wn = " << std::setprecision(1) << wn
      << " rad/s, zeta = 1 (PD: kp = M_ii(home) wn^2); velocity filter " << cutoff
      << " Hz. Plant: friction " << vec(plant_options.frictionloss, 3) << " N m, damping "
      << vec(plant_options.damping, 3) << " N m s/rad, encoder noise " << std::setprecision(0)
      << 1e6 * plant_options.encoder_noise << " urad + 19-bit quantisation, "
      << plant_options.delay_cycles
      << "-cycle delay, torque saturation. Mismatch: link mass and inertia x" << vec(factors, 3)
      << "\n";
  txt << "controller        model     RMS joint err  max joint err  RMS tool err  max tool err  "
         "final tool err  max |tau|/limit  torque step RMS  saturated cycles\n";
  for (const Config& c : configs) {
    const auto& s = c.summary;
    char line[256];
    std::snprintf(line, sizeof line,
                  "%-16s  %-8s  %9.2e rad  %9.2e rad  %8.3f mm   %8.3f mm   %8.3f mm       %6.3f"
                  "           %6.4f           %d\n",
                  c.controller.c_str(), c.model.c_str(), s.rms_joint_error, s.max_joint_error,
                  1e3 * s.rms_ee_error, 1e3 * s.max_ee_error, 1e3 * s.max_final_ee_error,
                  s.max_torque_ratio, s.rms_torque_step, s.saturated_cycles);
    txt << line;
  }
  char line[512];
  std::snprintf(line, sizeof line,
                "%s  computed torque, nominal model: max tool error %.3f mm (target < 5 mm)\n",
                pass ? "PASS" : "FAIL", 1e3 * ct_nominal.max_ee_error);
  txt << line;
  std::snprintf(line, sizeof line,
                "info  computed torque, masses +-10%%: max tool error %.3f mm; PD + gravity: "
                "%.3f mm nominal, %.3f mm with mismatch\n",
                1e3 * configs[3].summary.max_ee_error, 1e3 * configs[0].summary.max_ee_error,
                1e3 * configs[2].summary.max_ee_error);
  txt << line;
  std::snprintf(line, sizeof line,
                "info  every link x0.9 / x1.1 in the controller model: computed torque max tool "
                "error %.3f / %.3f mm (RMS %.3f / %.3f mm); PD + gravity %.3f / %.3f mm\n",
                1e3 * light[1].max_ee_error, 1e3 * heavy[1].max_ee_error,
                1e3 * light[1].rms_ee_error, 1e3 * heavy[1].rms_ee_error,
                1e3 * light[0].max_ee_error, 1e3 * heavy[0].max_ee_error);
  txt << line;
  std::snprintf(line, sizeof line,
                "info  ideal plant (no friction, damping, noise, delay), nominal model: computed "
                "torque max tool error %.4f mm (RMS %.4f mm); PD + gravity %.3f mm (RMS %.3f mm)\n",
                1e3 * ideal_ct.max_ee_error, 1e3 * ideal_ct.rms_ee_error,
                1e3 * ideal_pd.max_ee_error, 1e3 * ideal_pd.rms_ee_error);
  txt << line;
  std::snprintf(line, sizeof line,
                "info  plotted path (m6_tracking.csv / m6_tracking.png): %d; gain sweep in "
                "m6_gain_sweep.csv; wall time %.1f s\n",
                plot_path, wall_s);
  txt << line;

  std::ostringstream json;
  json << std::setprecision(6)
       << "{\n\"generated_by\": \"bench/m6_acceptance\",\n\"trajectories\": " << trajectories.size()
       << ",\n\"total_duration_s\": " << total_duration << ",\n\"natural_frequency\": " << wn
       << ",\n\"damping_ratio\": 1" << ",\n\"velocity_cutoff_hz\": " << cutoff
       << ",\n\"plant\": {\"frictionloss\": " << vec(plant_options.frictionloss)
       << ", \"damping\": " << vec(plant_options.damping)
       << ", \"encoder_noise_rad\": " << plant_options.encoder_noise
       << ", \"encoder_resolution_rad\": " << plant_options.encoder_resolution
       << ", \"delay_cycles\": " << plant_options.delay_cycles << "}"
       << ",\n\"mismatch_factors\": " << vec(factors) << ",\n\"results\": [\n";
  for (std::size_t i = 0; i < configs.size(); ++i) {
    json << (i ? ",\n" : "") << "  {\"controller\": \"" << configs[i].controller
         << "\", \"model\": \"" << configs[i].model
         << "\", \"summary\": " << testing::toJson(configs[i].summary) << "}";
  }
  json << "\n],\n\"ideal_plant\": {\"computed_torque\": " << testing::toJson(ideal_ct)
       << ", \"pd_gravity\": " << testing::toJson(ideal_pd) << "},\n\"uniform_mismatch\": {"
       << "\"x0.9\": {\"pd_gravity\": " << testing::toJson(light[0])
       << ", \"computed_torque\": " << testing::toJson(light[1])
       << "}, \"x1.1\": {\"pd_gravity\": " << testing::toJson(heavy[0])
       << ", \"computed_torque\": " << testing::toJson(heavy[1]) << "}},\n\"target_max_ee_mm\": 5"
       << ",\n\"pass\": " << (pass ? "true" : "false") << ",\n\"plot_path\": " << plot_path
       << "\n}\n";

  std::ofstream(out_dir + "/m6_acceptance.txt") << txt.str();
  std::ofstream(out_dir + "/m6_acceptance.json") << json.str();
  std::fputs(txt.str().c_str(), stdout);
  return pass ? 0 : 1;
}
