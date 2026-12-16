// M2 acceptance runner: the PLAN checks for collision checking, at the PLAN sample counts, with
// the measured numbers written to files.
//
//   m2_acceptance [out_dir=docs/results] [pairs=100000]
//
// Writes <out_dir>/m2_acceptance.json (all fields), m2_acceptance.txt (one line per check with
// PASS/FAIL) and m2_self_pairs.csv (distance statistics of every robot body pair over random
// configurations: the evidence behind the allowed-collision matrix).
// Exit code 0 only if every check passes.
//
// Checks:
//   1. distance vs MuJoCo's mj_geomDistance within 1e-4 m on random shape pairs (seed 2, the same
//      stream as tests/collision/test_distance.cpp), also vs an independent brute force;
//   2. yes/no agreement with MuJoCo >= 99.99 % where |d| > 1 mm;
//   3. full-robot check (forward kinematics + every robot part against the seed-0 kitchen scene
//      with its grocery items + self pairs) < 20 us per call, measured on collision-free
//      configurations, where no early exit is possible. The Google Benchmark numbers are in
//      m2_benchmarks.txt.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <amc/collision/collision_checker.hpp>
#include <amc/collision/distance.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

#include "collision_checks.hpp"
#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace {

using namespace amc;
using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point t0) {
  return std::chrono::duration<double>(Clock::now() - t0).count();
}

const char* verdict(bool pass) {
  return pass ? "PASS" : "FAIL";
}

struct TimingStats {
  long calls = 0;
  double mean_us = 0;
  double p50_us = 0;
  double p99_us = 0;
  double max_us = 0;
  long collision_free = 0;  ///< calls that returned true
};

// Per-call wall time of checker.isCollisionFree(q, margin) over `configs`, `passes` times.
// steady_clock costs ~20 ns per read, small against the microseconds measured.
TimingStats timeChecker(const collision::CollisionChecker& checker,
                        const std::vector<JointVector>& configs, double margin, int passes) {
  std::vector<double> t;
  t.reserve(configs.size() * static_cast<std::size_t>(passes));
  TimingStats s;
  volatile bool sink = false;
  for (int p = 0; p < passes; ++p) {
    for (const JointVector& q : configs) {
      const auto t0 = Clock::now();
      const bool free = checker.isCollisionFree(q, margin);
      const auto t1 = Clock::now();
      sink = free;
      if (free) ++s.collision_free;
      t.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
  }
  static_cast<void>(sink);
  s.calls = static_cast<long>(t.size());
  double sum = 0;
  for (double x : t)
    sum += x;
  s.mean_us = sum / static_cast<double>(t.size());
  std::sort(t.begin(), t.end());
  const auto at = [&](double f) {
    return t[std::min(t.size() - 1, static_cast<std::size_t>(f * static_cast<double>(t.size())))];
  };
  s.p50_us = at(0.5);
  s.p99_us = at(0.99);
  s.max_us = t.back();
  return s;
}

std::string toJson(const TimingStats& s) {
  std::ostringstream o;
  o.precision(6);
  o << "{\"calls\": " << s.calls << ", \"collision_free\": " << s.collision_free
    << ", \"mean_us\": " << s.mean_us << ", \"p50_us\": " << s.p50_us
    << ", \"p99_us\": " << s.p99_us << ", \"max_us\": " << s.max_us << "}";
  return o.str();
}

struct PairStats {
  collision::RobotBody a{};
  collision::RobotBody b{};
  bool allowed = false;
  long contacts = 0;
  double min_distance = std::numeric_limits<double>::infinity();
  double max_distance = -std::numeric_limits<double>::infinity();
};

}  // namespace

int main(int argc, char** argv) {
  using collision::RobotBody;
  const std::string out_dir = argc > 1 ? argv[1] : testing::resultsDir();
  const long n_pairs = argc > 2 ? std::atol(argv[2]) : 100000;

  // 1 + 2. Distances (seed 2 as in the GoogleTest acceptance test).
  auto t0 = Clock::now();
  const testing::DistanceCheck dist = testing::checkDistances(n_pairs, 2);
  const double dist_s = secondsSince(t0);

  // 3. Timing in the seed-0 cell (12 boxes).
  sim::ScenarioConfig config;
  const sim::Simulation sim = sim::Simulation::create(config);
  const sim::CellCollisionModel cell = sim::makeCellCollisionModel(sim.model(), sim.scenario());
  const collision::CollisionChecker& checker = cell.checker;
  testing::ConfigSampler sampler(checker.robot(), 99);
  std::vector<JointVector> free_configs;
  std::vector<JointVector> random_configs;
  while (free_configs.size() < 4096) {
    const JointVector q = sampler.sample();
    if (random_configs.size() < 4096) random_configs.push_back(q);
    if (checker.isCollisionFree(q, 0.01)) free_configs.push_back(q);
  }
  timeChecker(checker, free_configs, 0.0, 2);  // warm-up
  const TimingStats free0 = timeChecker(checker, free_configs, 0.0, 50);
  const TimingStats free1 = timeChecker(checker, free_configs, 0.01, 50);
  const TimingStats mixed = timeChecker(checker, random_configs, 0.0, 50);
  const double time_limit_us = 20.0;
  const bool timing_pass = free0.mean_us < time_limit_us && free1.mean_us < time_limit_us;

  // Info: every robot body pair over random configurations (the ACM evidence).
  std::vector<PairStats> pairs;
  for (int a = 0; a < collision::index(RobotBody::kTool); ++a) {
    for (int b = a + 1; b <= collision::index(RobotBody::kTool); ++b) {
      PairStats p;
      p.a = static_cast<RobotBody>(a);
      p.b = static_cast<RobotBody>(b);
      p.allowed = checker.isAllowed(p.a, p.b);
      pairs.push_back(p);
    }
  }
  const int n_configs = 20000;
  // Sampled in the hardware limits (the ACM is a property of the arm, not of the cell).
  const RobotModel hardware = RobotModel::fromMujoco(sim.model());
  testing::ConfigSampler pair_sampler(hardware, 31);
  FkResult fk;
  for (int n = 0; n < n_configs; ++n) {
    forwardKinematics(checker.robot(), pair_sampler.sample(), fk);
    for (PairStats& p : pairs) {
      double d = std::numeric_limits<double>::infinity();
      for (int i = 0; i < checker.numParts(); ++i) {
        if (checker.partBody(i) != p.a) continue;
        for (int j = 0; j < checker.numParts(); ++j) {
          if (checker.partBody(j) != p.b) continue;
          d = std::min(
              d, collision::distance(checker.partShape(fk, i), checker.partShape(fk, j)).distance);
        }
      }
      if (d <= 0.0) ++p.contacts;
      p.min_distance = std::min(p.min_distance, d);
      p.max_distance = std::max(p.max_distance, d);
    }
  }

  // ------------------------------------------------------------------ files
  std::ostringstream json;
  json.precision(6);
  json << "{\n\"generated_by\": \"bench/m2_acceptance\",\n\"distance\": " << testing::toJson(dist)
       << ",\n\"full_robot_check\": {\"scene\": \"seed-0 cell, " << checker.numObstacles()
       << " obstacles (" << cell.box_ids.size()
       << " boxes)\", \"robot_parts\": " << checker.numParts()
       << ", \"limit_us\": " << time_limit_us << ", \"includes_forward_kinematics\": true"
       << ",\n  \"collision_free_configs_margin_0\": " << toJson(free0)
       << ",\n  \"collision_free_configs_margin_1cm\": " << toJson(free1)
       << ",\n  \"random_configs_margin_0_info\": " << toJson(mixed) << "},\n"
       << "\"displacement_bound_radii_m\": [";
  for (int j = 0; j < kNumJoints; ++j)
    json << (j ? ", " : "") << checker.displacementBound().radius[j];
  json << "],\n\"self_pairs_info\": {\"configs\": " << n_configs << ", \"pairs\": [";
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    const PairStats& p = pairs[i];
    json << (i ? ",\n  " : "\n  ") << "{\"a\": \"" << collision::toString(p.a) << "\", \"b\": \""
         << collision::toString(p.b) << "\", \"allowed\": " << (p.allowed ? "true" : "false")
         << ", \"contact_rate\": "
         << static_cast<double>(p.contacts) / static_cast<double>(n_configs)
         << ", \"min_distance_m\": " << p.min_distance << ", \"max_distance_m\": " << p.max_distance
         << "}";
  }
  json << "]}\n}\n";

  std::ofstream csv(out_dir + "/m2_self_pairs.csv");
  csv << "body_a,body_b,allowed,contact_rate,min_distance_m,max_distance_m\n";
  for (const PairStats& p : pairs) {
    csv << collision::toString(p.a) << "," << collision::toString(p.b) << "," << (p.allowed ? 1 : 0)
        << "," << static_cast<double>(p.contacts) / static_cast<double>(n_configs) << ","
        << p.min_distance << "," << p.max_distance << "\n";
  }

  char buf[4096];
  std::string txt = "M2 acceptance (bench/m2_acceptance)\n";
  std::snprintf(buf, sizeof(buf),
                "%s  Distance vs MuJoCo mj_geomDistance: max error %.3e m over %ld pairs MuJoCo "
                "reports separated (of %ld random pairs; tol 1e-4); max error vs brute force "
                "%.3e m [%.1f s]\n",
                verdict(dist.distancePass()), dist.total.max_error_vs_mujoco, dist.total.separated,
                dist.samples, dist.total.max_error_vs_brute, dist_s);
  txt += buf;
  for (std::size_t i = 0; i < dist.by_type.size(); ++i) {
    const testing::DistanceTypeStats& s = dist.by_type[i];
    std::snprintf(buf, sizeof(buf),
                  "        %-16s %6ld pairs, %6ld separated, max err vs MuJoCo %.3e m, vs brute "
                  "force %.3e m, yes/no agree %ld/%ld\n",
                  testing::kPairTypeNames[i], s.pairs, s.separated, s.max_error_vs_mujoco,
                  s.max_error_vs_brute, s.agree, s.decided);
    txt += buf;
  }
  std::snprintf(buf, sizeof(buf),
                "%s  Yes/no agreement with MuJoCo where |d| > 1 mm: %ld/%ld = %.6f (need >= "
                "%.4f)\n",
                verdict(dist.agreementPass()), dist.total.agree, dist.total.decided,
                dist.agreement(), dist.required_agreement);
  txt += buf;
  std::snprintf(buf, sizeof(buf),
                "%s  Full-robot check (FK + %d parts vs %d obstacles incl. %zu boxes + self "
                "pairs) on collision-free configs: mean %.2f us, p50 %.2f, p99 %.2f (margin 0); "
                "mean %.2f us, p99 %.2f (margin 1 cm); limit %.0f us mean\n",
                verdict(timing_pass), checker.numParts(), checker.numObstacles(),
                cell.box_ids.size(), free0.mean_us, free0.p50_us, free0.p99_us, free1.mean_us,
                free1.p99_us, time_limit_us);
  txt += buf;
  std::snprintf(
      buf, sizeof(buf),
      "info  Same check on uniformly random configs (%.1f %% collision-free, early "
      "exits): mean %.2f us, p99 %.2f us\n",
      100.0 * static_cast<double>(mixed.collision_free) / static_cast<double>(mixed.calls),
      mixed.mean_us, mixed.p99_us);
  txt += buf;
  txt += "info  Robot body pairs over " + std::to_string(n_configs) +
         " random configs (contact rate, min/max distance): see m2_self_pairs.csv\n";
  for (const PairStats& p : pairs) {
    if (!p.allowed) continue;
    const std::string a(collision::toString(p.a));
    const std::string b(collision::toString(p.b));
    std::snprintf(buf, sizeof(buf),
                  "        allowed %-9s - %-9s contact %5.1f %%, distance %.4f .. %.4f m\n",
                  a.c_str(), b.c_str(),
                  100.0 * static_cast<double>(p.contacts) / static_cast<double>(n_configs),
                  p.min_distance, p.max_distance);
    txt += buf;
  }
  const bool all = dist.pass() && timing_pass;
  txt += std::string("Overall: ") + verdict(all) + "\n";

  std::ofstream(out_dir + "/m2_acceptance.json") << json.str();
  std::ofstream(out_dir + "/m2_acceptance.txt") << txt;
  std::fputs(txt.c_str(), stdout);
  return all ? 0 : 1;
}
