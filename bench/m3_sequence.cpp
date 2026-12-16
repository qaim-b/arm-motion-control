// M3 acceptance runner, part 2: the full depalletising sequence.
//
//   m3_sequence [out_dir=docs/results] [seeds=20] [first_seed=0]
//
// For each scenario seed: generate the cell (12 boxes), plan the whole pick-place sequence with
// the default PickPlaceOptions (planner seed = scenario seed), then re-check the plan
// independently (testing::checkPickPlacePlan): every segment under the dense 1 mm check (margin
// 0) in its own scene, Cartesian segments on one IK branch, segment structure, every box once.
//
// Writes m3_sequence.json, m3_sequence.txt (PASS/FAIL) and m3_sequence.csv (one row per seed).
// Exit code 0 only if every seed plans and passes the re-check.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <amc/planning/pick_place.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

#include "mujoco_reference.hpp"
#include "planning_checks.hpp"

namespace {

using namespace amc;

const char* verdict(bool pass) {
  return pass ? "PASS" : "FAIL";
}

struct SeedResult {
  std::uint64_t seed = 0;
  int boxes = 0;
  bool planned = false;
  std::string failure;
  double planning_time = 0;
  testing::PlanCheck check;
  double transit_length = 0;  ///< rad, approach + transfer + return after shortcutting
  double max_rrt_time = 0;    ///< s, slowest single transit query
  int direct_transits = 0;
  int transits = 0;
  int min_pick_candidates = std::numeric_limits<int>::max();
  int min_place_candidates = std::numeric_limits<int>::max();
  int deferrals = 0;
  int short_lifts = 0;
  int short_approaches = 0;
  [[nodiscard]] bool pass() const { return planned && check.pass(); }
};

}  // namespace

int main(int argc, char** argv) {
  const std::string out_dir = argc > 1 ? argv[1] : testing::resultsDir();
  const int n_seeds = argc > 2 ? std::atoi(argv[2]) : 20;
  const int first_seed = argc > 3 ? std::atoi(argv[3]) : 0;

  const auto wall0 = std::chrono::steady_clock::now();
  std::vector<SeedResult> results;
  for (int k = 0; k < n_seeds; ++k) {
    SeedResult r;
    r.seed = static_cast<std::uint64_t>(first_seed + k);
    sim::ScenarioConfig config;
    config.seed = r.seed;
    const sim::Simulation sim = sim::Simulation::create(config);
    const sim::CellCollisionModel cell = sim::makeCellCollisionModel(sim.model(), sim.scenario());
    r.boxes = static_cast<int>(sim.scenario().boxes.size());
    planning::PickPlaceOptions options;
    options.seed = r.seed;
    const planning::PickPlacePlan plan =
        planning::planPickPlace(cell.checker, cell.box_ids, sim.scenario(), options);
    r.planned = plan.success;
    r.failure = plan.failure;
    r.planning_time = plan.planning_time;
    r.deferrals = plan.deferrals;
    if (plan.success) {
      r.check = testing::checkPickPlacePlan(plan, cell.checker, cell.box_ids, sim.scenario());
      for (const planning::PathSegment& s : plan.segments) {
        if (!s.cartesian) r.transit_length += planning::pathLength(s.waypoints);
      }
      for (const planning::BoxPlan& b : plan.boxes) {
        for (const planning::PlanResult* p : {&b.approach, &b.transfer}) {
          ++r.transits;
          if (p->direct) ++r.direct_transits;
          r.max_rrt_time = std::max(r.max_rrt_time, p->planning_time);
        }
        r.min_pick_candidates = std::min(r.min_pick_candidates, b.pick_candidates);
        r.min_place_candidates = std::min(r.min_place_candidates, b.place_candidates);
        if (!b.full_lift) ++r.short_lifts;
        if (b.approach_height < options.approach_distance) ++r.short_approaches;
      }
    }
    std::printf(
        "seed %2llu: %s, %.2f s planning, %d segments, %ld dense samples, min clearance "
        "%.4f m, transit length %.2f rad %s%s\n",
        static_cast<unsigned long long>(r.seed), r.planned ? "planned" : "FAILED", r.planning_time,
        r.check.segments, r.check.dense_samples, r.check.min_clearance, r.transit_length,
        r.pass() ? "" : "  <-- ",
        r.pass() ? "" : (r.failure.empty() ? r.check.first_error : r.failure).c_str());
    std::fflush(stdout);
    results.push_back(r);
  }
  const double wall =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();

  int passed = 0;
  int planned = 0;
  int colliding = 0;
  int branch_changes = 0;
  int structure = 0;
  long dense_samples = 0;
  double min_clearance = std::numeric_limits<double>::infinity();
  std::vector<double> times;
  double max_rrt = 0;
  int deferrals = 0;
  int short_lifts = 0;
  int short_approaches = 0;
  int transits = 0;
  int direct_transits = 0;
  for (const SeedResult& r : results) {
    deferrals += r.deferrals;
    short_lifts += r.short_lifts;
    short_approaches += r.short_approaches;
    transits += r.transits;
    direct_transits += r.direct_transits;
    if (r.pass()) ++passed;
    if (r.planned) ++planned;
    colliding += r.check.colliding_segments;
    branch_changes += r.check.cartesian_branch_changes;
    structure += r.check.structure_errors;
    dense_samples += r.check.dense_samples;
    if (r.planned) min_clearance = std::min(min_clearance, r.check.min_clearance);
    times.push_back(r.planning_time);
    max_rrt = std::max(max_rrt, r.max_rrt_time);
  }
  std::sort(times.begin(), times.end());
  const double median_time = times.empty() ? 0 : times[times.size() / 2];
  const double max_time = times.empty() ? 0 : times.back();
  const bool all = passed == n_seeds;

  std::ofstream csv(out_dir + "/m3_sequence.csv");
  csv << "seed,boxes,planned,check_pass,planning_time_s,segments,waypoints,dense_samples,"
         "colliding_segments,min_dense_clearance_m,cartesian_branch_changes,max_cartesian_step_"
         "rad,structure_errors,transit_length_rad,transits,direct_transits,slowest_transit_s,"
         "min_pick_candidates,min_place_candidates,deferrals,short_lifts,short_approaches,"
         "failure\n";
  for (const SeedResult& r : results) {
    csv << r.seed << "," << r.boxes << "," << (r.planned ? 1 : 0) << "," << (r.pass() ? 1 : 0)
        << "," << r.planning_time << "," << r.check.segments << "," << r.check.waypoints << ","
        << r.check.dense_samples << "," << r.check.colliding_segments << ","
        << r.check.min_clearance << "," << r.check.cartesian_branch_changes << ","
        << r.check.max_cartesian_step << "," << r.check.structure_errors << "," << r.transit_length
        << "," << r.transits << "," << r.direct_transits << "," << r.max_rrt_time << ","
        << r.min_pick_candidates << "," << r.min_place_candidates << "," << r.deferrals << ","
        << r.short_lifts << "," << r.short_approaches << ",\""
        << (r.failure.empty() ? r.check.first_error : r.failure) << "\"\n";
  }

  std::ostringstream json;
  json.precision(6);
  json << "{\n\"generated_by\": \"bench/m3_sequence\",\n\"seeds\": " << n_seeds
       << ",\n\"first_seed\": " << first_seed
       << ",\n\"boxes_per_scenario\": " << (results.empty() ? 0 : results.front().boxes)
       << ",\n\"planned\": " << planned << ",\n\"passed_recheck\": " << passed
       << ",\n\"planning_time_s\": {\"median\": " << median_time << ", \"max\": " << max_time
       << "},\n\"slowest_single_transit_s\": " << max_rrt
       << ",\n\"dense_check\": {\"resolution_m\": 0.001, \"samples\": " << dense_samples
       << ", \"colliding_segments\": " << colliding << ", \"min_clearance_m\": " << min_clearance
       << "},\n\"cartesian_branch_changes\": " << branch_changes
       << ",\n\"structure_errors\": " << structure << ",\n\"deferred_boxes\": " << deferrals
       << ",\n\"short_lifts\": " << short_lifts << ",\n\"short_approaches\": " << short_approaches
       << ",\n\"transits\": " << transits
       << ",\n\"transits_solved_by_direct_edge\": " << direct_transits
       << ",\n\"wall_time_s\": " << wall << "\n}\n";

  char buf[2048];
  std::string txt = "M3 acceptance, full pick-place sequence (bench/m3_sequence)\n";
  std::snprintf(buf, sizeof(buf),
                "%s  Full %d-box sequence on %d seeds (%d..%d): %d planned, %d pass the "
                "re-check; planning time median %.2f s, max %.2f s per sequence\n",
                verdict(all), results.empty() ? 0 : results.front().boxes, n_seeds, first_seed,
                first_seed + n_seeds - 1, planned, passed, median_time, max_time);
  txt += buf;
  std::snprintf(buf, sizeof(buf),
                "%s  Dense 1 mm check (margin 0, each segment in its own scene): %d colliding "
                "segments; %ld samples; min clearance %.4f m (allowed contacts excluded)\n",
                verdict(colliding == 0 && planned == n_seeds), colliding, dense_samples,
                min_clearance);
  txt += buf;
  std::snprintf(buf, sizeof(buf),
                "%s  Cartesian segments on one IK branch: %d branch changes; segment structure "
                "errors: %d\n",
                verdict(branch_changes == 0 && structure == 0 && planned == n_seeds),
                branch_changes, structure);
  txt += buf;
  std::snprintf(buf, sizeof(buf),
                "info  %d transits (%d by the direct edge), slowest %.2f s; %d box picks "
                "deferred because the box could not be planned yet; %d of %d lifts used the "
                "short (min_lift) fallback; %d picks used the 5 cm pre-grasp fallback\n",
                transits, direct_transits, max_rrt, deferrals, short_lifts,
                n_seeds * (results.empty() ? 0 : results.front().boxes), short_approaches);
  txt += buf;
  std::snprintf(buf, sizeof(buf), "info  Wall time %.1f s (single thread, includes re-check)\n",
                wall);
  txt += buf;
  txt += std::string("Overall: ") + verdict(all) + "\n";

  std::ofstream(out_dir + "/m3_sequence.json") << json.str();
  std::ofstream(out_dir + "/m3_sequence.txt") << txt;
  std::fputs(txt.c_str(), stdout);
  return all ? 0 : 1;
}
