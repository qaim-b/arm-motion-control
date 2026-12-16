// M3 acceptance runner, part 1: random planning queries in the cell.
//
//   m3_queries [out_dir=docs/results] [queries=1000] [time_limit_s=1.0] [retry_limit_s=0]
//
// retry_limit_s > 0: queries that fail are planned again with that limit (info only: tells
// narrow passages, solved with more time, from queries with no path at all).
//
// Scene: the seed-0 kitchen scene with its grocery items. Queries: start and goal uniform inside
// the joint limits, each with clearance > 1 cm (testing::randomQueries, seed 3). Every query runs
// RRT-Connect (planner seed mixSeed(11, i), the given wall-clock limit), then shortcutting
// (150 attempts, seed i). Both the raw and the shortcut path are re-checked with the dense 1 mm
// check (margin 0, independent of the planner's edge check).
//
// Writes m3_queries.json (summary), m3_queries.txt (PASS/FAIL lines) and m3_queries.csv (one
// row per query). Exit code 0 only if every check passes:
//   * >= 98 % of the queries solved within the time limit;
//   * every returned path (raw and shortcut) collision-free under the dense 1 mm check.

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

#include <amc/planning/random.hpp>
#include <amc/planning/rrt_connect.hpp>
#include <amc/planning/shortcut.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

#include "mujoco_reference.hpp"
#include "planning_checks.hpp"

namespace {

using namespace amc;

const char* verdict(bool pass) {
  return pass ? "PASS" : "FAIL";
}

double percentile(std::vector<double> v, double f) {
  if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<std::size_t>(f * static_cast<double>(v.size())))];
}

struct Row {
  planning::PlanStatus status = planning::PlanStatus::kTimeout;
  double time = 0;
  int iterations = 0;
  int nodes = 0;
  bool direct = false;
  double raw_length = 0;
  std::size_t raw_waypoints = 0;
  double short_length = 0;
  std::size_t short_waypoints = 0;
  double shortcut_time = 0;
  bool raw_dense_free = false;
  bool short_dense_free = false;
  double min_clearance = std::numeric_limits<double>::quiet_NaN();
  long dense_samples = 0;
  bool retry_solved = false;
  double retry_time = 0;
};

std::string toString(const JointVector& q) {
  char buf[160];
  std::snprintf(buf, sizeof(buf), "%7.3f %7.3f %7.3f %7.3f %7.3f %7.3f", q[0], q[1], q[2], q[3],
                q[4], q[5]);
  return buf;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string out_dir = argc > 1 ? argv[1] : testing::resultsDir();
  const int n = argc > 2 ? std::atoi(argv[2]) : 1000;
  const double time_limit = argc > 3 ? std::atof(argv[3]) : 1.0;
  const double retry_limit = argc > 4 ? std::atof(argv[4]) : 0.0;
  const double margin = 0.01;

  sim::ScenarioConfig config;
  const sim::Simulation sim = sim::Simulation::create(config);
  const sim::CellCollisionModel cell = sim::makeCellCollisionModel(sim.model(), sim.scenario());
  const collision::CollisionChecker& checker = cell.checker;
  const std::vector<testing::Query> queries = testing::randomQueries(checker, n, 3, margin);

  const auto wall0 = std::chrono::steady_clock::now();
  std::vector<Row> rows(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    const testing::Query& q = queries[static_cast<std::size_t>(i)];
    Row& row = rows[static_cast<std::size_t>(i)];
    planning::RrtConnectOptions o;
    o.margin = margin;
    o.time_limit = time_limit;
    o.seed = planning::mixSeed(11, static_cast<std::uint64_t>(i));
    const std::array<JointVector, 1> goals{q.goal};
    const planning::PlanResult r = planning::planRrtConnect(checker, q.start, goals, o);
    row.status = r.status;
    row.time = r.planning_time;
    row.iterations = r.iterations;
    row.nodes = r.tree_nodes;
    row.direct = r.direct;
    if (!r.success()) {
      if (retry_limit > 0.0) {
        o.time_limit = retry_limit;
        const planning::PlanResult again = planning::planRrtConnect(checker, q.start, goals, o);
        row.retry_solved = again.success();
        row.retry_time = again.planning_time;
        std::printf(
            "query %d failed (%s); retry with %.0f s: %s after %.2f s\n  start %s\n  goal  %s\n", i,
            planning::toString(r.status), retry_limit,
            again.success() ? "solved" : planning::toString(again.status), again.planning_time,
            toString(q.start).c_str(), toString(q.goal).c_str());
      }
      continue;
    }
    row.raw_length = planning::pathLength(r.path);
    row.raw_waypoints = r.path.size();
    planning::ShortcutOptions so;
    so.margin = margin;
    so.seed = static_cast<std::uint64_t>(i);
    planning::ShortcutStats stats;
    const std::vector<JointVector> smooth = planning::shortcutPath(checker, r.path, so, &stats);
    row.short_length = stats.length_after;
    row.short_waypoints = smooth.size();
    row.shortcut_time = stats.time;
    const collision::PathCheckResult raw = testing::densePathCheck(checker, r.path);
    const collision::PathCheckResult sc = testing::densePathCheck(checker, smooth);
    row.raw_dense_free = raw.collision_free;
    row.short_dense_free = sc.collision_free;
    row.min_clearance = std::min(raw.min_clearance, sc.min_clearance);
    row.dense_samples = raw.samples + sc.samples;
  }
  const double wall =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();

  // ------------------------------------------------------------------ summary
  int solved = 0;
  int retried_solved = 0;
  int direct = 0;
  int dense_failures = 0;
  long dense_samples = 0;
  double min_clearance = std::numeric_limits<double>::infinity();
  std::vector<double> all_times;
  std::vector<double> solved_times;
  std::vector<double> shortcut_times;
  std::vector<double> length_ratio;
  std::vector<double> iterations;
  std::array<int, 5> status_count{};
  for (const Row& r : rows) {
    ++status_count[static_cast<std::size_t>(r.status)];
    all_times.push_back(r.time);
    if (r.retry_solved) ++retried_solved;
    if (r.status != planning::PlanStatus::kSuccess) continue;
    ++solved;
    solved_times.push_back(r.time);
    iterations.push_back(r.iterations);
    shortcut_times.push_back(r.shortcut_time);
    if (r.direct) ++direct;
    if (!r.raw_dense_free || !r.short_dense_free) ++dense_failures;
    dense_samples += r.dense_samples;
    min_clearance = std::min(min_clearance, r.min_clearance);
    if (r.raw_length > 0) length_ratio.push_back(r.short_length / r.raw_length);
  }
  const double rate = static_cast<double>(solved) / static_cast<double>(n);
  const bool rate_pass = rate >= 0.98;
  const bool dense_pass = solved > 0 && dense_failures == 0;

  std::ofstream csv(out_dir + "/m3_queries.csv");
  csv << "query,status,planning_time_ms,iterations,tree_nodes,direct,raw_length_rad,"
         "raw_waypoints,shortcut_length_rad,shortcut_waypoints,shortcut_time_ms,raw_dense_free,"
         "shortcut_dense_free,min_dense_clearance_m\n";
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const Row& r = rows[i];
    csv << i << "," << planning::toString(r.status) << "," << 1e3 * r.time << "," << r.iterations
        << "," << r.nodes << "," << (r.direct ? 1 : 0) << "," << r.raw_length << ","
        << r.raw_waypoints << "," << r.short_length << "," << r.short_waypoints << ","
        << 1e3 * r.shortcut_time << "," << (r.raw_dense_free ? 1 : 0) << ","
        << (r.short_dense_free ? 1 : 0) << "," << r.min_clearance << "\n";
  }

  std::ostringstream json;
  json.precision(6);
  json << "{\n\"generated_by\": \"bench/m3_queries\",\n\"scene\": \"seed-0 kitchen scene, "
       << checker.numObstacles() << " obstacles (" << cell.box_ids.size()
       << " grocery items)\",\n\"queries\": " << n
       << ",\n\"query_seed\": 3,\n\"margin_m\": " << margin << ",\n\"time_limit_s\": " << time_limit
       << ",\n\"solved\": " << solved << ",\n\"success_rate\": " << rate
       << ",\n\"required_success_rate\": 0.98" << ",\n\"status_counts\": {";
  for (std::size_t s = 0; s < status_count.size(); ++s) {
    json << (s ? ", " : "") << "\"" << planning::toString(static_cast<planning::PlanStatus>(s))
         << "\": " << status_count[s];
  }
  json << "},\n\"solved_by_direct_edge\": " << direct
       << ",\n\"planning_time_ms_all_queries\": {\"median\": " << 1e3 * percentile(all_times, 0.5)
       << ", \"p95\": " << 1e3 * percentile(all_times, 0.95)
       << ", \"max\": " << 1e3 * percentile(all_times, 1.0) << "}"
       << ",\n\"planning_time_ms_solved\": {\"median\": " << 1e3 * percentile(solved_times, 0.5)
       << ", \"p95\": " << 1e3 * percentile(solved_times, 0.95)
       << ", \"max\": " << 1e3 * percentile(solved_times, 1.0) << "}"
       << ",\n\"iterations_solved\": {\"median\": " << percentile(iterations, 0.5)
       << ", \"p95\": " << percentile(iterations, 0.95) << "}"
       << ",\n\"shortcut_time_ms\": {\"median\": " << 1e3 * percentile(shortcut_times, 0.5)
       << ", \"p95\": " << 1e3 * percentile(shortcut_times, 0.95) << "}"
       << ",\n\"shortcut_length_ratio\": {\"median\": " << percentile(length_ratio, 0.5)
       << ", \"p95\": " << percentile(length_ratio, 0.95) << "}"
       << ",\n\"dense_check\": {\"resolution_m\": 0.001, \"paths_checked\": " << 2 * solved
       << ", \"samples\": " << dense_samples
       << ", \"queries_with_a_colliding_path\": " << dense_failures
       << ", \"min_clearance_m\": " << min_clearance << "}"
       << ",\n\"retry_info\": {\"retry_limit_s\": " << retry_limit
       << ", \"failed_queries_solved_on_retry\": " << retried_solved << "}"
       << ",\n\"wall_time_s\": " << wall << "\n}\n";

  char buf[2048];
  std::string txt = "M3 acceptance, random queries (bench/m3_queries)\n";
  std::snprintf(buf, sizeof(buf),
                "%s  RRT-Connect, %d seeded queries in the seed-0 kitchen scene (%zu grocery "
                "items; start/goal uniform in the joint limits, clearance > %.0f cm): %d solved "
                "within %.1f s = %.4f (need >= 0.98); planning time median %.2f ms, p95 %.2f ms, "
                "max %.1f ms (all queries); %d solved by the direct edge\n",
                verdict(rate_pass), n, cell.box_ids.size(), 100 * margin, solved, time_limit, rate,
                1e3 * percentile(all_times, 0.5), 1e3 * percentile(all_times, 0.95),
                1e3 * percentile(all_times, 1.0), direct);
  txt += buf;
  std::snprintf(buf, sizeof(buf),
                "%s  Dense 1 mm check (margin 0) of every returned path, raw and shortcut: "
                "%d of %d paths collide; %ld samples, min clearance %.4f m\n",
                verdict(dense_pass), dense_failures, 2 * solved, dense_samples, min_clearance);
  txt += buf;
  std::snprintf(buf, sizeof(buf),
                "info  Shortcutting (150 attempts): time median %.1f ms, p95 %.1f ms; length "
                "after/before median %.3f\n",
                1e3 * percentile(shortcut_times, 0.5), 1e3 * percentile(shortcut_times, 0.95),
                percentile(length_ratio, 0.5));
  txt += buf;
  if (retry_limit > 0.0) {
    std::snprintf(buf, sizeof(buf),
                  "info  Of the %d failed queries, %d are solved when re-planned with a %.0f s "
                  "limit\n",
                  n - solved, retried_solved, retry_limit);
    txt += buf;
  }
  std::snprintf(buf, sizeof(buf), "info  Wall time %.1f s (single thread)\n", wall);
  txt += buf;
  const bool all = rate_pass && dense_pass;
  txt += std::string("Overall: ") + verdict(all) + "\n";

  std::ofstream(out_dir + "/m3_queries.json") << json.str();
  std::ofstream(out_dir + "/m3_queries.txt") << txt;
  std::fputs(txt.c_str(), stdout);
  return all ? 0 : 1;
}
