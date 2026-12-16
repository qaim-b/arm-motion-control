// M2 timing benchmarks (Google Benchmark). Run from the release preset; bench/run_all.sh saves
// the output to docs/results/m2_benchmarks.{txt,json}.
//
// Scene: the seed-0 kitchen scene (static obstacles + grocery items). Inputs are precomputed and
// cycled: 1024 collision-free configurations (clearance > 1 cm, the planner's margin; no early exit
// is possible, so this is the full cost) and 1024 uniformly random ones (mostly colliding: the
// early-exit cost a sampling planner sees for rejected samples). Each robot query includes
// forward kinematics.

#include <array>
#include <cstddef>
#include <vector>

#include <benchmark/benchmark.h>

#include <amc/collision/collision_checker.hpp>
#include <amc/collision/distance.hpp>
#include <amc/collision/path_check.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

#include "collision_checks.hpp"
#include "kinematics_checks.hpp"

namespace {

using namespace amc;

struct Fixture {
  sim::Simulation sim = sim::Simulation::create(sim::ScenarioConfig{});
  sim::CellCollisionModel cell = sim::makeCellCollisionModel(sim.model(), sim.scenario());
  std::vector<JointVector> free_q;
  std::vector<JointVector> random_q;
  std::array<std::vector<testing::ShapePairSampler::Pair>, 6> shape_pairs;

  Fixture() {
    testing::ConfigSampler sampler(cell.checker.robot(), 99);
    while (free_q.size() < 1024) {
      const JointVector q = sampler.sample();
      if (random_q.size() < 1024) random_q.push_back(q);
      if (cell.checker.isCollisionFree(q, 0.01)) free_q.push_back(q);
    }
    testing::ShapePairSampler shapes(5);
    while (shape_pairs[5].size() < 1024 || shape_pairs[4].size() < 1024 ||
           shape_pairs[3].size() < 1024) {
      const auto p = shapes.sample();
      auto& v = shape_pairs[static_cast<std::size_t>(p.type)];
      if (v.size() < 1024) v.push_back(p);
    }
  }
};

const Fixture& fixture() {
  static const Fixture f;
  return f;
}

void BM_IsCollisionFree_FreeConfigs(benchmark::State& state) {
  const Fixture& f = fixture();
  const double margin = static_cast<double>(state.range(0)) * 1e-3;
  std::size_t i = 0;
  for (auto _ : state) {
    bool free = f.cell.checker.isCollisionFree(f.free_q[i++ & 1023U], margin);
    benchmark::DoNotOptimize(free);
  }
}
BENCHMARK(BM_IsCollisionFree_FreeConfigs)->Arg(0)->Arg(10)->ArgName("margin_mm");

void BM_IsCollisionFree_RandomConfigs(benchmark::State& state) {
  const Fixture& f = fixture();
  std::size_t i = 0;
  for (auto _ : state) {
    bool free = f.cell.checker.isCollisionFree(f.random_q[i++ & 1023U], 0.0);
    benchmark::DoNotOptimize(free);
  }
}
BENCHMARK(BM_IsCollisionFree_RandomConfigs);

// Full signed clearance (minimum over every pair, with AABB-gap pruning).
void BM_Clearance_FreeConfigs(benchmark::State& state) {
  const Fixture& f = fixture();
  std::size_t i = 0;
  for (auto _ : state) {
    collision::ClearanceReport r = f.cell.checker.clearance(f.free_q[i++ & 1023U]);
    benchmark::DoNotOptimize(r);
  }
}
BENCHMARK(BM_Clearance_FreeConfigs);

// Guaranteed edge check of a 0.3 rad edge between two collision-free configurations
// (includes the rejected ones; samples needed per edge are reported).
void BM_EdgeCheck_03rad(benchmark::State& state) {
  const Fixture& f = fixture();
  std::size_t i = 0;
  long samples = 0;
  for (auto _ : state) {
    const JointVector& a = f.free_q[i & 1023U];
    const JointVector& b = f.free_q[(i * 7 + 3) & 1023U];
    ++i;
    const JointVector end = a + 0.3 * (b - a).normalized();
    samples += collision::edgeStepCount(f.cell.checker, a, end, 0.01);
    bool free = collision::isEdgeCollisionFree(f.cell.checker, a, end, 0.01);
    benchmark::DoNotOptimize(free);
  }
  state.counters["steps_per_edge"] =
      benchmark::Counter(static_cast<double>(samples), benchmark::Counter::kAvgIterations);
}
BENCHMARK(BM_EdgeCheck_03rad);

void distanceBench(benchmark::State& state, std::size_t type) {
  const Fixture& f = fixture();
  const auto& pairs = f.shape_pairs[type];
  std::size_t i = 0;
  for (auto _ : state) {
    const auto& p = pairs[i++ & 1023U];
    collision::DistanceResult r = collision::distance(p.a, p.b);
    benchmark::DoNotOptimize(r);
  }
}
void BM_Distance_CapsuleCapsule(benchmark::State& state) {
  distanceBench(state, 3);
}
void BM_Distance_CapsuleBox_Gjk(benchmark::State& state) {
  distanceBench(state, 4);
}
void BM_Distance_BoxBox_Gjk(benchmark::State& state) {
  distanceBench(state, 5);
}
BENCHMARK(BM_Distance_CapsuleCapsule);
BENCHMARK(BM_Distance_CapsuleBox_Gjk);
BENCHMARK(BM_Distance_BoxBox_Gjk);

// Boolean capsule-box query with early exit (what isCollisionFree runs per pair).
void BM_SeparatedBy_CapsuleBox(benchmark::State& state) {
  const Fixture& f = fixture();
  const auto& pairs = f.shape_pairs[4];
  std::size_t i = 0;
  for (auto _ : state) {
    const auto& p = pairs[i++ & 1023U];
    bool s = collision::separatedBy(p.a, p.b, 0.01);
    benchmark::DoNotOptimize(s);
  }
}
BENCHMARK(BM_SeparatedBy_CapsuleBox);

}  // namespace

BENCHMARK_MAIN();
