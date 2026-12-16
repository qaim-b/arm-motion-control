// M1 timing benchmarks (Google Benchmark). Run from the release preset; bench/run_all.sh saves
// the output to docs/results/m1_benchmarks.{txt,json}.
//
// Inputs are precomputed (1024 random in-limit configurations and their tool poses, fixed seed)
// and cycled, so each timed call sees a different, realistic input and no setup is timed.

#include <cstddef>
#include <vector>

#include <benchmark/benchmark.h>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/jacobian.hpp>
#include <amc/kinematics/numeric_ik.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>

#include "kinematics_checks.hpp"
#include "mujoco_reference.hpp"

namespace {

using namespace amc;

struct Fixture {
  RobotModel robot = RobotModel::fromXmlFile(testing::cellXmlPath());
  std::vector<JointVector> q;
  std::vector<JointVector> seeds;
  std::vector<Pose> targets;

  Fixture() {
    testing::ConfigSampler sampler(robot, 99);
    for (int i = 0; i < 1024; ++i) {
      q.push_back(sampler.sample());
      seeds.push_back(sampler.sample());
      targets.push_back(toolPose(robot, q.back()));
    }
  }
};

const Fixture& fixture() {
  static const Fixture f;
  return f;
}

void BM_ForwardKinematicsAllFrames(benchmark::State& state) {
  const Fixture& f = fixture();
  FkResult fk;
  std::size_t i = 0;
  for (auto _ : state) {
    forwardKinematics(f.robot, f.q[i++ & 1023U], fk);
    benchmark::DoNotOptimize(fk);
  }
}
BENCHMARK(BM_ForwardKinematicsAllFrames);

void BM_ToolJacobianIncludingFk(benchmark::State& state) {
  const Fixture& f = fixture();
  Jacobian J;
  std::size_t i = 0;
  for (auto _ : state) {
    toolJacobian(f.robot, f.q[i++ & 1023U], J);
    benchmark::DoNotOptimize(J);
  }
}
BENCHMARK(BM_ToolJacobianIncludingFk);

void BM_ToolJacobianFromFk(benchmark::State& state) {
  const Fixture& f = fixture();
  FkResult fk;
  forwardKinematics(f.robot, f.q[0], fk);
  Jacobian J;
  for (auto _ : state) {
    toolJacobian(f.robot, fk, J);
    benchmark::DoNotOptimize(J);
  }
}
BENCHMARK(BM_ToolJacobianFromFk);

void BM_AnalyticIkAllSolutions(benchmark::State& state) {
  const Fixture& f = fixture();
  const UrAnalyticIk ik(f.robot);
  std::size_t i = 0;
  for (auto _ : state) {
    IkSolutions s = ik.solve(f.targets[i++ & 1023U]);
    benchmark::DoNotOptimize(s);
  }
}
BENCHMARK(BM_AnalyticIkAllSolutions);

// Random seed, restarts on (default options): the acceptance-check setting. Includes failures.
void BM_NumericIkRandomSeed(benchmark::State& state) {
  const Fixture& f = fixture();
  const NumericIk ik(f.robot);
  std::size_t i = 0;
  long iterations = 0;
  for (auto _ : state) {
    const std::size_t k = i++ & 1023U;
    NumericIkResult r = ik.solve(f.targets[k], f.seeds[k]);
    iterations += r.iterations;
    benchmark::DoNotOptimize(r);
  }
  state.counters["iters_per_solve"] =
      benchmark::Counter(static_cast<double>(iterations), benchmark::Counter::kAvgIterations);
}
BENCHMARK(BM_NumericIkRandomSeed);

// Seed 0.05 rad from the answer on every joint: the tracking / warm-start case.
void BM_NumericIkNearbySeed(benchmark::State& state) {
  const Fixture& f = fixture();
  const NumericIk ik(f.robot);
  std::size_t i = 0;
  long iterations = 0;
  for (auto _ : state) {
    const std::size_t k = i++ & 1023U;
    NumericIkResult r = ik.solve(f.targets[k], f.q[k] + 0.05 * JointVector::Ones());
    iterations += r.iterations;
    benchmark::DoNotOptimize(r);
  }
  state.counters["iters_per_solve"] =
      benchmark::Counter(static_cast<double>(iterations), benchmark::Counter::kAvgIterations);
}
BENCHMARK(BM_NumericIkNearbySeed);

}  // namespace

BENCHMARK_MAIN();
