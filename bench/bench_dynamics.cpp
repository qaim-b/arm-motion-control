// M4 timing benchmarks (Google Benchmark). Run from the release preset; bench/run_m4_m5.sh saves
// the output to docs/results/m4_benchmarks.{txt,json}.
//
// Inputs are precomputed (1024 random states, fixed seed) and cycled, so each timed call sees a
// different, realistic input and no setup is timed. MuJoCo's mj_inverse / mj_fullM are timed too,
// for context only: they do more work per call (whole-model pipeline stages, sparse M).

#include <array>
#include <cstddef>
#include <stdexcept>
#include <vector>

#include <benchmark/benchmark.h>

#include <amc/dynamics/dynamics_model.hpp>

#include "dynamics_checks.hpp"
#include "mujoco_reference.hpp"

namespace {

using namespace amc;

struct Fixture {
  RobotModel robot = RobotModel::fromXmlFile(testing::cellXmlPath());
  dynamics::DynamicsModel model{robot};
  dynamics::DynamicsModel loaded{robot};
  std::vector<JointVector> q, qd, qdd;

  Fixture() {
    loaded.setPayload(testing::testPayload());
    testing::StateSampler sampler(robot, 99);
    for (int i = 0; i < 1024; ++i) {
      q.push_back(sampler.q());
      qd.push_back(sampler.qd());
      qdd.push_back(sampler.qdd());
    }
  }
};

const Fixture& fixture() {
  static const Fixture f;
  return f;
}

void BM_Rnea(benchmark::State& state) {
  const Fixture& f = fixture();
  std::size_t i = 0;
  for (auto _ : state) {
    const std::size_t k = i++ & 1023U;
    JointVector tau = f.model.inverseDynamics(f.q[k], f.qd[k], f.qdd[k]);
    benchmark::DoNotOptimize(tau);
  }
}
BENCHMARK(BM_Rnea);

void BM_RneaWithPayload(benchmark::State& state) {
  const Fixture& f = fixture();
  std::size_t i = 0;
  for (auto _ : state) {
    const std::size_t k = i++ & 1023U;
    JointVector tau = f.loaded.inverseDynamics(f.q[k], f.qd[k], f.qdd[k]);
    benchmark::DoNotOptimize(tau);
  }
}
BENCHMARK(BM_RneaWithPayload);

void BM_Gravity(benchmark::State& state) {
  const Fixture& f = fixture();
  std::size_t i = 0;
  for (auto _ : state) {
    JointVector g = f.model.gravity(f.q[i++ & 1023U]);
    benchmark::DoNotOptimize(g);
  }
}
BENCHMARK(BM_Gravity);

void BM_MassMatrixCrba(benchmark::State& state) {
  const Fixture& f = fixture();
  std::size_t i = 0;
  for (auto _ : state) {
    Matrix6 M = f.model.massMatrix(f.q[i++ & 1023U]);
    benchmark::DoNotOptimize(M);
  }
}
BENCHMARK(BM_MassMatrixCrba);

void BM_ForwardDynamics(benchmark::State& state) {
  const Fixture& f = fixture();
  std::size_t i = 0;
  for (auto _ : state) {
    const std::size_t k = i++ & 1023U;
    JointVector qdd = f.model.forwardDynamics(f.q[k], f.qd[k], f.qdd[k]);
    benchmark::DoNotOptimize(qdd);
  }
}
BENCHMARK(BM_ForwardDynamics);

// ---- references (MuJoCo), context only
struct MujocoFixture {
  mjModel* m = nullptr;
  mjData* d = nullptr;
  MujocoFixture() {
    std::array<char, 1024> error{};
    m = mj_loadXML(testing::cellXmlPath().c_str(), nullptr, error.data(), 1024);
    if (m == nullptr) throw std::runtime_error(error.data());
    m->opt.disableflags |= mjDSBL_CONSTRAINT;
    d = mj_makeData(m);
  }
  ~MujocoFixture() {
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  MujocoFixture(const MujocoFixture&) = delete;
  MujocoFixture& operator=(const MujocoFixture&) = delete;
  void set(const Fixture& f, std::size_t k) const {
    for (int j = 0; j < kNumJoints; ++j) {
      d->qpos[f.robot.link(j).mj_qpos_adr] = f.q[k][j];
      d->qvel[f.robot.link(j).mj_dof_adr] = f.qd[k][j];
      d->qacc[f.robot.link(j).mj_dof_adr] = f.qdd[k][j];
    }
  }
};

void BM_Reference_MujocoInverse(benchmark::State& state) {
  const Fixture& f = fixture();
  const MujocoFixture mj;
  std::size_t i = 0;
  for (auto _ : state) {
    mj.set(f, i++ & 1023U);
    mj_inverse(mj.m, mj.d);
    benchmark::DoNotOptimize(mj.d->qfrc_inverse[0]);
  }
}
BENCHMARK(BM_Reference_MujocoInverse);

void BM_Reference_MujocoMakeMAndFullM(benchmark::State& state) {
  const Fixture& f = fixture();
  const MujocoFixture mj;
  std::array<mjtNum, 36> full{};
  std::size_t i = 0;
  for (auto _ : state) {
    mj.set(f, i++ & 1023U);
    mj_kinematics(mj.m, mj.d);
    mj_comPos(mj.m, mj.d);
    mj_makeM(mj.m, mj.d);  // composite inertias + sparse M
    mj_fullM(mj.m, mj.d, full.data());
    benchmark::DoNotOptimize(full);
  }
}
BENCHMARK(BM_Reference_MujocoMakeMAndFullM);

}  // namespace

BENCHMARK_MAIN();
