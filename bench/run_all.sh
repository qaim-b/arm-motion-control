#!/usr/bin/env bash
# Build the release preset and regenerate every M1 result file in docs/results/.
# Run inside the dev container from the repo root:
#   scripts/dev.sh "bench/run_all.sh"
set -euo pipefail
cd "$(dirname "$0")/.."
out=docs/results
build=/ws/build/arm-motion-control/release
mkdir -p "$out"

cmake --preset release -DAMC_BUILD_BENCHMARKS=ON
cmake --build --preset release --target m1_acceptance numeric_ik_sweep bench_kinematics

echo "== acceptance (writes $out/m1_acceptance.{json,txt}, m1_numeric_ik_iterations.csv)"
status=0
"$build/bench/m1_acceptance" "$out" 10000 || status=$?

echo "== numeric IK design sweep (tuning seed 7) -> $out/m1_numeric_ik_sweep.csv"
"$build/bench/numeric_ik_sweep" 10000 7 > "$out/m1_numeric_ik_sweep.csv"

echo "== timing benchmarks -> $out/m1_benchmarks.{txt,json}"
{
  echo "# $(date -u +%Y-%m-%dT%H:%M:%SZ) (container clock), $(nproc) CPUs:"
  grep -m1 'model name' /proc/cpuinfo || true
  "$build/bench/bench_kinematics" --benchmark_repetitions=5 \
    --benchmark_report_aggregates_only=true --benchmark_min_time=0.5s \
    --benchmark_out="$out/m1_benchmarks.json" --benchmark_out_format=json
} 2>&1 | tee "$out/m1_benchmarks.txt"

echo "== M4 dynamics + M5 TOPP-RA (bench/run_m4_m5.sh)"
AMC_BUILD_DIR="$build" bench/run_m4_m5.sh || status=$?

echo "== M6 control (bench/run_m6.sh)"
AMC_BUILD_DIR="$build" bench/run_m6.sh || status=$?

exit "$status"
