#!/usr/bin/env bash
# Build the release preset and regenerate every result file in docs/results/ (M1, M2, M3), and
# the kitchen shelf-reach scan in docs/results/kitchen/.
# The M3 runs take several minutes (1,000 planning queries, 20 full sequences).
# Run inside the dev container from the repo root:
#   scripts/dev.sh "bench/run_all.sh"
set -euo pipefail
cd "$(dirname "$0")/.."
out=docs/results
build=/ws/build/arm-motion-control/release
mkdir -p "$out"

cmake --preset release -DAMC_BUILD_BENCHMARKS=ON
cmake --build --preset release --target m1_acceptance numeric_ik_sweep bench_kinematics \
  m2_acceptance bench_collision m3_queries m3_sequence kitchen_shelf_reach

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

echo "== M2 acceptance (writes $out/m2_acceptance.{json,txt}, m2_self_pairs.csv)"
"$build/bench/m2_acceptance" "$out" 100000 || status=$?

echo "== M2 timing benchmarks -> $out/m2_benchmarks.{txt,json}"
{
  echo "# $(date -u +%Y-%m-%dT%H:%M:%SZ) (container clock), $(nproc) CPUs:"
  grep -m1 'model name' /proc/cpuinfo || true
  "$build/bench/bench_collision" --benchmark_repetitions=5 \
    --benchmark_report_aggregates_only=true --benchmark_min_time=0.5s \
    --benchmark_out="$out/m2_benchmarks.json" --benchmark_out_format=json
} 2>&1 | tee "$out/m2_benchmarks.txt"

echo "== M3 random queries (writes $out/m3_queries.{json,txt,csv})"
"$build/bench/m3_queries" "$out" 1000 1.0 || status=$?

echo "== M3 full sequence on 20 seeds (writes $out/m3_sequence.{json,txt,csv})"
"$build/bench/m3_sequence" "$out" 20 0 || status=$?

echo "== Kitchen shelf reach (writes $out/kitchen/shelf_reach.txt)"
mkdir -p "$out/kitchen"
"$build/bench/kitchen_shelf_reach" "$out/kitchen" || status=$?

echo "== M4 dynamics + M5 TOPP-RA (bench/run_m4_m5.sh)"
AMC_BUILD_DIR="$build" bench/run_m4_m5.sh || status=$?

echo "== M6 control (bench/run_m6.sh)"
AMC_BUILD_DIR="$build" bench/run_m6.sh || status=$?

exit "$status"
