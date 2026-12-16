#!/usr/bin/env bash
# Build the release preset and regenerate every M4 (dynamics) and M5 (TOPP-RA) result file in
# docs/results/. Run inside the dev container from the repo root:
#   scripts/dev.sh "bench/run_m4_m5.sh"          (bench/run_all.sh also calls it)
# Optional: AMC_BUILD_DIR overrides the release build tree.
set -euo pipefail
cd "$(dirname "$0")/.."
out=docs/results
build=${AMC_BUILD_DIR:-/ws/build/arm-motion-control/release}
mkdir -p "$out"

cmake --preset release -DAMC_BUILD_BENCHMARKS=ON
cmake --build --preset release -j3 --target m4_acceptance bench_dynamics

status=0
echo "== M4 acceptance (writes $out/m4_acceptance.{json,txt})"
"$build/bench/m4_acceptance" "$out" 10000 || status=$?

echo "== M4 timing benchmarks -> $out/m4_benchmarks.{txt,json}"
{
  echo "# $(date -u +%Y-%m-%dT%H:%M:%SZ), $(nproc) CPUs:"
  grep -m1 'model name' /proc/cpuinfo || true
  "$build/bench/bench_dynamics" --benchmark_repetitions=5 \
    --benchmark_report_aggregates_only=true --benchmark_min_time=0.5s \
    --benchmark_out="$out/m4_benchmarks.json" --benchmark_out_format=json
} 2>&1 | tee "$out/m4_benchmarks.txt"

exit "$status"
