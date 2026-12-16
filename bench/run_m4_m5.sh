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
cmake --build --preset release -j3 --target m4_acceptance bench_dynamics m5_acceptance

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

echo "== M5 acceptance (writes $out/m5_acceptance.{json,txt}, m5_grid_sweep.csv, m5_phase_plane.csv,"
echo "   m5_payload_torque.csv; the export for the toppra comparison goes to the build tree)"
work="$build/m5"
mkdir -p "$work"
"$build/bench/m5_acceptance" "$out" "$work" || status=$?

echo "== M5 vs the Python toppra package (writes $out/m5_toppra_comparison.{json,txt})"
if PIP_CACHE_DIR=/ws/build/pip-cache python3 -m pip install -q --break-system-packages \
    toppra==0.6.11; then
  python3 scripts/m5_toppra_compare.py "$work/m5_reference_paths.json" "$out" || status=$?
else
  echo "pip install toppra failed: comparison not run" >&2
  status=1
fi

echo "== M5 plots (writes $out/m5_phase_plane.png, $out/m5_grid_sweep.png)"
python3 scripts/plot_m5.py "$out" || status=$?

exit "$status"
