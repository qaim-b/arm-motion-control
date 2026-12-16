#!/usr/bin/env bash
# Build the release preset and regenerate every M6 (control) result file in docs/results/.
# Run inside the dev container from the repo root:
#   scripts/dev.sh "bench/run_m6.sh"          (bench/run_all.sh also calls it)
# Optional: AMC_BUILD_DIR overrides the release build tree.
set -euo pipefail
cd "$(dirname "$0")/.."
out=docs/results
build=${AMC_BUILD_DIR:-/ws/build/arm-motion-control/release}
mkdir -p "$out"

cmake --preset release -DAMC_BUILD_BENCHMARKS=ON
cmake --build --preset release -j3 --target m6_acceptance

status=0
echo "== M6 acceptance (writes $out/m6_acceptance.{json,txt}, $out/m6_{tracking,gain_sweep}.csv)"
"$build/bench/m6_acceptance" "$out" || status=$?

echo "== M6 mass-matrix range (writes $out/m6_mass_matrix_range.txt)"
python3 scripts/m6_mass_matrix_range.py models/cell.xml "$out/m6_mass_matrix_range.txt" || status=$?

echo "== M6 plots (writes $out/m6_tracking.png, $out/m6_gain_sweep.png)"
python3 scripts/plot_m6.py "$out" || status=$?

exit "$status"
