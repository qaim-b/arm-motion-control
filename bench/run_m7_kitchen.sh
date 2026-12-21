#!/usr/bin/env bash
# The seed-0 kitchen run with M5 timing and M6 control, and the timing, controller and plant
# comparisons on the same plan. Writes docs/results/kitchen/:
#   pick_place_run_seed0.txt            the default run (TOPP-RA, computed torque, realistic
#                                       plant), the one the viewer bundle is exported from
#   pick_place_run_seed0_<config>.txt   the same plan with another timing, controller or plant
#   m7_seed0_comparison.txt             the summary line of every run above
#   m7_knot_grid.txt                    TOPP-RA grid sweep on the seed-0 plan, and the
#                                       knot-grid unit test's measurement
# The default run's files (model, log, signals, extras) stay in $AMC_RUN_DIR for
# scripts/export_viewer.py (viewer/FORMAT.md); every other run's files are deleted (80-180 MB
# each). About two minutes.
# Run inside the dev container from the repo root:
#   scripts/dev.sh "bench/run_m7_kitchen.sh"
# Optional: AMC_BUILD_DIR overrides the release build tree, AMC_RUN_DIR the default run's folder.
set -euo pipefail
cd "$(dirname "$0")/.."
out=docs/results/kitchen
build=${AMC_BUILD_DIR:-/ws/build/arm-motion-control/release}
run=${AMC_RUN_DIR:-/ws/build/arm-motion-control/run}
scratch=/ws/build/arm-motion-control/run-m7-scratch
mkdir -p "$out"

cmake --preset release -DAMC_BUILD_APPS=ON -DAMC_BUILD_BENCHMARKS=ON > /dev/null
cmake --build --preset release -j3 --target pick_place_run test_trajectory

app="$build/apps/pick_place_run"
status=0

echo "== default run (writes $out/pick_place_run_seed0.txt; files in $run)"
rm -rf "$run"
"$app" --seed 0 --out "$run" | tee "$out/pick_place_run_seed0.txt" || status=$?

# compare NAME ARGS...: the same seed-0 plan with other options; keeps only the text output.
compare() {
  local name=$1
  shift
  echo "== $name: pick_place_run --seed 0 $*"
  "$app" --seed 0 --out "$scratch" "$@" > "$out/pick_place_run_seed0_$name.txt" || status=$?
  grep '^summary' "$out/pick_place_run_seed0_$name.txt" || status=1
  rm -rf "$scratch"
}
compare standin --timing quintic --controller m0-pd --plant ideal
compare quintic_m0pd --timing quintic --controller m0-pd --plant realistic
compare quintic_ct --timing quintic --controller computed-torque --plant realistic
compare toppra_m0pd --timing toppra --controller m0-pd --plant realistic
compare toppra_pdg --timing toppra --controller pd-gravity --plant realistic
compare toppra_ct_ideal --timing toppra --controller computed-torque --plant ideal

echo "== summary (writes $out/m7_seed0_comparison.txt)"
{
  echo "# pick_place_run --seed 0: the summary line of each configuration (bench/run_m7_kitchen.sh)"
  for name in standin quintic_m0pd quintic_ct toppra_m0pd toppra_pdg toppra_ct_ideal; do
    grep -h '^summary' "$out/pick_place_run_seed0_$name.txt"
  done
  grep -h '^summary' "$out/pick_place_run_seed0.txt"
} > "$out/m7_seed0_comparison.txt" || status=$?
cat "$out/m7_seed0_comparison.txt"

echo "== TOPP-RA grid sweep (writes $out/m7_knot_grid.txt)"
{
  echo "# Seed-0 plan, TOPP-RA timing, computed torque on the ideal plant (the reference does not"
  echo "# depend on the plant). --knot-stages 0 is the uniform grid of --grid stages; otherwise the"
  echo "# grid is SplinePath::knotGrid(grid, knot-stages). 'reference peaks' are the largest ratios"
  echo "# of the 1 kHz reference to the full limits (bench/run_m7_kitchen.sh)."
  for cfg in "1000 0" "1000 1" "1000 2" "1000 4" "1000 8" "1000 16" "1000 32" "2000 8" "4000 8" \
             "2000 16"; do
    read -r n m <<< "$cfg"
    echo "-- --grid $n --knot-stages $m"
    "$app" --seed 0 --out "$scratch" --plant ideal --grid "$n" --knot-stages "$m" \
      | grep -E '^(motion|reference peaks)' || status=1
    rm -rf "$scratch"
  done
  echo "-- unit test ToppraTest.KnotGridKeepsTheLimitsWhereWaypointsAreClose (0.1 ms samples)"
  "$build/tests/test_trajectory" --gtest_filter='*KnotGrid*' | grep -E 'uniform grid|OK \]|FAILED' \
    || status=1
} > "$out/m7_knot_grid.txt"
cat "$out/m7_knot_grid.txt"

exit "$status"
