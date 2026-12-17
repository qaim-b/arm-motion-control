#!/usr/bin/env bash
# Kitchen helper, K2 in simulation: fetch every item of the standard kitchen, executed in MuJoCo
# with the deployed timing and control (TOPP-RA, computed torque, realistic plant). Writes
# docs/results/kitchen_helper/:
#   fetch_trials.txt      one line per trial: every item from a fresh kitchen, planner seeds
#                         0..4 (40 trials), with the run's summary and fetch verdict
#   fetch_sequence.txt    one run that fetches rice, tea and cereal one after the other, so the
#                         handover spots fill up (the full pick_place_run output)
#   fetch_summary.txt     success count, and time per fetch per item (median over seeds)
# The sequence run's files stay in $AMC_RUN_DIR (default /ws/build/arm-motion-control/kitchen)
# for scripts/export_viewer.py; every trial's files are deleted. About two minutes.
#   scripts/dev.sh "bench/run_kitchen_fetch.sh"
set -euo pipefail
cd "$(dirname "$0")/.."
out=docs/results/kitchen_helper
build=${AMC_BUILD_DIR:-/ws/build/arm-motion-control/release}
run=${AMC_RUN_DIR:-/ws/build/arm-motion-control/kitchen}
scratch=/ws/build/arm-motion-control/kitchen-scratch
mkdir -p "$out"

cmake --preset release -DAMC_BUILD_APPS=ON > /dev/null
cmake --build --preset release -j3 --target pick_place_run
app="$build/apps/pick_place_run"
items=$(awk '$1 == "item" { print $2 }' models/kitchen/standard.kitchen)

{
  echo "# pick_place_run --kitchen standard --fetch ITEM --seed S (fresh kitchen per trial)"
  echo "# $(date -u +%Y-%m-%dT%H:%M:%SZ), commit $(git rev-parse --short HEAD 2>/dev/null || echo unknown)"
  for item in $items; do
    for seed in 0 1 2 3 4; do
      rm -rf "$scratch"
      log=$("$app" --kitchen standard --fetch "$item" --seed "$seed" --out "$scratch" 2>&1) || true
      verdict=$(echo "$log" | grep '^fetch: ' || echo "fetch: item=$item ok=0 (no verdict: $(echo "$log" | tail -1))")
      summary=$(echo "$log" | grep '^summary: ' | sed 's/^summary: //' || true)
      echo "seed=$seed $verdict $summary"
    done
  done
} | tee "$out/fetch_trials.txt"
rm -rf "$scratch"

echo "== sequence: rice, tea, cereal"
rm -rf "$run"
"$app" --kitchen standard --fetch rice,tea,cereal --seed 0 --out "$run" | tee "$out/fetch_sequence.txt"

python3 - "$out" <<'PY'
import re, statistics, sys
out = sys.argv[1]
rows = [l for l in open(f"{out}/fetch_trials.txt") if l.startswith("seed=")]
by_item = {}
ok = 0
for l in rows:
    item = re.search(r"item=(\w+)", l).group(1)
    good = " ok=1 " in l
    ok += good
    t = re.search(r"total_s=([\d.]+)", l)
    by_item.setdefault(item, []).append((good, float(t.group(1)) if t else None,
        float(re.search(r"rest_error_mm=([\d.]+)", l).group(1)) if "rest_error_mm" in l else None))
seq = open(f"{out}/fetch_sequence.txt").read()
lines = [f"trials: {ok} of {len(rows)} fetched (fresh kitchen each, planner seeds 0-4)"]
lines.append("item       ok   time per fetch, median (min-max)   max rest error")
for item, v in by_item.items():
    ts = [t for _, t, _ in v if t is not None]
    es = [e for _, _, e in v if e is not None]
    lines.append(f"{item:<10} {sum(g for g, _, _ in v)}/{len(v)}  {statistics.median(ts):6.2f} s ({min(ts):.2f}-{max(ts):.2f})"
                 f"            {max(es):.1f} mm")
m = re.search(r"fetch summary: (\d+) of (\d+) ok", seq)
lines.append(f"sequence rice, tea, cereal: {m.group(1)} of {m.group(2)} ok" if m else "sequence: no summary")
open(f"{out}/fetch_summary.txt", "w").write("\n".join(lines) + "\n")
print("\n".join(lines))
PY
