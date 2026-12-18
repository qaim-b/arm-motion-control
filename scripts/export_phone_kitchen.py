#!/usr/bin/env python3
"""Write the phone screen's item list (viewer/src/phone/kitchen.json) from a kitchen file.

    python scripts/export_phone_kitchen.py models/kitchen/standard.kitchen \
        --times ../robot-control-server/docs/results/kitchen_helper/fetch_e2e.jsonl \
        --out viewer/src/phone/kitchen.json

For each item: its name (what the bridge and the server call it) and its label (what the phone
shows). With --times, also typical_s, the median job time of that item's fetches as measured
end to end over the controller API (robot-control-server bench/kitchen/run_fetch_e2e.py, one
JSON line per trial with the server's job report). The phone says "About N seconds" with N
that median rounded up. Without --times, typical_s is null and the phone gives no estimate.
"""
import argparse
import json
import statistics
import sys


def parse_kitchen(path):
    name, items = "", []
    for raw in open(path, encoding="utf-8"):
        line = raw.split("#", 1)[0].strip()
        f = line.split()
        if not f:
            continue
        if f[0] == "kitchen":
            name = " ".join(f[1:])
        elif f[0] == "item":
            if len(f) < 7:
                sys.exit(f"{path}: bad item line: {raw.strip()}")
            items.append({"name": f[1], "label": " ".join(f[6:])})
    return name, items


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kitchen")
    ap.add_argument("--times")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    name, items = parse_kitchen(a.kitchen)
    times, times_source = {}, ""
    if a.times:
        rows = [json.loads(l) for l in open(a.times, encoding="utf-8") if l.strip()]
        head = rows[0] if rows and "trial" not in rows[0] else {}
        for r in rows:
            rep = r.get("report") or {}
            if r.get("trial") == "single" and r.get("fetched") and rep.get("job_s"):
                times.setdefault(r["item"], []).append(rep["job_s"])
        n = sum(len(v) for v in times.values())
        times_source = (f"median job time per item, from {n} fetches over the controller API "
                        f"(robot-control-server {head.get('rcs_commit', '?')}, "
                        f"bench/kitchen/run_fetch_e2e.py, {head.get('started', '?')})")
    out = {
        "name": name,
        "source": a.kitchen.replace("\\", "/"),
        "times_source": times_source,
        "items": [dict(it, typical_s=round(statistics.median(times[it["name"]]), 2)
                       if it["name"] in times else None) for it in items],
    }
    with open(a.out, "w", encoding="utf-8", newline="\n") as f:
        json.dump(out, f, indent=1)
        f.write("\n")
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
