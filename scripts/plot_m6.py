#!/usr/bin/env python3
"""Plot for M6 from bench/m6_acceptance's CSV (run inside the dev container):

  python3 scripts/plot_m6.py docs/results

  m6_tracking.png  top: tool position error against time for PD + gravity and computed torque,
                   nominal model and +-10% mass mismatch, on the benchmark path where computed
                   torque (nominal) has its largest error; bottom: computed torque's applied
                   torque / limit on the same run, per joint.
  m6_gain_sweep.png  max tool error and torque jitter against the natural frequency wn, both
                   controllers, nominal model (m6_gain_sweep.csv).
"""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

PD = "#f47230"  # categorical slot 2
CT = "#257de0"  # categorical slot 1
JOINTS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]  # slots 1-6
INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"


def read_csv(path: Path) -> tuple[str, dict[str, np.ndarray]]:
    with path.open() as f:
        lines = f.readlines()
    comment = lines[0].lstrip("# ").strip()
    rows = list(csv.DictReader(line for line in lines if not line.startswith("#")))
    return comment, {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def style(ax, xlabel: str, ylabel: str) -> None:
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.set_xlabel(xlabel, color=INK2, fontsize=10)
    ax.set_ylabel(ylabel, color=INK2, fontsize=10)


def plot_sweep(out: Path, chosen: float) -> None:
    with (out / "m6_gain_sweep.csv").open() as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith("#")))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(9.6, 4.0))
    fig.patch.set_facecolor("white")
    for kind, color, label in (("pd_gravity", PD, "PD + gravity"),
                               ("computed_torque", CT, "computed torque")):
        r = [x for x in rows if x["controller"] == kind]
        wn = np.array([float(x["wn"]) for x in r])
        ee = np.array([float(x["max_ee_mm"]) for x in r])
        step = np.array([100.0 * float(x["rms_torque_step"]) for x in r])
        sat = np.array([int(x["saturated_cycles"]) > 0 for x in r])
        for ax, y in ((ax1, ee), (ax2, step)):
            ax.plot(wn, y, color=color, linewidth=2.0, label=label)
            ax.scatter(wn[~sat], y[~sat], s=36, color=color, edgecolor="white", linewidth=1.5,
                       zorder=3)
            ax.scatter(wn[sat], y[sat], s=36, facecolor="white", edgecolor=color, linewidth=1.5,
                       zorder=3)
    ax1.axhline(5.0, color=INK2, linewidth=1.0, linestyle=":")
    ax1.text(10.5, 5.0, "5 mm target", color=INK2, fontsize=8, va="bottom")
    for ax in (ax1, ax2):
        ax.axvline(chosen, color=AXIS, linewidth=1.0)
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xticks([10, 20, 40, 80, 160])
        ax.set_xticklabels(["10", "20", "40", "80", "160"])
    style(ax1, "natural frequency wn (rad/s)", "max tool position error (mm)")
    style(ax2, "natural frequency wn (rad/s)", "RMS torque change per cycle (% of limit)")
    ax1.legend(loc="lower left", frameon=False, fontsize=8, labelcolor=INK2)
    ax2.text(0.02, 0.97, "hollow marker: torque saturated in some cycle", transform=ax2.transAxes,
             color=INK2, fontsize=8, va="top")
    ax1.set_title("Error falls about as 1/wn\u00b2 (friction)", color=INK, fontsize=11, loc="left")
    ax2.set_title(f"Torque jitter rises with wn (chosen: {chosen:g})", color=INK, fontsize=11,
                  loc="left")
    fig.tight_layout()
    fig.savefig(out / "m6_gain_sweep.png", dpi=130)
    plt.close(fig)
    print(f"wrote {out / 'm6_gain_sweep.png'}")


def main() -> int:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "docs/results")
    comment, d = read_csv(out / "m6_tracking.csv")
    path_label = comment.split(":")[1].split("(")[0].strip()  # "benchmark path N"
    t = d["t"]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.0, 7.4), gridspec_kw={"height_ratios": [3, 2]})
    fig.patch.set_facecolor("white")
    ax1.plot(t, d["ee_pd_nominal"], color=PD, linewidth=2.0, label="PD + gravity, nominal model")
    ax1.plot(t, d["ee_pd_mismatch"], color=PD, linewidth=1.2, linestyle="--",
             label="PD + gravity, masses \u00b110%")
    ax1.plot(t, d["ee_ct_nominal"], color=CT, linewidth=2.0, label="computed torque, nominal model")
    ax1.plot(t, d["ee_ct_mismatch"], color=CT, linewidth=1.2, linestyle="--",
             label="computed torque, masses \u00b110%")
    ax1.axhline(5.0, color=INK2, linewidth=1.0, linestyle=":")
    ax1.text(t[-1], 5.0, "5 mm target", color=INK2, fontsize=8, ha="right", va="bottom")
    ax1.set_yscale("log")
    ax1.set_ylim(1e-3, max(20.0, 1.5 * d["ee_pd_nominal"].max()))
    ax1.set_xlim(0, t[-1])
    style(ax1, "time t (s)", "tool position error (mm)")
    ax1.legend(loc="lower right", frameon=False, fontsize=8, labelcolor=INK2)
    ax1.set_title(f"Tracking error at full TOPP-RA speed ({path_label}, realistic plant)",
                  color=INK, fontsize=11, loc="left")

    for j in range(6):
        ax2.plot(t, d[f"tau{j + 1}"], color=JOINTS[j], linewidth=1.2, label=f"joint {j + 1}")
    for y in (-1.0, 1.0):
        ax2.axhline(y, color=INK2, linewidth=1.0, linestyle=":")
    ax2.set_ylim(-1.45, 1.15)  # room for the legend below the -1 line
    ax2.set_xlim(0, t[-1])
    style(ax2, "time t (s)", "tau / tau_max")
    ax2.legend(loc="lower center", ncol=6, frameon=False, fontsize=8, labelcolor=INK2,
               columnspacing=1.0, handlelength=1.5)
    ax2.set_title("Computed torque (nominal): applied torque against the limits",
                  color=INK, fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(out / "m6_tracking.png", dpi=130)
    plt.close(fig)
    print(f"wrote {out / 'm6_tracking.png'}")

    with (out / "m6_acceptance.json").open() as f:
        chosen = float(json.load(f)["natural_frequency"])
    plot_sweep(out, chosen)
    return 0


if __name__ == "__main__":
    sys.exit(main())
