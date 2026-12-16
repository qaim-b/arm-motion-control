#!/usr/bin/env python3
"""Plots for M5 from bench/m5_acceptance's CSV output (run inside the dev container):

  python3 scripts/plot_m5.py docs/results

  m5_phase_plane.png  payload demonstration path: phase plane (path speed s' against s, with the
                      velocity-limit curve and the controllable-set boundary) without and with the
                      4 kg payload, and |tau| / tau_max of the limiting joint against time
  m5_grid_sweep.png   worst 1 kHz limit ratio and duration error against grid size, collocation
                      vs interpolation
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

NOMINAL = "#257de0"  # categorical slot 1
PAYLOAD = "#f47230"  # categorical slot 2
INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"


def read_csv(path: Path) -> dict[str, list[str]]:
    with path.open() as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith("#")))
    return {k: [r[k] for r in rows] for k in rows[0]}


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


def phase_plane(out: Path) -> None:
    pp = read_csv(out / "m5_phase_plane.csv")
    s = np.array(pp["s"], float)
    v_lim = np.array(pp["sd_velocity_limit"], float)
    k_nom = np.array(pp["sd_controllable_nominal"], float)
    k_pay = np.array(pp["sd_controllable_payload"], float)
    sd_nom = np.array(pp["sd_nominal"], float)
    sd_pay = np.array(pp["sd_payload"], float)
    T_nom = float(pp["t_nominal"][-1])
    T_pay = float(pp["t_payload"][-1])
    torque_stage = np.array([a == "torque" for a in pp["active_payload"]])

    tq = read_csv(out / "m5_payload_torque.csv")
    case = np.array(tq["case"])
    t = np.array(tq["t"], float)
    ratios = np.abs(np.column_stack([np.array(tq[f"j{j}"], float) for j in range(1, 7)]))
    pay = case == "payload_4kg"
    joint = int(np.argmax(ratios[pay].max(axis=0)))  # the joint that reaches its limit

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.0, 7.6), gridspec_kw={"height_ratios": [3, 2]})
    fig.patch.set_facecolor("white")
    top = 1.25 * max(sd_nom.max(), k_nom.max(), sd_pay.max())
    ax1.plot(s, np.minimum(v_lim, 10 * top), color=INK2, linewidth=1.2, linestyle=":")
    ax1.plot(s, k_nom, color=NOMINAL, linewidth=1.0, linestyle="--", alpha=0.8)
    ax1.plot(s, k_pay, color=PAYLOAD, linewidth=1.0, linestyle="--", alpha=0.8)
    ax1.plot(s, sd_nom, color=NOMINAL, linewidth=2.0)
    ax1.plot(s, sd_pay, color=PAYLOAD, linewidth=2.0)
    # Torque-limited stages of the payload profile: a rug along the bottom.
    ax1.plot(s[torque_stage], np.full(torque_stage.sum(), 0.02 * top), linestyle="none",
             marker="|", markersize=8, color=PAYLOAD, alpha=0.6)
    ax1.set_ylim(0, top)
    ax1.set_xlim(0, 1)
    style(ax1, "path parameter s (chord-length, 0 to 1)", "path speed s' (1/s)")
    i_nom = int(np.argmax(sd_nom))
    i_pay = int(np.argmax(sd_pay))
    ax1.annotate("no payload", (s[i_nom], sd_nom[i_nom]), xytext=(0, 8),
                 textcoords="offset points", ha="center", color=INK, fontsize=9)
    ax1.annotate("4 kg payload", (s[i_pay], sd_pay[i_pay]), xytext=(0, -16),
                 textcoords="offset points", ha="center", color=INK, fontsize=9)
    ax1.text(0.01, 0.045 * top, "torque-limited stages (4 kg)", color=INK2, fontsize=8)
    from matplotlib.lines import Line2D
    ax1.legend(handles=[
        Line2D([], [], color=NOMINAL, linewidth=2.0, label="no payload"),
        Line2D([], [], color=PAYLOAD, linewidth=2.0, label="4 kg payload"),
        Line2D([], [], color=INK2, linewidth=1.0, linestyle="--",
               label="controllable-set boundary (same colours)"),
        Line2D([], [], color=INK2, linewidth=1.2, linestyle=":", label="velocity limit"),
    ], loc="lower center", bbox_to_anchor=(0.58, 0.1), frameon=False, fontsize=8,
        labelcolor=INK2)
    ax1.set_title("Payload demonstration path (depalletising lift): phase plane",
                  color=INK, fontsize=11, loc="left")

    nom = case == "nominal"
    ax2.axhline(1.0, color=INK2, linewidth=1.0, linestyle=":")
    ax2.plot(t[nom], ratios[nom, joint], color=NOMINAL, linewidth=2.0, label="no payload")
    ax2.plot(t[pay], ratios[pay, joint], color=PAYLOAD, linewidth=2.0, label="4 kg payload")
    ax2.set_ylim(0, 1.15)
    ax2.set_xlim(0, max(t[nom].max(), t[pay].max()))
    style(ax2, "time t (s)", f"|tau_{joint + 1}| / tau_max")
    ax2.text(0.0, 1.02, "torque limit", color=INK2, fontsize=8, va="bottom")
    ax2.legend(loc="upper right", bbox_to_anchor=(1.0, 0.82), frameon=False, fontsize=8,
               labelcolor=INK2)
    ax2.set_title(f"Joint {joint + 1} torque at 1 kHz (our RNEA): durations "
                  f"{T_nom:.3f} s vs {T_pay:.3f} s (x{T_pay / T_nom:.3f})",
                  color=INK, fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(out / "m5_phase_plane.png", dpi=130)
    plt.close(fig)


def grid_sweep(out: Path) -> None:
    gs = read_csv(out / "m5_grid_sweep.csv")
    scheme = np.array(gs["discretization"])
    n = np.array(gs["grid_intervals"], float)
    ratio = np.array(gs["max_limit_ratio"], float)
    err = np.array(gs["max_rel_duration_error"], float)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.0, 4.0))
    fig.patch.set_facecolor("white")
    for name, color in (("interpolation", NOMINAL), ("collocation", PAYLOAD)):
        m = scheme == name
        order = np.argsort(n[m])
        over = 100 * (ratio[m][order] - 1.0)
        pos = over > 0  # no overshoot at all cannot go on a log axis; said in a note instead
        ax1.plot(n[m][order][pos], over[pos], color=color, linewidth=2.0, marker="o",
                 markersize=5, label=name)
        if (~pos).any():
            ax1.text(n[m][order][pos][-1] * 1.15, over[pos][-1],
                     f"no overshoot at N >= {int(n[m][order][~pos][0])}", color=INK2, fontsize=8,
                     va="center")
        e = err[m][order]
        keep = e > 0  # the N = 8000 interpolation run is the reference (error 0)
        ax2.plot(n[m][order][keep], 100 * e[keep], color=color, linewidth=2.0, marker="o",
                 markersize=5, label=name)
    ax1.axhline(1.0, color=INK2, linewidth=1.0, linestyle=":")
    ax1.text(26, 1.15, "1% acceptance limit", color=INK2, fontsize=8)
    for ax in (ax1, ax2):
        ax.set_xscale("log")
        ax.set_yscale("log")
    style(ax1, "grid intervals N", "worst limit overshoot at 1 kHz (%)")
    style(ax2, "grid intervals N", "max duration error vs N = 8000 (%)")
    ax1.legend(frameon=False, fontsize=8, labelcolor=INK2)
    ax1.set_title("Limit overshoot between grid points", color=INK, fontsize=11, loc="left")
    ax2.set_title("Duration convergence", color=INK, fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(out / "m5_grid_sweep.png", dpi=130)
    plt.close(fig)


def main() -> int:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "docs/results")
    phase_plane(out)
    grid_sweep(out)
    print(f"wrote {out / 'm5_phase_plane.png'} and {out / 'm5_grid_sweep.png'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
