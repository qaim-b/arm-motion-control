#!/usr/bin/env python3
"""How far the mass-matrix diagonal moves from its value at home (run inside the dev container):

  python3 scripts/m6_mass_matrix_range.py models/cell.xml docs/results/m6_mass_matrix_range.txt

PD + gravity uses fixed gains kp_i = M_ii(home) wn^2 (control::PdGains::fromBandwidth), so joint
i's real natural frequency is wn sqrt(M_ii(home) / M_ii(q)). This prints the range of
M_ii(q) / M_ii(home) over random configurations within the joint limits, and the range of
natural frequency that gives, from MuJoCo's mass matrix (not our CRBA).
"""

from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np

HOME = np.array([-np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])  # sim::home
SAMPLES = 5000
SEED = 0


def arm_mass_matrix(m: mujoco.MjModel, d: mujoco.MjData, q: np.ndarray) -> np.ndarray:
    d.qpos[:6] = q
    mujoco.mj_forward(m, d)
    full = np.zeros((m.nv, m.nv))
    for j in range(m.nv):
        e = np.zeros(m.nv)
        e[j] = 1.0
        col = np.zeros(m.nv)
        mujoco.mj_mulM(m, d, col, e)
        full[:, j] = col
    return full[:6, :6]


def main() -> int:
    xml, out = Path(sys.argv[1]), Path(sys.argv[2])
    m = mujoco.MjModel.from_xml_path(str(xml))
    d = mujoco.MjData(m)
    home = np.diag(arm_mass_matrix(m, d, HOME))
    rng = np.random.default_rng(SEED)
    lo, hi = m.jnt_range[:6, 0], m.jnt_range[:6, 1]
    ratios = np.array([np.diag(arm_mass_matrix(m, d, rng.uniform(lo, hi))) / home
                       for _ in range(SAMPLES)])
    lo_r, hi_r = ratios.min(axis=0), ratios.max(axis=0)

    def row(name: str, v: np.ndarray, fmt: str = "{:7.3f}") -> str:
        return f"{name:<34}" + " ".join(fmt.format(x) for x in v)

    lines = [
        f"# scripts/m6_mass_matrix_range.py: {SAMPLES} configurations uniform within the joint "
        f"limits (seed {SEED}), MuJoCo mass matrix of {xml.name}, including armature.",
        row("joint", np.arange(1, 7), "{:7d}"),
        row("M_ii(home) (kg m^2)", home),
        row("min M_ii(q) / M_ii(home)", lo_r),
        row("max M_ii(q) / M_ii(home)", hi_r),
        row("PD natural frequency / wn, min", 1.0 / np.sqrt(hi_r)),
        row("PD natural frequency / wn, max", 1.0 / np.sqrt(lo_r)),
    ]
    out.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
