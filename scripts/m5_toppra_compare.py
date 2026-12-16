#!/usr/bin/env python3
"""M5 acceptance: our TOPP-RA durations vs the Python `toppra` package (Pham's reference code).

Input is the file bench/m5_acceptance exports (m5_reference_paths.json): for every reference
path the spline knots and waypoints, our sampled spline (to check that scipy builds the same
curve), the grid, the limits, the payload and our durations. The same problem is then solved
with toppra:

  path        toppra.SplineInterpolator(knots, waypoints, bc_type="natural")
              (scipy CubicSpline; ours is the same natural cubic spline on the same knots)
  velocity    JointVelocityConstraint(+-v)
  accel.      JointAccelerationConstraint(+-a, Interpolation)
  torque      JointTorqueConstraint(inv_dyn, +-tau, friction 0, Interpolation), where inv_dyn is
              MuJoCo's mj_inverse on the cell model (contacts and limits disabled; for the payload
              runs the 4 kg box is added to the tip body with MjSpec, as in the C++ tests). So the
              dynamics are independent of our RNEA.
  solver      TOPPRA(..., gridpoints = our grid, solver_wrapper="seidel",
              parametrizer="ParametrizeConstAccel"), sd_start = sd_end = 0

Acceptance (PLAN.md M5): our duration within 2% of toppra's on the 20 reference paths. The
payload runs and the payload demonstration path are reported too.

Run inside the dev container (bench/run_m4_m5.sh does this, after installing toppra with pip):
  python3 scripts/m5_toppra_compare.py <m5_reference_paths.json> <out_dir>
Writes <out_dir>/m5_toppra_comparison.{json,txt}. Exit code 0 only if the check passes.
"""

from __future__ import annotations

import json
import sys
import time
from importlib import metadata
from pathlib import Path

import mujoco
import numpy as np
import toppra
import toppra.algorithm
import toppra.constraint as constraint

TOLERANCE = 0.02  # PLAN.md M5: duration within 2%


class MujocoInverseDynamics:
    """tau = mj_inverse(q, qd, qdd) for the six arm joints (contacts and joint limits disabled)."""

    def __init__(self, model: mujoco.MjModel, joint_names: list[str]):
        self.m = model
        self.m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT)
        self.d = mujoco.MjData(self.m)
        self.qpos_adr = np.array([self.m.joint(n).qposadr[0] for n in joint_names])
        self.dof_adr = np.array([self.m.joint(n).dofadr[0] for n in joint_names])
        self.calls = 0

    def __call__(self, q, qd, qdd):
        self.calls += 1
        d = self.d
        d.qpos[:] = self.m.qpos0
        d.qvel[:] = 0.0
        d.qacc[:] = 0.0
        d.qpos[self.qpos_adr] = q
        d.qvel[self.dof_adr] = qd
        d.qacc[self.dof_adr] = qdd
        mujoco.mj_inverse(self.m, d)
        return d.qfrc_inverse[self.dof_adr].copy()


def load_model(cfg: dict, with_payload: bool) -> mujoco.MjModel:
    if not with_payload:
        return mujoco.MjModel.from_xml_path(cfg["model_xml"])
    spec = mujoco.MjSpec.from_file(cfg["model_xml"])
    p = cfg["payload"]
    inertia = np.array(p["inertia_com_tool"]).reshape(3, 3)
    tip = spec.body(cfg["tip_body"])
    body = tip.add_body()
    body.name = "test_payload"
    body.pos = p["tip_T_tool_pos"]
    body.quat = p["tip_T_tool_quat_wxyz"]
    body.mass = p["mass"]
    body.ipos = p["com_tool"]
    body.fullinertia = [inertia[0, 0], inertia[1, 1], inertia[2, 2],
                        inertia[0, 1], inertia[0, 2], inertia[1, 2]]
    body.explicitinertial = True
    return spec.compile()


def solve(cfg: dict, path_cfg: dict, inv_dyn: MujocoInverseDynamics, grid: np.ndarray):
    knots = np.array(path_cfg["knots"])
    waypoints = np.array(path_cfg["waypoints"])
    path = toppra.SplineInterpolator(knots, waypoints, bc_type="natural")

    # Same curve? Compare with our spline at the exported points.
    s = np.array(path_cfg["check_s"])
    spline_err = max(
        np.max(np.abs(path(s) - np.array(path_cfg["check_q"]))),
        np.max(np.abs(path(s, 1) - np.array(path_cfg["check_dq"]))),
        np.max(np.abs(path(s, 2) - np.array(path_cfg["check_ddq"]))),
    )

    v = np.array(cfg["velocity_limits"])
    a = np.array(cfg["acceleration_limits"])
    tau = np.array(cfg["torque_limits"])
    interp = constraint.DiscretizationType.Interpolation
    constraints = [
        constraint.JointVelocityConstraint(np.column_stack([-v, v])),
        constraint.JointAccelerationConstraint(np.column_stack([-a, a]),
                                               discretization_scheme=interp),
        constraint.JointTorqueConstraint(inv_dyn, np.column_stack([-tau, tau]),
                                         np.zeros(len(tau)), discretization_scheme=interp),
    ]
    instance = toppra.algorithm.TOPPRA(constraints, path, gridpoints=grid,
                                       solver_wrapper="seidel",
                                       parametrizer="ParametrizeConstAccel")
    t0 = time.perf_counter()
    traj = instance.compute_trajectory(0, 0)
    solve_s = time.perf_counter() - t0
    if traj is None:
        return None, spline_err, None, solve_s
    sd = np.asarray(instance.problem_data.sd_vec)
    return float(traj.duration), spline_err, sd, solve_s


def main() -> int:
    export, out_dir = Path(sys.argv[1]), Path(sys.argv[2])
    cfg = json.loads(export.read_text())
    version = metadata.version("toppra")
    knots0 = cfg["paths"][0]["knots"]
    grid = np.array(cfg["grid"])
    if abs(grid[0] - knots0[0]) > 1e-12 or abs(grid[-1] - knots0[-1]) > 1e-12:
        raise SystemExit("grid does not span the path interval")
    grid[0], grid[-1] = knots0[0], knots0[-1]  # toppra checks the end points exactly

    dyn = {
        "nominal": MujocoInverseDynamics(load_model(cfg, False), cfg["joint_names"]),
        "payload_4kg": MujocoInverseDynamics(load_model(cfg, True), cfg["joint_names"]),
    }

    rows = []
    cases = [(f"path {k}", k, p) for k, p in enumerate(cfg["paths"])]
    cases.append(("demo", -1, cfg["demo_path"]))
    for label, k, p in cases:
        for case, ours_key, sd_key in (("nominal", "duration", "sd"),
                                       ("payload_4kg", "payload_duration", "payload_sd")):
            T_ref, spline_err, sd_ref, solve_s = solve(cfg, p, dyn[case], grid)
            ours = p[ours_key]
            row = {"path": label, "index": k, "case": case, "ours_s": ours,
                   "toppra_s": T_ref, "spline_max_diff": float(spline_err),
                   "toppra_solve_s": solve_s}
            if T_ref is None:
                row.update(rel_diff=None, sd_max_abs_diff=None)
            else:
                row["rel_diff"] = ours / T_ref - 1.0
                sd_ours = np.array(p[sd_key])
                row["sd_max_abs_diff"] = float(np.max(np.abs(sd_ours - sd_ref)))
                row["sd_max"] = float(np.max(sd_ref))
            rows.append(row)
            ref_text = "FAILED" if T_ref is None else f"{T_ref:.6f} s ({100 * row['rel_diff']:+.4f}%)"
            print(f"{label:8s} {case:12s} ours {ours:.6f} s  toppra {ref_text}", flush=True)

    def summary(selected):
        diffs = [abs(r["rel_diff"]) for r in selected if r["rel_diff"] is not None]
        failed = sum(r["rel_diff"] is None for r in selected)
        return {
            "runs": len(selected),
            "toppra_failed": failed,
            "max_abs_rel_diff": max(diffs) if diffs else None,
            "mean_abs_rel_diff": float(np.mean(diffs)) if diffs else None,
            "within_tolerance": sum(d <= TOLERANCE for d in diffs),
            "max_spline_diff": max(r["spline_max_diff"] for r in selected),
            "max_sd_abs_diff": max((r["sd_max_abs_diff"] for r in selected
                                    if r["sd_max_abs_diff"] is not None), default=None),
        }

    nominal = [r for r in rows if r["index"] >= 0 and r["case"] == "nominal"]
    payload = [r for r in rows if r["index"] >= 0 and r["case"] == "payload_4kg"]
    demo = [r for r in rows if r["index"] < 0]
    s_nom, s_pay, s_demo = summary(nominal), summary(payload), summary(demo)
    passed = s_nom["toppra_failed"] == 0 and s_nom["within_tolerance"] == s_nom["runs"] == 20

    def pct(x):
        return "n/a" if x is None else f"{100 * x:.2e}%"

    demo_text = []
    for r in demo:
        ref = "FAILED" if r["toppra_s"] is None else f"{r['toppra_s']:.4f} s ({pct(r['rel_diff'])})"
        demo_text.append(f"{r['case']} ours {r['ours_s']:.4f} s vs toppra {ref}")
    sd_diffs = [x for x in (s_nom["max_sd_abs_diff"], s_pay["max_sd_abs_diff"],
                            s_demo["max_sd_abs_diff"]) if x is not None]
    sd_text = f"{max(sd_diffs):.2e}" if sd_diffs else "n/a"
    lines = [
        f"M5 vs Python toppra {version} (scripts/m5_toppra_compare.py): same natural spline, "
        f"grid ({len(grid) - 1} intervals), limits and Interpolation discretisation; torque via "
        f"MuJoCo {mujoco.__version__} mj_inverse; seidel solver, ParametrizeConstAccel",
        f"{'PASS' if passed else 'FAIL'}  20 reference paths, no payload: duration within 2% on "
        f"{s_nom['within_tolerance']}/20; max |ours/toppra - 1| = {pct(s_nom['max_abs_rel_diff'])}"
        f", mean {pct(s_nom['mean_abs_rel_diff'])}",
        f"info  same paths, 4 kg payload: within 2% on {s_pay['within_tolerance']}/"
        f"{s_pay['runs']}; max {pct(s_pay['max_abs_rel_diff'])}, mean "
        f"{pct(s_pay['mean_abs_rel_diff'])}; toppra failed on {s_pay['toppra_failed']}",
        "info  payload demonstration path: " + ", ".join(demo_text),
        f"info  spline: max |ours - scipy| over q, q', q'' at 11 points per path = "
        f"{max(s_nom['max_spline_diff'], s_demo['max_spline_diff']):.1e}; max |sd_ours - "
        f"sd_toppra| on the grid = {sd_text} 1/s",
    ]
    text = "\n".join(lines) + "\n"
    result = {
        "generated_by": "scripts/m5_toppra_compare.py",
        "toppra_version": version,
        "mujoco_version": mujoco.__version__,
        "tolerance": TOLERANCE,
        "grid_intervals": len(grid) - 1,
        "nominal": s_nom, "payload": s_pay, "demo": s_demo,
        "pass": passed,
        "runs": rows,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "m5_toppra_comparison.json").write_text(json.dumps(result, indent=1) + "\n")
    (out_dir / "m5_toppra_comparison.txt").write_text(text)
    print(text, end="")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
