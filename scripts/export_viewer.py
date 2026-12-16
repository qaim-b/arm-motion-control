#!/usr/bin/env python3
"""Convert a recorded run (compiled MJB model + qpos log) into the browser viewer's bundle.

The viewer does no robot maths. MuJoCo does the forward kinematics here, once, and the bundle
stores what the browser draws: the scene's geoms and meshes, the world pose of every moving body
per frame, the tool point, and time series for the plots. The format is versioned and documented
in viewer/FORMAT.md; this script is its reference writer.

Inputs
  --model   cell_seed<N>.mjb from apps/pick_place_run or apps/demo_view (hermetic: meshes and
            seeded items embedded)
  --log     CSV "time,qpos_0,...,qpos_{nq-1}" from the same run (1 kHz: pick_place_run logs every
            step; demo_view needs --fps 1000)
  optional, each validated when given (schemas in viewer/FORMAT.md, "Producer inputs"):
  --scenario  scenario_seed<N>.json (item masses and sizes)
  --signals   CSV "time,<group>_<joint>,..." with more time series, e.g. tau_0..tau_5
  --extras    JSON with limits, events, annotations, targets, planner tree and planned path

Run inside the dev container, e.g. (the deployed seed-0 bundle; exact command in viewer/FORMAT.md):

  /ws/build/arm-motion-control/release/apps/pick_place_run --seed 0 \\
      --out /ws/build/arm-motion-control/run
  R=/ws/build/arm-motion-control/run
  python3 scripts/export_viewer.py --model $R/cell_seed0.mjb --log $R/run_seed0.csv \\
      --scenario $R/scenario_seed0.json --signals $R/computed_torque_seed0.csv \\
      --extras $R/extras_seed0.json --frame-rate 25 --channel-rate 40 \\
      --id seed0 --out viewer/public/data --manifest viewer/public/data/manifest.json
"""

from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import json
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

FORMAT = "amc-viewer-bundle"
FORMAT_VERSION = 1
MANIFEST_FORMAT = "amc-viewer-manifest"
EXPORTER_VERSION = "1.0.0"

GEOM_TYPES = {
    int(mujoco.mjtGeom.mjGEOM_PLANE): "plane",
    int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
    int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
    int(mujoco.mjtGeom.mjGEOM_ELLIPSOID): "ellipsoid",
    int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
    int(mujoco.mjtGeom.mjGEOM_BOX): "box",
    int(mujoco.mjtGeom.mjGEOM_MESH): "mesh",
}
DEFAULT_GEOM_RGBA = np.array([0.5, 0.5, 0.5, 1.0], dtype=np.float32)

# Labels and units for channel groups the viewer knows by id. Other groups are allowed; they
# need "label" and "unit" in extras.channels.
KNOWN_CHANNELS: dict[str, dict[str, str]] = {
    "q": {"label": "Joint position", "unit": "rad", "quantity": "position"},
    "qd": {"label": "Joint velocity", "unit": "rad/s", "quantity": "velocity"},
    "qdd": {"label": "Joint acceleration", "unit": "rad/s²", "quantity": "acceleration"},
    "tau": {"label": "Joint torque", "unit": "N·m", "quantity": "torque"},
    "tau_ff": {"label": "Feed-forward torque", "unit": "N·m", "quantity": "torque"},
    "e": {"label": "Tracking error", "unit": "rad", "quantity": "error"},
}
EVENT_KINDS = {"grasp", "release", "stop", "contact", "fault", "note", "phase"}
TARGET_KINDS = {"pick", "place", "via"}


class ExportError(Exception):
    """A bad input. The message says which file and field."""


# --------------------------------------------------------------------------------------------
# Binary buffers
# --------------------------------------------------------------------------------------------

DTYPES = {"f32": np.float32, "f64": np.float64, "u16": np.uint16, "i16": np.int16,
          "u32": np.uint32, "i8": np.int8, "u8": np.uint8}


@dataclass
class Buffer:
    """One gzip file of little-endian arrays; each array is addressed by a view."""

    uri: str
    chunks: list[bytes] = field(default_factory=list)
    size: int = 0

    def add(self, array: np.ndarray, kind: str, components: int = 1) -> dict[str, Any]:
        a = np.ascontiguousarray(array, dtype=np.dtype(DTYPES[kind]).newbyteorder("<"))
        if a.size % components:
            raise ValueError("array size is not a multiple of components")
        offset = self.size
        raw = a.tobytes()
        pad = (-len(raw)) % 4  # every view starts 4-byte aligned
        self.chunks.append(raw + b"\0" * pad)
        self.size += len(raw) + pad
        return {"buffer": self.uri, "offset": offset, "count": int(a.size // components),
                "type": kind, "components": components}

    def write(self, out_dir: Path) -> dict[str, Any]:
        raw = b"".join(self.chunks)
        packed = gzip.compress(raw, compresslevel=9, mtime=0)  # mtime=0: reproducible bytes
        (out_dir / self.uri).write_bytes(packed)
        return {"uri": self.uri, "byteLength": len(raw), "encoding": "gzip",
                "gzipLength": len(packed), "sha256": hashlib.sha256(raw).hexdigest()}


# --------------------------------------------------------------------------------------------
# Inputs
# --------------------------------------------------------------------------------------------


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_qpos_log(path: Path, nq: int) -> tuple[np.ndarray, np.ndarray]:
    with path.open(newline="") as f:
        header = next(csv.reader(f))
    expected = ["time"] + [f"qpos_{i}" for i in range(nq)]
    if header != expected:
        raise ExportError(f"{path}: header must be 'time,qpos_0..qpos_{nq - 1}' for this model "
                          f"(nq={nq}); got {len(header)} columns starting {header[:3]}")
    rows = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if rows.shape[0] < 2:
        raise ExportError(f"{path}: needs at least 2 rows, has {rows.shape[0]}")
    if not np.all(np.isfinite(rows)):
        raise ExportError(f"{path}: contains non-finite values")
    t = rows[:, 0]
    if np.any(np.diff(t) <= 0):
        raise ExportError(f"{path}: time must be strictly increasing")
    return t, rows[:, 1:]


def load_signals(path: Path, t_log: np.ndarray) -> tuple[np.ndarray, dict[str, np.ndarray]]:
    """CSV 'time,<group>_<j>,...' -> (time, {group: (T x J)})."""
    with path.open(newline="") as f:
        header = next(csv.reader(f))
    if not header or header[0] != "time":
        raise ExportError(f"{path}: first column must be 'time'")
    rows = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if rows.shape[1] != len(header):
        raise ExportError(f"{path}: {rows.shape[1]} values per row, header has {len(header)}")
    if not np.all(np.isfinite(rows)):
        raise ExportError(f"{path}: contains non-finite values")
    t = rows[:, 0]
    if np.any(np.diff(t) <= 0):
        raise ExportError(f"{path}: time must be strictly increasing")
    if t[0] < t_log[0] - 1e-9 or t[-1] > t_log[-1] + 1e-9:
        raise ExportError(f"{path}: time span [{t[0]}, {t[-1]}] is outside the log's "
                          f"[{t_log[0]}, {t_log[-1]}]")
    groups: dict[str, dict[int, int]] = {}
    for col, name in enumerate(header[1:], start=1):
        m = re.fullmatch(r"([a-z][a-z0-9_]*?)_(\d+)", name)
        if not m:
            raise ExportError(f"{path}: column '{name}' is not '<group>_<joint index>'")
        groups.setdefault(m.group(1), {})[int(m.group(2))] = col
    out = {}
    for g, cols in groups.items():
        if sorted(cols) != list(range(len(cols))):
            raise ExportError(f"{path}: group '{g}' must have columns {g}_0..{g}_{len(cols) - 1}")
        out[g] = rows[:, [cols[j] for j in range(len(cols))]]
    return t, out


# --------------------------------------------------------------------------------------------
# Model structure
# --------------------------------------------------------------------------------------------


def label_of(name: str) -> str:
    """'shoulder_pan_joint' -> 'Shoulder pan', 'rice_bag_03' -> 'Rice bag 03'."""
    s = re.sub(r"_(joint|link)$", "", name).replace("_", " ").strip()
    return s[:1].upper() + s[1:] if s else name


@dataclass
class Structure:
    robot_root: int
    roles: list[str]          # per body: world | robot | item | fixture
    joints: list[int]         # robot joint ids (hinge/slide), in qpos order
    tool_site: int            # -1 if none


def analyse_structure(m: mujoco.MjModel, tool_site: str) -> Structure:
    # The robot is the root subtree that holds the actuated joints.
    roots = set()
    for u in range(m.nu):
        if m.actuator_trntype[u] == mujoco.mjtTrn.mjTRN_JOINT:
            roots.add(int(m.body_rootid[m.jnt_bodyid[m.actuator_trnid[u, 0]]]))
    if len(roots) != 1:
        raise ExportError(f"expected the actuated joints in one robot subtree, found {len(roots)}")
    robot_root = roots.pop()
    roles = []
    for b in range(m.nbody):
        if b == 0:
            roles.append("world")
        elif m.body_rootid[b] == robot_root:
            roles.append("robot")
        elif m.body_jntnum[b] == 1 and m.jnt_type[m.body_jntadr[b]] == mujoco.mjtJoint.mjJNT_FREE:
            roles.append("item")
        else:
            roles.append("fixture")
    joints = [j for j in range(m.njnt)
              if m.body_rootid[m.jnt_bodyid[j]] == robot_root
              and int(m.jnt_type[j]) in (int(mujoco.mjtJoint.mjJNT_HINGE),
                                         int(mujoco.mjtJoint.mjJNT_SLIDE))]
    joints.sort(key=lambda j: m.jnt_qposadr[j])
    site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, tool_site) if tool_site else -1
    return Structure(robot_root, roles, joints, int(site))


def geom_rgba(m: mujoco.MjModel, g: int) -> np.ndarray:
    """MuJoCo's rule: a material's colour applies unless the geom sets its own rgba."""
    rgba = np.array(m.geom_rgba[g], dtype=np.float32)
    mat = m.geom_matid[g]
    if mat >= 0 and np.allclose(rgba, DEFAULT_GEOM_RGBA):
        rgba = np.array(m.mat_rgba[mat], dtype=np.float32)
    return rgba


def geom_class(m: mujoco.MjModel, g: int) -> str:
    """visual: never collides; collision: collides but hidden in MuJoCo's default view
    (group >= 3); both: collides and is drawn."""
    collides = m.geom_contype[g] != 0 or m.geom_conaffinity[g] != 0
    if not collides:
        return "visual"
    return "collision" if m.geom_group[g] >= 3 else "both"


# --------------------------------------------------------------------------------------------
# Meshes: weld, smooth normals with a crease angle, quantise
# --------------------------------------------------------------------------------------------


def smooth_mesh(vert: np.ndarray, face: np.ndarray, crease_deg: float,
                weld_tol: float = 1e-6) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Welds coincident vertices, drops degenerate faces, and gives every face corner the
    area-weighted mean normal of the faces around that vertex whose normal is within
    `crease_deg` of its own face's (so hard CAD edges stay hard). Returns (positions,
    normals, faces) with vertices shared where position and normal agree."""
    key = np.round(vert.astype(np.float64) / weld_tol).astype(np.int64)
    _, first, pid_of_vert = np.unique(key, axis=0, return_index=True, return_inverse=True)
    pid_of_vert = pid_of_vert.reshape(-1)
    pos = vert[first].astype(np.float64)
    f = pid_of_vert[face]
    good = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = f[good]
    e1 = pos[f[:, 1]] - pos[f[:, 0]]
    e2 = pos[f[:, 2]] - pos[f[:, 0]]
    cr = np.cross(e1, e2)
    area2 = np.linalg.norm(cr, axis=1)
    keep = area2 > 1e-14
    f, cr, area2 = f[keep], cr[keep], area2[keep]
    fn = cr / area2[:, None]

    nf = f.shape[0]
    corner_p = f.reshape(-1)
    corner_f = np.repeat(np.arange(nf), 3)
    order = np.argsort(corner_p, kind="stable")
    sp = corner_p[order]
    starts = np.flatnonzero(np.r_[True, sp[1:] != sp[:-1]])
    sizes = np.diff(np.r_[starts, sp.size])
    gsize = np.repeat(sizes, sizes)           # group size of each sorted corner
    gstart = np.repeat(starts, sizes)
    a = np.repeat(np.arange(sp.size), gsize)  # every (corner, partner) pair in its group
    pair_base = np.repeat(np.cumsum(gsize) - gsize, gsize)
    b = np.repeat(gstart, gsize) + (np.arange(a.size) - pair_base)
    fa = corner_f[order[a]]
    fb = corner_f[order[b]]
    cos_c = math.cos(math.radians(crease_deg))
    w = ((fn[fa] * fn[fb]).sum(1) >= cos_c) * area2[fb]
    acc = np.stack([np.bincount(order[a], weights=w * fn[fb, k], minlength=sp.size)
                    for k in range(3)], axis=1)
    cn = acc / np.linalg.norm(acc, axis=1, keepdims=True)

    # Share a vertex between corners with the same position and (nearly) the same normal.
    ck = np.concatenate([corner_p[:, None], np.round(cn * 2047).astype(np.int64)], axis=1)
    _, vfirst, vinv = np.unique(ck, axis=0, return_index=True, return_inverse=True)
    out_pos = pos[corner_p[vfirst]]
    out_nrm = cn[vfirst]
    out_face = vinv.reshape(-1).reshape(nf, 3)
    return out_pos, out_nrm, out_face


def oct_encode(n: np.ndarray) -> np.ndarray:
    """Unit normals -> octahedral (x, y) in [-1, 1], as int16 snorm."""
    n = n / np.abs(n).sum(1, keepdims=True)
    x, y, z = n[:, 0].copy(), n[:, 1].copy(), n[:, 2]
    neg = z < 0
    xs, ys = x[neg], y[neg]
    x[neg] = (1 - np.abs(ys)) * np.where(xs >= 0, 1, -1)
    y[neg] = (1 - np.abs(xs)) * np.where(ys >= 0, 1, -1)
    return np.round(np.stack([x, y], 1) * 32767).astype(np.int16)


def oct_decode(e: np.ndarray) -> np.ndarray:
    x = e[:, 0].astype(np.float64) / 32767
    y = e[:, 1].astype(np.float64) / 32767
    z = 1 - np.abs(x) - np.abs(y)
    t = np.clip(-z, 0, None)
    x = x - np.where(x >= 0, t, -t)
    y = y - np.where(y >= 0, t, -t)
    n = np.stack([x, y, z], 1)
    return n / np.linalg.norm(n, axis=1, keepdims=True)


def quantise_positions(p: np.ndarray) -> tuple[np.ndarray, list[float], list[float]]:
    lo = p.min(0)
    hi = p.max(0)
    ext = np.where(hi - lo > 0, hi - lo, 1.0)
    q = np.round((p - lo) / ext * 65535).astype(np.uint16)
    return q, lo.tolist(), (lo + ext).tolist()


def dequantise_positions(q: np.ndarray, lo, hi) -> np.ndarray:
    lo = np.asarray(lo)
    hi = np.asarray(hi)
    return lo + q.astype(np.float64) / 65535 * (hi - lo)


# --------------------------------------------------------------------------------------------
# Export
# --------------------------------------------------------------------------------------------


def pose7(pos: np.ndarray, quat: np.ndarray) -> list[float]:
    return [float(v) for v in list(pos) + list(quat)]


def nearest_rows(t: np.ndarray, rate: float) -> np.ndarray:
    """Log rows nearest to a uniform grid at `rate` Hz. Every frame is a real logged state;
    no interpolation happens here."""
    grid = np.arange(t[0], t[-1] + 0.5 / rate, 1.0 / rate)
    idx = np.clip(np.searchsorted(t, grid), 1, t.size - 1)
    left = t[idx - 1]
    right = t[idx]
    idx = np.where(grid - left <= right - grid, idx - 1, idx)
    idx = np.unique(np.r_[idx, t.size - 1])
    return idx


def stride_rows(t: np.ndarray, rate: float) -> np.ndarray:
    """Rows for a channel at about `rate` Hz: every k-th row of the log (no averaging)."""
    dt = float(np.median(np.diff(t)))
    k = max(1, int(round(1.0 / (rate * dt))))
    idx = np.arange(0, t.size, k)
    if idx[-1] != t.size - 1:
        idx = np.r_[idx, t.size - 1]
    return idx


def central_difference(t: np.ndarray, q: np.ndarray) -> np.ndarray:
    qd = np.empty_like(q)
    qd[1:-1] = (q[2:] - q[:-2]) / (t[2:] - t[:-2])[:, None]
    qd[0] = (q[1] - q[0]) / (t[1] - t[0])
    qd[-1] = (q[-1] - q[-2]) / (t[-1] - t[-2])
    return qd


def joint_limits(m: mujoco.MjModel, joints: list[int]) -> dict[str, Any] | None:
    if not all(m.jnt_limited[j] for j in joints):
        return None
    return {"lower": [float(m.jnt_range[j, 0]) for j in joints],
            "upper": [float(m.jnt_range[j, 1]) for j in joints],
            "source": "model: jnt_range"}


def torque_limits(m: mujoco.MjModel, joints: list[int]) -> dict[str, Any] | None:
    lower, upper = [], []
    for j in joints:
        found = None
        for u in range(m.nu):
            if m.actuator_trntype[u] != mujoco.mjtTrn.mjTRN_JOINT or m.actuator_trnid[u, 0] != j:
                continue
            gear = float(m.actuator_gear[u, 0])
            if m.actuator_forcelimited[u]:
                lo, hi = m.actuator_forcerange[u]
            elif m.actuator_ctrllimited[u]:
                lo, hi = m.actuator_ctrlrange[u] * gear
            else:
                continue
            found = (float(min(lo, hi)), float(max(lo, hi)))
        if found is None:
            return None
        lower.append(found[0])
        upper.append(found[1])
    return {"lower": lower, "upper": upper,
            "source": "model: actuator forcerange, else ctrlrange x gear"}


def peaks(t: np.ndarray, x: np.ndarray) -> dict[str, list[float]]:
    i = np.argmax(np.abs(x), axis=0)
    return {"absMax": [float(abs(x[i[j], j])) for j in range(x.shape[1])],
            "tAbsMax": [float(t[i[j]]) for j in range(x.shape[1])]}


def require(cond: bool, where: str, msg: str) -> None:
    if not cond:
        raise ExportError(f"{where}: {msg}")


def finite_list(v: Any, n: int | None, where: str) -> list[float]:
    require(isinstance(v, list) and all(isinstance(x, (int, float)) for x in v), where,
            "must be a list of numbers")
    require(n is None or len(v) == n, where, f"must have {n} numbers, has {len(v)}")
    require(all(math.isfinite(x) for x in v), where, "must be finite")
    return [float(x) for x in v]


def tool_points(m: mujoco.MjModel, d: mujoco.MjData, qpos0: np.ndarray, joints: list[int],
                site: int, qs: np.ndarray) -> np.ndarray:
    """TCP world position for each robot configuration in qs (others held at qpos0)."""
    out = np.empty((qs.shape[0], 3))
    adr = [m.jnt_qposadr[j] for j in joints]
    for i, q in enumerate(qs):
        d.qpos[:] = qpos0
        d.qpos[adr] = q
        mujoco.mj_kinematics(m, d)
        out[i] = d.site_xpos[site]
    return out


def densify(qa: np.ndarray, qb: np.ndarray, max_step: float) -> np.ndarray:
    n = max(1, int(math.ceil(np.max(np.abs(qb - qa)) / max_step)))
    s = np.linspace(0.0, 1.0, n + 1)[:, None]
    return qa + s * (qb - qa)


def export(args: argparse.Namespace) -> dict[str, Any]:
    model_path: Path = args.model
    m = mujoco.MjModel.from_binary_path(str(model_path)) if model_path.suffix == ".mjb" \
        else mujoco.MjModel.from_xml_path(str(model_path))
    d = mujoco.MjData(m)
    t_log, qpos_log = load_qpos_log(args.log, m.nq)
    st = analyse_structure(m, args.tool_site)
    nj = len(st.joints)
    jadr = [int(m.jnt_qposadr[j]) for j in st.joints]

    out_dir: Path = args.out / args.id
    out_dir.mkdir(parents=True, exist_ok=True)
    scene_buf = Buffer("scene.bin.gz")
    frames_buf = Buffer("frames.bin.gz")
    chan_buf = Buffer("channels.bin.gz")
    over_buf = Buffer("overlays.bin.gz")

    # ---- frames: FK at log rows nearest a uniform grid --------------------------------------
    rows = nearest_rows(t_log, args.frame_rate)
    F = rows.size
    xpos = np.empty((F, m.nbody, 3))
    xquat = np.empty((F, m.nbody, 4))
    tool = np.empty((F, 3)) if st.tool_site >= 0 else None
    for k, r in enumerate(rows):
        d.qpos[:] = qpos_log[r]
        mujoco.mj_kinematics(m, d)
        xpos[k] = d.xpos
        xquat[k] = d.xquat
        if tool is not None:
            tool[k] = d.site_xpos[st.tool_site]
    # Continuous quaternion signs (q and -q are the same rotation) so the viewer can slerp.
    for k in range(1, F):
        flip = (xquat[k] * xquat[k - 1]).sum(1) < 0
        xquat[k, flip] *= -1
    span = np.maximum(np.ptp(xpos, axis=0).max(1), np.ptp(xquat, axis=0).max(1))
    moving = [b for b in range(1, m.nbody) if span[b] > 0.0]

    # ---- scene -------------------------------------------------------------------------------
    bodies = []
    for b in range(m.nbody):
        bodies.append({
            "name": m.body(b).name or ("world" if b == 0 else f"body_{b}"),
            "label": label_of(m.body(b).name) if m.body(b).name else "",
            "role": st.roles[b],
            "parent": int(m.body_parentid[b]),
            "pose": pose7(xpos[0, b], xquat[0, b]),
            "track": moving.index(b) if b in moving else -1,
        })

    item_meta: dict[str, dict[str, Any]] = {}
    if args.scenario:
        sc = json.loads(args.scenario.read_text())
        entries = sc.get("items", sc.get("boxes"))
        require(isinstance(entries, list), str(args.scenario), "needs an 'items' or 'boxes' list")
        for i, e in enumerate(entries):
            where = f"{args.scenario}: items[{i}]"
            require(isinstance(e, dict) and isinstance(e.get("name"), str), where, "needs 'name'")
            b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, e["name"])
            require(b >= 0 and st.roles[b] == "item", where, f"'{e['name']}' is not an item body")
            meta: dict[str, Any] = {}
            if "mass_kg" in e:
                meta["mass_kg"] = finite_list([e["mass_kg"]], 1, where + ".mass_kg")[0]
            if "size_m" in e:
                meta["size_m"] = finite_list(e["size_m"], 3, where + ".size_m")
            item_meta[e["name"]] = meta
    for b, body in enumerate(bodies):
        if body["role"] == "item":
            body["item"] = {"mass_kg": float(m.body_subtreemass[b]),
                            "mass_source": "model: body mass"}
            body["item"].update(item_meta.get(body["name"], {}))
            if "mass_kg" in item_meta.get(body["name"], {}):
                body["item"]["mass_source"] = "scenario file"

    meshes = []
    mesh_index: dict[int, int] = {}
    tri_total = 0
    for g in range(m.ngeom):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            mid = int(m.geom_dataid[g])
            if mid in mesh_index:
                continue
            va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
            pos, nrm, face = smooth_mesh(m.mesh_vert[va:va + vn], m.mesh_face[fa:fa + fn],
                                         args.crease_deg)
            qpos_, lo, hi = quantise_positions(pos)
            idx_kind = "u16" if pos.shape[0] <= 65535 else "u32"
            meshes.append({
                "name": m.mesh(mid).name,
                "vertexCount": int(pos.shape[0]),
                "triangleCount": int(face.shape[0]),
                "positions": scene_buf.add(qpos_, "u16", 3) | {"min": lo, "max": hi,
                                                              "encoding": "unorm16-bounds"},
                "normals": scene_buf.add(oct_encode(nrm), "i16", 2) | {"encoding": "oct-snorm16"},
                "indices": scene_buf.add(face.reshape(-1), idx_kind, 1),
            })
            tri_total += int(face.shape[0])
            mesh_index[mid] = len(meshes) - 1

    geoms = []
    ground = None
    for g in range(m.ngeom):
        typ = GEOM_TYPES.get(int(m.geom_type[g]))
        if typ is None:
            print(f"note: geom {g} has unsupported type {m.geom_type[g]}; skipped",
                  file=sys.stderr)
            continue
        if typ == "plane":
            # The viewer draws its own ground; keep the plane's height so it sits right.
            if m.geom_bodyid[g] == 0 and ground is None:
                ground ={"z": float(m.geom_pos[g, 2]), "geom": m.geom(g).name}
            continue
        mat = int(m.geom_matid[g])
        entry = {
            "name": m.geom(g).name,
            "type": typ,
            "body": int(m.geom_bodyid[g]),
            "pos": [float(v) for v in m.geom_pos[g]],
            "quat": [float(v) for v in m.geom_quat[g]],
            "size": [float(v) for v in m.geom_size[g]],
            "rgba": [round(float(v), 4) for v in geom_rgba(m, g)],
            "class": geom_class(m, g),
            "group": int(m.geom_group[g]),
            "specular": round(float(m.mat_specular[mat]), 3) if mat >= 0 else 0.5,
            "shininess": round(float(m.mat_shininess[mat]), 3) if mat >= 0 else 0.5,
        }
        if typ == "mesh":
            entry["mesh"] = mesh_index[int(m.geom_dataid[g])]
        geoms.append(entry)

    # Scene bounds swept over the run (camera framing): world AABB of every drawn geom, from
    # MuJoCo's local geom_aabb (centre, half size) rotated into the world, on every 10th frame.
    lo_b = np.full(3, np.inf)
    hi_b = np.full(3, -np.inf)
    for k in sorted(set(range(0, F, 10)) | {F - 1}):
        d.qpos[:] = qpos_log[rows[k]]
        mujoco.mj_kinematics(m, d)
        for g in range(m.ngeom):
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE or geom_class(m, g) == "collision":
                continue
            rot = d.geom_xmat[g].reshape(3, 3)
            c = d.geom_xpos[g] + rot @ m.geom_aabb[g, :3]
            h = np.abs(rot) @ m.geom_aabb[g, 3:]
            lo_b = np.minimum(lo_b, c - h)
            hi_b = np.maximum(hi_b, c + h)
    bounds = {"min": [round(float(v), 5) for v in lo_b], "max": [round(float(v), 5) for v in hi_b]}

    joints = [{"name": m.joint(j).name, "label": label_of(m.joint(j).name),
               "type": "hinge" if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE else "slide"}
              for j in st.joints]

    # ---- channels ------------------------------------------------------------------------
    extras: dict[str, Any] = json.loads(args.extras.read_text()) if args.extras else {}
    require(isinstance(extras, dict), str(args.extras), "must be a JSON object")
    known_keys = {"limits", "channels", "events", "annotations", "targets", "tree", "path",
                  "notes"}
    unknown = set(extras) - known_keys
    require(not unknown, str(args.extras), f"unknown keys {sorted(unknown)}")
    ex_where = str(args.extras)

    q_full = qpos_log[:, jadr]
    dt_log = float(np.median(np.diff(t_log)))
    log_rate = 1.0 / dt_log
    series: dict[str, tuple[np.ndarray, np.ndarray, str]] = {
        "q": (t_log, q_full, f"logged qpos ({log_rate:.0f} Hz)"),
        "qd": (t_log, central_difference(t_log, q_full),
               f"central difference of logged qpos ({log_rate:.0f} Hz)"),
    }
    if args.signals:
        ts, groups = load_signals(args.signals, t_log)
        for gname, x in groups.items():
            require(x.shape[1] == nj, str(args.signals),
                    f"group '{gname}' has {x.shape[1]} joints, the robot has {nj}")
            series[gname] = (ts, x, f"{args.signals.name} ({1.0 / np.median(np.diff(ts)):.0f} Hz)")

    limits: dict[str, Any] = {"q": joint_limits(m, st.joints)}
    if "tau" in series:
        limits["tau"] = torque_limits(m, st.joints)
    for gname, lim in extras.get("limits", {}).items():
        where = f"{ex_where}: limits.{gname}"
        require(isinstance(lim, dict), where, "must be an object")
        lo = finite_list(lim.get("lower"), nj, where + ".lower")
        hi = finite_list(lim.get("upper"), nj, where + ".upper")
        require(all(a < b for a, b in zip(lo, hi)), where, "lower must be below upper")
        require(isinstance(lim.get("source"), str), where, "needs a 'source' string")
        limits[gname] = {"lower": lo, "upper": hi, "source": lim["source"]}

    channel_meta = extras.get("channels", {})
    channels = []
    for gname, (ts, x, source) in series.items():
        meta = dict(KNOWN_CHANNELS.get(gname, {}))
        meta.update(channel_meta.get(gname, {}))
        require("label" in meta and "unit" in meta, f"{ex_where}: channels.{gname}",
                "unknown channel group needs 'label' and 'unit'")
        idx = stride_rows(ts, args.channel_rate)
        channels.append({
            "id": gname,
            "label": meta["label"],
            "unit": meta["unit"],
            "quantity": meta.get("quantity", gname),
            "source": source,
            "rateHz": round(float(1.0 / np.median(np.diff(ts[idx]))), 3),
            "time": chan_buf.add(ts[idx], "f32", 1),
            "values": chan_buf.add(x[idx], "f32", nj),
            "limits": limits.get(gname),
            "peaks": peaks(ts, x),
        })

    # ---- events, annotations, targets -----------------------------------------------------
    events = []
    for i, e in enumerate(extras.get("events", [])):
        where = f"{ex_where}: events[{i}]"
        require(isinstance(e, dict), where, "must be an object")
        t = finite_list([e.get("t")], 1, where + ".t")[0]
        require(t_log[0] - 1e-9 <= t <= t_log[-1] + 1e-9, where, f"t={t} is outside the run")
        require(e.get("kind") in EVENT_KINDS, where, f"kind must be one of {sorted(EVENT_KINDS)}")
        ev = {"t": t, "kind": e["kind"], "label": str(e.get("label", ""))}
        if "item" in e:
            b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, str(e["item"]))
            require(b >= 0 and st.roles[b] == "item", where, f"unknown item '{e['item']}'")
            ev["item"] = e["item"]
        if "t_end" in e:
            te = finite_list([e["t_end"]], 1, where + ".t_end")[0]
            require(t <= te <= t_log[-1] + 1e-9, where, "t_end must be in [t, end of run]")
            ev["t_end"] = te
        events.append(ev)
    events.sort(key=lambda e: e["t"])

    annotations = []
    for i, a in enumerate(extras.get("annotations", [])):
        where = f"{ex_where}: annotations[{i}]"
        require(isinstance(a, dict) and isinstance(a.get("label"), str), where, "needs 'label'")
        ann = {"label": a["label"], "value": finite_list([a.get("value")], 1, where)[0],
               "unit": str(a.get("unit", ""))}
        if "reference" in a:
            ref = a["reference"]
            require(isinstance(ref, dict) and isinstance(ref.get("label"), str), where,
                    "reference needs 'label' and 'value'")
            ann["reference"] = {"label": ref["label"],
                                "value": finite_list([ref.get("value")], 1, where)[0]}
        if "t" in a:
            ann["t"] = finite_list([a["t"]], 1, where + ".t")[0]
        annotations.append(ann)

    targets = []
    for i, tg in enumerate(extras.get("targets", [])):
        where = f"{ex_where}: targets[{i}]"
        require(isinstance(tg, dict), where, "must be an object")
        require(tg.get("kind") in TARGET_KINDS, where, f"kind must be one of {sorted(TARGET_KINDS)}")
        p = finite_list(tg.get("pose"), 7, where + ".pose")
        require(abs(np.linalg.norm(p[3:]) - 1) < 1e-3, where, "quaternion (w,x,y,z) must be unit")
        targets.append({"kind": tg["kind"], "label": str(tg.get("label", "")), "pose": p})

    # ---- overlays: planner tree and planned path (FK of joint-space data) -----------------
    overlays: dict[str, Any] = {}
    if "tree" in extras or "path" in extras:
        require(st.tool_site >= 0, ex_where, "tree/path need the tool site in the model")
    qpos0 = qpos_log[0].copy()
    if "tree" in extras:
        tr = extras["tree"]
        where = f"{ex_where}: tree"
        require(isinstance(tr, dict) and isinstance(tr.get("edges"), list), where,
                "needs 'edges': [[tree, qa..., qb...], ...]")
        segs, tree_ids = [], []
        for i, e in enumerate(tr["edges"]):
            v = finite_list(e, 1 + 2 * nj, f"{where}.edges[{i}]")
            q = densify(np.array(v[1:1 + nj]), np.array(v[1 + nj:]), args.tree_step)
            p = tool_points(m, d, qpos0, st.joints, st.tool_site, q)
            segs.append(np.stack([p[:-1], p[1:]], 1))
            tree_ids.append(np.full(p.shape[0] - 1, int(v[0]), dtype=np.uint8))
        seg_a = np.concatenate(segs) if segs else np.zeros((0, 2, 3))
        overlays["tree"] = {
            "segments": over_buf.add(seg_a.reshape(-1, 3), "f32", 3),
            "tree": over_buf.add(np.concatenate(tree_ids) if tree_ids else np.zeros(0), "u8", 1),
            "edgeCount": len(tr["edges"]),
            "source": str(tr.get("source", "")),
        }
    if "path" in extras:
        pa = extras["path"]
        where = f"{ex_where}: path"
        require(isinstance(pa, dict) and isinstance(pa.get("waypoints"), list)
                and len(pa["waypoints"]) >= 2, where, "needs 'waypoints': [[q...], ...] (>= 2)")
        wps = np.array([finite_list(w, nj, f"{where}.waypoints[{i}]")
                        for i, w in enumerate(pa["waypoints"])])
        dense = np.concatenate([densify(wps[i], wps[i + 1], args.tree_step)[:-1]
                                for i in range(len(wps) - 1)] + [wps[-1:]])
        overlays["path"] = {
            "points": over_buf.add(tool_points(m, d, qpos0, st.joints, st.tool_site, dense),
                                   "f32", 3),
            "waypoints": over_buf.add(tool_points(m, d, qpos0, st.joints, st.tool_site, wps),
                                      "f32", 3),
            "source": str(pa.get("source", "")),
        }

    # ---- frames buffer --------------------------------------------------------------------
    poses = np.concatenate([xpos[:, moving], xquat[:, moving]], axis=2)  # F x B x 7
    frames = {
        "count": int(F),
        "nominalRateHz": args.frame_rate,
        "time": frames_buf.add(t_log[rows], "f32", 1),
        "bodies": moving,
        "poses": frames_buf.add(poses.reshape(F, -1), "f32", 7 * len(moving)),
        "source": f"MuJoCo mj_kinematics on logged qpos, nearest log row to a "
                  f"{args.frame_rate:g} Hz grid",
    }
    if tool is not None:
        frames["tool"] = frames_buf.add(tool, "f32", 3)
        frames["toolSite"] = args.tool_site

    # ---- write --------------------------------------------------------------------------
    buffers = [scene_buf.write(out_dir), frames_buf.write(out_dir), chan_buf.write(out_dir)]
    if over_buf.size:
        buffers.append(over_buf.write(out_dir))
    else:
        (out_dir / over_buf.uri).unlink(missing_ok=True)

    bundle = {
        "format": FORMAT,
        "version": FORMAT_VERSION,
        "id": args.id,
        "title": args.title or args.id,
        "description": args.description or "",
        "units": {"length": "m", "time": "s", "angle": "rad"},
        "up": [0, 0, 1],
        "provenance": {
            "exporter": f"scripts/export_viewer.py {EXPORTER_VERSION}",
            "mujoco": mujoco.__version__,
            "producer": args.producer or "",
            "model": {"file": model_path.name, "sha256": sha256_file(model_path)},
            "log": {"file": args.log.name, "sha256": sha256_file(args.log),
                    "rows": int(t_log.size), "rateHz": round(log_rate, 3),
                    "duration": float(t_log[-1] - t_log[0])},
            "notes": [str(n) for n in extras.get("notes", [])],
        },
        "time": {"start": float(t_log[0]), "end": float(t_log[-1])},
        "buffers": buffers,
        "scene": {
            "bodies": bodies,
            "joints": joints,
            "geoms": geoms,
            "meshes": meshes,
            "ground": ground,
            "bounds": bounds,
        },
        "frames": frames,
        "channels": channels,
        "events": events,
        "annotations": annotations,
        "targets": targets,
        "overlays": overlays,
    }
    (out_dir / "bundle.json").write_text(json.dumps(bundle, indent=1, ensure_ascii=False) + "\n",
                                         encoding="utf-8")

    sizes = {b["uri"]: b["gzipLength"] for b in buffers}
    json_bytes = (out_dir / "bundle.json").read_bytes()
    sizes["bundle.json (gzip)"] = len(gzip.compress(json_bytes, mtime=0))
    total = sum(sizes.values())
    report = {
        "id": args.id, "frames": int(F), "moving_bodies": len(moving), "meshes": len(meshes),
        "triangles": tri_total, "channels": [c["id"] for c in channels],
        "duration_s": float(t_log[-1] - t_log[0]), "gzip_bytes": sizes, "gzip_total": total,
    }

    if args.manifest:
        update_manifest(args.manifest, args.out, bundle, total)
    return report


def update_manifest(path: Path, data_root: Path, bundle: dict[str, Any], gzip_total: int) -> None:
    man = {"format": MANIFEST_FORMAT, "version": FORMAT_VERSION, "scenarios": []}
    if path.exists():
        man = json.loads(path.read_text())
        require(man.get("format") == MANIFEST_FORMAT, str(path), "is not a viewer manifest")
    rel = (data_root / bundle["id"] / "bundle.json").resolve().relative_to(path.parent.resolve())
    entry = {"id": bundle["id"], "title": bundle["title"], "description": bundle["description"],
             "bundle": rel.as_posix(),
             "duration": bundle["time"]["end"] - bundle["time"]["start"],
             "gzipBytes": gzip_total}
    man["scenarios"] = [s for s in man["scenarios"] if s["id"] != bundle["id"]] + [entry]
    man["scenarios"].sort(key=lambda s: s["id"])
    path.write_text(json.dumps(man, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("--model", type=Path, required=True, help="compiled .mjb (or .xml)")
    p.add_argument("--log", type=Path, required=True, help="CSV time,qpos_0..qpos_{nq-1}")
    p.add_argument("--out", type=Path, required=True, help="data root; bundle goes in OUT/ID/")
    p.add_argument("--id", required=True, help="scenario id, e.g. seed0 ([a-z0-9-])")
    p.add_argument("--title", default="")
    p.add_argument("--description", default="")
    p.add_argument("--producer", default="", help="the command that made the log, for provenance")
    p.add_argument("--scenario", type=Path, help="scenario JSON with item masses and sizes")
    p.add_argument("--signals", type=Path, help="CSV time,<group>_<j>,... (e.g. tau_0..tau_5)")
    p.add_argument("--extras", type=Path, help="JSON: limits, events, annotations, targets, "
                                               "tree, path, notes")
    p.add_argument("--manifest", type=Path, help="manifest.json to add this scenario to")
    p.add_argument("--frame-rate", type=float, default=60.0, help="frames per second (60)")
    p.add_argument("--channel-rate", type=float, default=200.0, help="plot samples/s (200)")
    p.add_argument("--tool-site", default="tcp", help="site traced as the tool point ('' = none)")
    p.add_argument("--crease-deg", type=float, default=35.0, help="smoothing crease angle")
    p.add_argument("--tree-step", type=float, default=0.05,
                   help="max joint step (rad) when tracing tree/path edges through FK")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if not re.fullmatch(r"[a-z0-9][a-z0-9-]*", args.id):
        print("export_viewer: --id must match [a-z0-9][a-z0-9-]*", file=sys.stderr)
        return 2
    try:
        report = export(args)
    except ExportError as e:
        print(f"export_viewer: {e}", file=sys.stderr)
        return 1
    print(json.dumps(report, indent=1, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
