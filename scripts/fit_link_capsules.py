#!/usr/bin/env python3
"""Fit collision capsules to the UR5e visual meshes (M2).

For every robot body (base, the six links, the suction tool) this script collects the triangles of
its visual meshes (or the tool's cylinders), expressed in the MuJoCo body frame of the link that
carries it (the tool is rigidly attached to wrist_3_link, so it is expressed in that frame).
It then covers them with K capsules:

  * Triangles are split into K groups by planes perpendicular to one link-frame axis (x, y or z).
    A triangle goes to the group of its centroid, and all three of its vertices go with it, so
    every triangle ends up inside one capsule. A capsule is convex, so the whole triangle is
    then covered, not just its corners.
  * Each group gets the smallest-volume capsule along one link-frame axis that encloses its
    vertices:
      - the capsule axis passes through the centre of the minimum enclosing circle of the
        vertices projected onto the plane perpendicular to the axis (exact, Welzl-style
        randomised incremental algorithm on the 2D convex hull), which gives the smallest
        possible radius r0;
      - for a radius R >= r0, a vertex at axial coordinate t and distance rho from the axis is
        inside the capsule [t0, t1] x R iff t0 - h <= t <= t1 + h with h = sqrt(R^2 - rho^2),
        so t1 = max(t - h), t0 = min(t + h) (only the Pareto front of (t, rho) matters);
      - R is chosen on a 0.05 mm grid to minimise the volume pi R^2 L + 4/3 pi R^3.
  * The split axis, split positions and capsule axes are chosen by exhaustive search to minimise
    the total volume, on a subsample of the triangles; during the search each capsule axis is
    centred on the 2D bounding box (fast). The final capsules are then refitted exactly (minimum
    enclosing circle) on all vertices, so coverage is exact.
  * A pad of 0.1 mm is added to every radius (rounding of the printed numbers).

K per body is fixed in CAPSULES_PER_BODY below. The script prints the total volume for K = 1..3
so that choice can be checked.

Outputs:
  models/ur5e_capsules.json             the capsules (link frame, metres), human readable
  src/collision/ur5e_capsules.inc       the same numbers as a C++ initialiser list (generated)

Run inside the dev container from the repo root:
  python3 scripts/fit_link_capsules.py
tests/collision/test_robot_geometry.cpp re-checks the coverage claim from the mjModel meshes.
"""

import functools
import json
import random
import sys

import mujoco
import numpy as np

print = functools.partial(print, flush=True)  # noqa: A001

MODEL = "models/cell.xml"
OUT_JSON = "models/ur5e_capsules.json"
OUT_INC = "src/collision/ur5e_capsules.inc"
PAD = 1e-4  # m added to each radius
R_STEP = 5e-5  # m, radius search grid
SEARCH_SAMPLES = 4000
SPLIT_CANDIDATES = 20

# (MuJoCo body, robot link index the capsule moves with: -1 = fixed base, 0..5 = joint links,
#  body label used by the collision checker)
BODIES = [
    ("base", -1, "base"),
    ("shoulder_link", 0, "shoulder"),
    ("upper_arm_link", 1, "upper_arm"),
    ("forearm_link", 2, "forearm"),
    ("wrist_1_link", 3, "wrist_1"),
    ("wrist_2_link", 4, "wrist_2"),
    ("wrist_3_link", 5, "wrist_3"),
    ("suction_tool", 5, "tool"),
]
CAPSULES_PER_BODY = {
    "base": 1,
    "shoulder_link": 1,
    "upper_arm_link": 3,
    "forearm_link": 3,
    "wrist_1_link": 1,
    "wrist_2_link": 1,
    "wrist_3_link": 1,
    "suction_tool": 1,
}
LINK_BODY = {
    -1: "base",
    0: "shoulder_link",
    1: "upper_arm_link",
    2: "forearm_link",
    3: "wrist_1_link",
    4: "wrist_2_link",
    5: "wrist_3_link",
}


def quat_to_mat(q):
    out = np.zeros(9)
    mujoco.mju_quat2Mat(out, np.asarray(q, dtype=float))
    return out.reshape(3, 3)


def body_in_parent(m, b):
    T = np.eye(4)
    T[:3, :3] = quat_to_mat(m.body_quat[b])
    T[:3, 3] = m.body_pos[b]
    return T


def geom_in_body(m, g):
    T = np.eye(4)
    T[:3, :3] = quat_to_mat(m.geom_quat[g])
    T[:3, 3] = m.geom_pos[g]
    return T


def cylinder_triangles(radius, half_length, n=720):
    """Triangles of a cylinder surface (axis z, centred). Rim points are on the exact circle and
    the capsule fit is coaxial by symmetry, so covering the rim samples covers the rims."""
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.stack([radius * np.cos(ang), radius * np.sin(ang)], axis=1)
    top = np.hstack([ring, np.full((n, 1), half_length)])
    bot = np.hstack([ring, np.full((n, 1), -half_length)])
    verts = np.vstack([top, bot, [[0, 0, half_length], [0, 0, -half_length]]])
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [[i, j, n + i], [j, n + j, n + i], [2 * n, j, i], [2 * n + 1, n + i, n + j]]
    return verts, np.array(faces)


def collect_triangles(m, body_name):
    """All visual triangles of a body, in the frame of the link it moves with: (V, F)."""
    b = m.body(body_name).id
    # Frame: the body itself, except the tool, which is expressed in its parent (wrist_3_link).
    T_frame = np.eye(4)
    if body_name == "suction_tool":
        T_frame = body_in_parent(m, b)
    verts, faces = [], []
    offset = 0
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != b:
            continue
        gtype = m.geom_type[g]
        if gtype == mujoco.mjtGeom.mjGEOM_MESH:
            mid = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
        elif gtype == mujoco.mjtGeom.mjGEOM_CYLINDER and body_name == "suction_tool":
            v, f = cylinder_triangles(m.geom_size[g][0], m.geom_size[g][1])
        else:
            continue  # Menagerie's hand-made collision capsules: not used
        T = T_frame @ geom_in_body(m, g)
        verts.append(np.asarray(v, float) @ T[:3, :3].T + T[:3, 3])
        faces.append(np.asarray(f, int) + offset)
        offset += len(v)
    return np.vstack(verts), np.vstack(faces)


# ---------------------------------------------------------------- minimum enclosing circle
def convex_hull_2d(P):
    P = np.unique(np.round(P, 12), axis=0)
    if len(P) <= 2:
        return P
    order = np.lexsort((P[:, 1], P[:, 0]))
    P = P[order]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in P:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in P[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def circle_two(a, b):
    c = 0.5 * (a + b)
    return c, np.linalg.norm(a - c)


def circle_three(a, b, c):
    d = 2 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]))
    if abs(d) < 1e-18:
        # Collinear: the circle on the two farthest points.
        pairs = [(a, b), (a, c), (b, c)]
        return max((circle_two(p, q) for p, q in pairs), key=lambda cr: cr[1])
    ux = ((a @ a) * (b[1] - c[1]) + (b @ b) * (c[1] - a[1]) + (c @ c) * (a[1] - b[1])) / d
    uy = ((a @ a) * (c[0] - b[0]) + (b @ b) * (a[0] - c[0]) + (c @ c) * (b[0] - a[0])) / d
    center = np.array([ux, uy])
    return center, np.linalg.norm(a - center)


def min_enclosing_circle(P2):
    H = list(convex_hull_2d(P2))
    random.Random(0).shuffle(H)
    eps = 1e-12
    c, r = H[0], 0.0
    for i in range(1, len(H)):
        if np.linalg.norm(H[i] - c) > r + eps:
            c, r = H[i], 0.0
            for j in range(i):
                if np.linalg.norm(H[j] - c) > r + eps:
                    c, r = circle_two(H[i], H[j])
                    for k in range(j):
                        if np.linalg.norm(H[k] - c) > r + eps:
                            c, r = circle_three(H[i], H[j], H[k])
    return np.asarray(c), r


# ---------------------------------------------------------------- one capsule
AXES = np.eye(3)


def pareto_front(t, rho, sign):
    """Points not dominated for the bound max(sign * t - h(R)): larger sign*t and larger rho."""
    order = np.argsort(-sign * t, kind="stable")
    ts, rs = t[order], rho[order]
    keep = rs >= np.maximum.accumulate(np.concatenate([[-1.0], rs[:-1]]))
    return ts[keep], rs[keep]


def fit_capsule(P, axis, exact=True):
    """Smallest-volume capsule along link axis `axis` (0, 1, 2) enclosing points P (n x 3).
    exact=False (used only while searching splits) centres the axis on the 2D bounding box
    instead of the minimum enclosing circle; the radius is still exact for that axis."""
    u = AXES[axis]
    e1, e2 = AXES[(axis + 1) % 3], AXES[(axis + 2) % 3]
    P2 = np.stack([P @ e1, P @ e2], axis=1)
    if exact:
        c2, r0 = min_enclosing_circle(P2)
    else:
        c2, r0 = 0.5 * (P2.min(axis=0) + P2.max(axis=0)), 0.0
    t = P @ u
    rho = np.linalg.norm(P2 - c2, axis=1)
    r0 = max(r0, rho.max())
    t_hi, r_hi = pareto_front(t, rho, +1.0)
    t_lo, r_lo = pareto_front(t, rho, -1.0)
    radii = r0 + R_STEP * np.arange(0, int(0.1 / R_STEP) + 1)
    h_hi = np.sqrt(np.maximum(radii[:, None] ** 2 - r_hi[None, :] ** 2, 0.0))
    h_lo = np.sqrt(np.maximum(radii[:, None] ** 2 - r_lo[None, :] ** 2, 0.0))
    t1 = (t_hi[None, :] - h_hi).max(axis=1)
    t0 = (t_lo[None, :] + h_lo).min(axis=1)
    length = np.maximum(t1 - t0, 0.0)
    volume = np.pi * radii**2 * length + 4.0 / 3.0 * np.pi * radii**3
    k = int(volume.argmin())
    R, a, b = radii[k], t0[k], t1[k]
    if b < a:  # a sphere covers everything: any point in [t1, t0]
        a = b = 0.5 * (a + b)
    centre = c2[0] * e1 + c2[1] * e2
    return {
        "a": centre + a * u,
        "b": centre + b * u,
        "radius": R,
        "volume": volume[k],
        "axis": "xyz"[axis],
    }


def best_capsule(P, exact=True):
    return min((fit_capsule(P, ax, exact) for ax in range(3)), key=lambda c: c["volume"])


# ---------------------------------------------------------------- K capsules
def split_groups(centroids, direction, cuts):
    s = centroids @ AXES[direction]
    return np.searchsorted(np.asarray(cuts), s, side="right")


def fit_body(V, F, k):
    """Best K-capsule cover; returns (capsules, group per triangle)."""
    centroids = V[F].mean(axis=1)
    if k == 1:
        cap = best_capsule(V)
        return [cap], np.zeros(len(F), int)
    rng = np.random.default_rng(0)
    sub = rng.choice(len(F), size=min(len(F), SEARCH_SAMPLES), replace=False)
    best = None
    for direction in range(3):
        s = centroids[:, direction]
        qs = np.quantile(s, np.linspace(0.02, 0.98, SPLIT_CANDIDATES))
        if k == 2:
            candidates = [[c] for c in qs]
        else:
            candidates = [[c1, c2] for i, c1 in enumerate(qs) for c2 in qs[i + 1:]]
        for cuts in candidates:
            groups = split_groups(centroids[sub], direction, cuts)
            if len(np.unique(groups)) < k:
                continue
            total = 0.0
            for g in range(k):
                pts = V[F[sub[groups == g]]].reshape(-1, 3)
                total += best_capsule(pts, exact=False)["volume"]
                if best is not None and total >= best[0]:
                    break
            if best is None or total < best[0]:
                best = (total, direction, cuts)
    _, direction, cuts = best
    groups = split_groups(centroids, direction, cuts)
    caps = [best_capsule(V[F[groups == g]].reshape(-1, 3)) for g in range(k)]
    return caps, groups


def check_coverage(V, F, groups, caps):
    worst = -np.inf
    for g, cap in enumerate(caps):
        P = V[F[groups == g]].reshape(-1, 3)
        a, b, r = cap["a"], cap["b"], cap["radius"]
        ab = b - a
        L2 = ab @ ab
        t = np.clip(((P - a) @ ab) / L2, 0, 1) if L2 > 0 else np.zeros(len(P))
        d = np.linalg.norm(P - (a + t[:, None] * ab), axis=1) - r
        worst = max(worst, d.max())
    return worst


def main():
    m = mujoco.MjModel.from_xml_path(MODEL)
    capsules = []
    print(f"{'body':16s} {'K=1 vol':>10s} {'K=2 vol':>10s} {'K=3 vol':>10s}  chosen")
    for body, link, label in BODIES:
        V, F = collect_triangles(m, body)
        k_chosen = CAPSULES_PER_BODY[body]
        volumes = {}
        fits = {}
        for k in (1, 2, 3):
            caps, groups = fit_body(V, F, k)
            volumes[k] = sum(c["volume"] for c in caps)
            fits[k] = (caps, groups)
        caps, groups = fits[k_chosen]
        for c in caps:
            c["radius"] += PAD
        worst = check_coverage(V, F, groups, caps)
        if worst > 1e-12:
            sys.exit(f"coverage check failed for {body}: {worst}")
        print(f"{body:16s} {volumes[1]*1e3:10.3f} {volumes[2]*1e3:10.3f} {volumes[3]*1e3:10.3f}  "
              f"K={k_chosen} (litres), {len(F)} triangles, worst margin {worst*1e3:.4f} mm")
        for i, c in enumerate(caps):
            capsules.append({
                "name": f"{label}_{i}" if len(caps) > 1 else label,
                "body": label,
                "link": link,
                "frame": LINK_BODY[link],
                "a": [round(float(x), 6) for x in c["a"]],
                "b": [round(float(x), 6) for x in c["b"]],
                "radius": round(float(c["radius"]), 6),
                "axis": c["axis"],
                "triangles": int((groups == i).sum()),
            })
            print(f"    {capsules[-1]['name']:12s} axis {c['axis']} r {c['radius']*1e3:6.1f} mm "
                  f"a {np.round(c['a'], 4)} b {np.round(c['b'], 4)}")

    doc = {
        "generated_by": "scripts/fit_link_capsules.py",
        "model": MODEL,
        "units": "metres; a, b = segment end points in the MuJoCo body frame of `frame`",
        "pad": PAD,
        "capsules": capsules,
    }
    with open(OUT_JSON, "w") as f:
        json.dump(doc, f, indent=1)
        f.write("\n")
    with open(OUT_INC, "w") as f:
        f.write("// Generated by scripts/fit_link_capsules.py from the UR5e meshes. Do not edit.\n")
        f.write("// {name, body, link, {ax, ay, az}, {bx, by, bz}, radius}; link -1 = fixed base,\n")
        f.write("// 0..5 = joint links; a, b in that link's MuJoCo body frame (metres).\n")
        for c in capsules:
            a, b = c["a"], c["b"]
            f.write(f'{{"{c["name"]}", "{c["body"]}", {c["link"]}, '
                    f'{{{a[0]:.6f}, {a[1]:.6f}, {a[2]:.6f}}}, '
                    f'{{{b[0]:.6f}, {b[1]:.6f}, {b[2]:.6f}}}, {c["radius"]:.6f}}},\n')
    print(f"wrote {OUT_JSON} and {OUT_INC}")


if __name__ == "__main__":
    main()
