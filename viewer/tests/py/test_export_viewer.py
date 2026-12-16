"""Tests for scripts/export_viewer.py (run in the dev container).

  PYTHONPATH=/ws/build/amc-viewer/pydeps python3 -m pytest viewer/tests/py -q

Two sources of runs:
  * the real demo_view run (cell_seed0.mjb + demo_seed0.csv), found through AMC_VIEWER_RUN_DIR
    (default /ws/build/amc-viewer/demo); skipped, with the reason, when it is not there;
  * a tiny fixture model defined below (FIXTURE_XML), simulated here for half a second. It is
    test data only and never leaves the test's temporary directory.

What is checked: exported body poses equal MuJoCo's xpos/xquat within 1e-6 on sampled frames,
the scene round-trips (geoms, mesh triangles, normals), channels equal the log, and every
optional input is validated.
"""

from __future__ import annotations

import csv
import gzip
import importlib.util
import json
import math
import os
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("export_viewer", ROOT / "scripts/export_viewer.py")
ev = importlib.util.module_from_spec(spec)
sys.modules["export_viewer"] = ev
spec.loader.exec_module(ev)

RUN_DIR = Path(os.environ.get("AMC_VIEWER_RUN_DIR", "/ws/build/amc-viewer/demo"))
TOL = 1e-6

# A two-joint arm with a mesh link, a tool site, a fixture and one free item. Test data only.
FIXTURE_XML = """
<mujoco model="fixture_arm">
  <compiler angle="radian"/>
  <option timestep="0.001"/>
  <asset>
    <mesh name="wedge" vertex="0 0 0  0.1 0 0  0 0.1 0  0 0 0.1  0.1 0.1 0.05"/>
    <material name="steel" rgba="0.6 0.62 0.65 1"/>
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.05" pos="0 0 -0.5"/>
    <body name="stand" pos="0 0 -0.25">
      <geom name="stand_column" type="cylinder" size="0.05 0.25" rgba="0.3 0.3 0.3 1"/>
    </body>
    <body name="link_1" pos="0 0 0.05">
      <joint name="joint_a" axis="0 0 1" range="-3 3" damping="0.5"/>
      <geom name="link_1_visual" type="mesh" mesh="wedge" material="steel" contype="0"
        conaffinity="0" group="2"/>
      <geom name="link_1_capsule" type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" group="3"/>
      <body name="link_2" pos="0.3 0 0">
        <joint name="joint_b" axis="0 1 0" range="-2 2" damping="0.5"/>
        <geom name="link_2_box" type="box" size="0.12 0.02 0.02" pos="0.12 0 0"/>
        <site name="tcp" pos="0.25 0 0"/>
      </body>
    </body>
    <body name="crate" pos="0.5 0.3 -0.4">
      <freejoint name="crate_joint"/>
      <geom name="crate_geom" type="box" size="0.05 0.05 0.05" rgba="0.7 0.5 0.3 1" mass="1.5"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="a" joint="joint_a" ctrlrange="-5 5"/>
    <motor name="b" joint="joint_b" ctrlrange="-3 3"/>
  </actuator>
</mujoco>
"""


# ---------------------------------------------------------------------------------------------
# A small reader for the bundle (mirrors viewer/src/format)
# ---------------------------------------------------------------------------------------------


class Bundle:
    def __init__(self, path: Path):
        self.dir = path.parent
        self.json = json.loads(path.read_text(encoding="utf-8"))
        self._raw: dict[str, bytes] = {}
        for b in self.json["buffers"]:
            raw = gzip.decompress((self.dir / b["uri"]).read_bytes())
            assert len(raw) == b["byteLength"], b["uri"]
            self._raw[b["uri"]] = raw

    def view(self, v: dict) -> np.ndarray:
        dt = np.dtype(ev.DTYPES[v["type"]]).newbyteorder("<")
        n = v["count"] * v["components"]
        a = np.frombuffer(self._raw[v["buffer"]], dtype=dt, count=n, offset=v["offset"])
        return a.reshape(v["count"], v["components"]) if v["components"] > 1 else a


def run_export(tmp: Path, model: Path, log: Path, *extra: str, run_id: str = "run") -> Bundle:
    out = tmp / "data"
    rc = ev.main(["--model", str(model), "--log", str(log), "--out", str(out), "--id", run_id,
                  "--manifest", str(out / "manifest.json"), *extra])
    assert rc == 0
    return Bundle(out / run_id / "bundle.json")


def load_model(path: Path) -> mujoco.MjModel:
    if path.suffix == ".mjb":
        return mujoco.MjModel.from_binary_path(str(path))
    return mujoco.MjModel.from_xml_path(str(path))


def quat_close(a: np.ndarray, b: np.ndarray) -> float:
    return min(np.abs(a - b).max(), np.abs(a + b).max())


# ---------------------------------------------------------------------------------------------
# Shared checks
# ---------------------------------------------------------------------------------------------


def check_frames_match_mujoco(bundle: Bundle, model: mujoco.MjModel, log: Path) -> int:
    t_log, qpos = ev.load_qpos_log(log, model.nq)
    data = mujoco.MjData(model)
    fr = bundle.json["frames"]
    times = bundle.view(fr["time"])
    poses = bundle.view(fr["poses"]).reshape(fr["count"], len(fr["bodies"]), 7)
    tool = bundle.view(fr["tool"]) if "tool" in fr else None
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, fr.get("toolSite", ""))
    bodies = bundle.json["scene"]["bodies"]
    sample = sorted(set(range(0, fr["count"], max(1, fr["count"] // 40))) | {fr["count"] - 1})
    worst = 0.0
    for k in sample:
        row = int(np.argmin(np.abs(t_log - times[k])))
        assert abs(t_log[row] - times[k]) < 1e-5  # frames are real log rows
        data.qpos[:] = qpos[row]
        mujoco.mj_kinematics(model, data)
        for b, body in enumerate(bodies):
            if body["track"] >= 0:
                p = poses[k, body["track"]]
            else:
                p = np.array(body["pose"])
            dp = np.abs(p[:3] - data.xpos[b]).max()
            dq = quat_close(p[3:], data.xquat[b])
            worst = max(worst, dp, dq)
            assert dp <= TOL, (k, body["name"], dp)
            assert dq <= TOL, (k, body["name"], dq)
        if tool is not None:
            assert np.abs(tool[k] - data.site_xpos[site]).max() <= TOL
    return len(sample)


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    out = np.empty(4)
    mujoco.mju_mulQuat(out, a, b)
    return out


def check_scene_round_trip(bundle: Bundle, model: mujoco.MjModel, log: Path) -> None:
    scene = bundle.json["scene"]
    _, qpos = ev.load_qpos_log(log, model.nq)
    data = mujoco.MjData(model)
    data.qpos[:] = qpos[0]
    mujoco.mj_kinematics(model, data)
    # Every non-plane geom is there with its type, size, colour and local pose.
    non_plane = [g for g in range(model.ngeom) if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE]
    assert len(scene["geoms"]) == len(non_plane)
    for entry, g in zip(scene["geoms"], non_plane):
        assert entry["type"] == ev.GEOM_TYPES[int(model.geom_type[g])]
        assert entry["body"] == model.geom_bodyid[g]
        np.testing.assert_allclose(entry["size"], model.geom_size[g], atol=1e-12)
        np.testing.assert_allclose(entry["rgba"], ev.geom_rgba(model, g), atol=1e-4)
        assert entry["class"] == ev.geom_class(model, g)
        # Body pose at time 0 (scene) composed with the geom's local pose = MuJoCo's geom pose.
        body = np.array(scene["bodies"][entry["body"]]["pose"])
        rot = np.empty(9)
        mujoco.mju_quat2Mat(rot, body[3:])
        world_pos = body[:3] + rot.reshape(3, 3) @ np.array(entry["pos"])
        world_quat = quat_mul(body[3:], np.array(entry["quat"]))
        xquat = np.empty(4)
        mujoco.mju_mat2Quat(xquat, data.geom_xmat[g])
        assert np.abs(world_pos - data.geom_xpos[g]).max() <= TOL
        assert quat_close(world_quat / np.linalg.norm(world_quat), xquat) <= TOL
    # Meshes: decoded triangles are the model's triangles.
    for mesh in scene["meshes"]:
        mid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MESH, mesh["name"])
        va, vn = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
        fa, fn = model.mesh_faceadr[mid], model.mesh_facenum[mid]
        vert = model.mesh_vert[va:va + vn].astype(np.float64)
        face = model.mesh_face[fa:fa + fn]
        pos = ev.dequantise_positions(bundle.view(mesh["positions"]), mesh["positions"]["min"],
                                      mesh["positions"]["max"])
        nrm = ev.oct_decode(bundle.view(mesh["normals"]))
        idx = bundle.view(mesh["indices"]).reshape(-1, 3)
        assert pos.shape[0] == mesh["vertexCount"] and idx.shape[0] == mesh["triangleCount"]
        step = (np.array(mesh["positions"]["max"]) - np.array(mesh["positions"]["min"])) / 65535
        # Non-degenerate source triangles, in order.
        tri = vert[face]
        area2 = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        src = tri[area2 > 1e-14]
        assert src.shape[0] == idx.shape[0]
        err = np.abs(pos[idx] - src).max(axis=(0, 1))
        assert np.all(err <= step * 0.5 + 2e-6), (mesh["name"], err, step)  # + 1e-6 weld grid
        assert np.allclose(np.linalg.norm(nrm, axis=1), 1.0, atol=1e-9)
        dec = pos[idx]
        fnrm = np.cross(dec[:, 1] - dec[:, 0], dec[:, 2] - dec[:, 0])
        facing = np.einsum("fk,fck->fc", fnrm, nrm[idx]) > 0
        assert facing.mean() > 0.99, (mesh["name"], facing.mean())
        assert idx.max() < pos.shape[0]


def check_channels(bundle: Bundle, model: mujoco.MjModel, log: Path) -> None:
    t_log, qpos = ev.load_qpos_log(log, model.nq)
    ch = {c["id"]: c for c in bundle.json["channels"]}
    assert {"q", "qd"} <= set(ch)
    jadr = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j["name"])]
            for j in bundle.json["scene"]["joints"]]
    t = bundle.view(ch["q"]["time"]).astype(np.float64)
    q = bundle.view(ch["q"]["values"])
    rows = np.array([int(np.argmin(np.abs(t_log - ti))) for ti in t])
    np.testing.assert_allclose(q, qpos[rows][:, jadr], atol=1e-5)
    qd = bundle.view(ch["qd"]["values"])
    qd_ref = ev.central_difference(t_log, qpos[:, jadr])[rows]
    np.testing.assert_allclose(qd, qd_ref, rtol=1e-5, atol=1e-5)
    # Peaks come from the full-rate data, so no plot decimation can hide a maximum.
    full = ev.central_difference(t_log, qpos[:, jadr])
    np.testing.assert_allclose(ch["qd"]["peaks"]["absMax"], np.abs(full).max(0), rtol=1e-12)


# ---------------------------------------------------------------------------------------------
# Fixture run
# ---------------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def fixture_run(tmp_path_factory) -> tuple[Path, Path, Path]:
    tmp = tmp_path_factory.mktemp("fixture_run")
    xml = tmp / "fixture_arm.xml"
    xml.write_text(FIXTURE_XML)
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    rng = np.random.default_rng(7)
    log = tmp / "fixture_log.csv"
    signals = tmp / "fixture_signals.csv"
    with log.open("w", newline="") as f, signals.open("w", newline="") as s:
        w = csv.writer(f)
        ws = csv.writer(s)
        w.writerow(["time"] + [f"qpos_{i}" for i in range(model.nq)])
        ws.writerow(["time", "tau_0", "tau_1"])
        for k in range(500):
            data.ctrl[:] = [4 * math.sin(6 * data.time), 2 * math.cos(9 * data.time)]
            data.ctrl[:] += rng.normal(0, 0.1, 2)
            w.writerow([repr(float(data.time))] + [repr(float(v)) for v in data.qpos])
            ws.writerow([repr(float(data.time))] + [repr(float(v)) for v in data.actuator_force])
            mujoco.mj_step(model, data)
    return xml, log, signals


def write_extras(path: Path, **overrides) -> Path:
    extras = {
        "limits": {"qd": {"lower": [-2, -2], "upper": [2, 2], "source": "fixture limits"}},
        "events": [{"t": 0.1, "kind": "grasp", "item": "crate", "label": "Grasp"},
                   {"t": 0.3, "kind": "stop", "t_end": 0.35}],
        "annotations": [{"label": "Payload mass", "value": 1.47, "unit": "kg",
                         "reference": {"label": "true", "value": 1.5}}],
        "targets": [{"kind": "pick", "pose": [0.5, 0.3, -0.35, 0, 1, 0, 0]}],
        "tree": {"edges": [[0, 0, 0, 0.5, 0.2], [1, 0.5, 0.2, 1.0, -0.4]],
                 "source": "fixture tree"},
        "path": {"waypoints": [[0, 0], [0.5, 0.2], [1.0, -0.4]]},
        "notes": ["fixture extras"],
    }
    extras.update(overrides)
    path.write_text(json.dumps(extras))
    return path


def test_fixture_frames_match_mujoco(fixture_run, tmp_path):
    xml, log, _ = fixture_run
    bundle = run_export(tmp_path, xml, log)
    model = load_model(xml)
    assert check_frames_match_mujoco(bundle, model, log) > 10
    # Static fixture body: not tracked. The arm links and the falling crate: tracked.
    names = {b["name"]: b for b in bundle.json["scene"]["bodies"]}
    assert names["stand"]["track"] == -1 and names["stand"]["role"] == "fixture"
    assert names["link_1"]["track"] >= 0 and names["link_1"]["role"] == "robot"
    assert names["crate"]["role"] == "item" and names["crate"]["track"] >= 0
    assert names["crate"]["item"]["mass_kg"] == pytest.approx(1.5)


def test_fixture_scene_round_trip(fixture_run, tmp_path):
    xml, log, _ = fixture_run
    bundle = run_export(tmp_path, xml, log)
    model = load_model(xml)
    check_scene_round_trip(bundle, model, log)
    scene = bundle.json["scene"]
    assert scene["ground"] == {"z": -0.5, "geom": "floor"}
    classes = {g["name"]: g["class"] for g in scene["geoms"]}
    assert classes == {"stand_column": "both", "link_1_visual": "visual",
                       "link_1_capsule": "collision", "link_2_box": "both", "crate_geom": "both"}
    # The material colour applies because the geom does not set its own.
    steel = next(g for g in scene["geoms"] if g["name"] == "link_1_visual")
    assert steel["rgba"] == [0.6, 0.62, 0.65, 1.0]


def test_fixture_channels_and_limits(fixture_run, tmp_path):
    xml, log, signals = fixture_run
    extras = write_extras(tmp_path / "extras.json")
    bundle = run_export(tmp_path, xml, log, "--signals", str(signals), "--extras", str(extras))
    model = load_model(xml)
    check_channels(bundle, model, log)
    ch = {c["id"]: c for c in bundle.json["channels"]}
    assert ch["tau"]["limits"]["upper"] == [5.0, 3.0]  # from the motors' ctrlrange
    assert ch["qd"]["limits"]["source"] == "fixture limits"
    assert ch["q"]["limits"]["lower"] == [-3.0, -2.0]


def test_fixture_overlays_are_fk_of_joint_data(fixture_run, tmp_path):
    xml, log, signals = fixture_run
    extras = write_extras(tmp_path / "extras.json")
    bundle = run_export(tmp_path, xml, log, "--extras", str(extras))
    model = load_model(xml)
    data = mujoco.MjData(model)
    tree = bundle.json["overlays"]["tree"]
    seg = bundle.view(tree["segments"]).reshape(-1, 2, 3)
    ids = bundle.view(tree["tree"])
    assert tree["edgeCount"] == 2 and seg.shape[0] == ids.shape[0]
    assert set(ids.tolist()) == {0, 1}
    _, qpos = ev.load_qpos_log(log, model.nq)
    data.qpos[:] = qpos[0]
    data.qpos[:2] = [1.0, -0.4]
    mujoco.mj_kinematics(model, data)
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tcp")
    assert np.abs(seg[-1, 1] - data.site_xpos[site]).max() < TOL
    wps = bundle.view(bundle.json["overlays"]["path"]["waypoints"])
    assert np.abs(wps[-1] - data.site_xpos[site]).max() < TOL
    ev_kinds = [e["kind"] for e in bundle.json["events"]]
    assert ev_kinds == ["grasp", "stop"]
    assert bundle.json["annotations"][0]["reference"]["value"] == 1.5


@pytest.mark.parametrize("override, message", [
    ({"events": [{"t": 0.1, "kind": "explode"}]}, "kind must be one of"),
    ({"events": [{"t": 99.0, "kind": "stop"}]}, "outside the run"),
    ({"events": [{"t": 0.1, "kind": "grasp", "item": "nothing"}]}, "unknown item"),
    ({"limits": {"qd": {"lower": [1, 1], "upper": [0, 0], "source": "x"}}}, "lower must be"),
    ({"limits": {"qd": {"lower": [1], "upper": [2], "source": "x"}}}, "must have 2 numbers"),
    ({"targets": [{"kind": "pick", "pose": [0, 0, 0, 2, 0, 0, 0]}]}, "must be unit"),
    ({"tree": {"edges": [[0, 1, 2]]}}, "must have 5 numbers"),
    ({"bogus": 1}, "unknown keys"),
])
def test_fixture_bad_extras_are_rejected(fixture_run, tmp_path, capsys, override, message):
    xml, log, _ = fixture_run
    extras = write_extras(tmp_path / "extras.json", **override)
    rc = ev.main(["--model", str(xml), "--log", str(log), "--out", str(tmp_path / "d"),
                  "--id", "bad", "--extras", str(extras)])
    assert rc == 1
    assert message in capsys.readouterr().err


def test_fixture_bad_log_is_rejected(fixture_run, tmp_path, capsys):
    xml, log, _ = fixture_run
    bad = tmp_path / "short.csv"
    bad.write_text("time,qpos_0\n0,0\n0.001,0\n")
    rc = ev.main(["--model", str(xml), "--log", str(bad), "--out", str(tmp_path / "d"),
                  "--id", "bad"])
    assert rc == 1
    assert "header must be" in capsys.readouterr().err


def test_manifest_lists_each_scenario_once(fixture_run, tmp_path):
    xml, log, _ = fixture_run
    run_export(tmp_path, xml, log, run_id="one")
    run_export(tmp_path, xml, log, run_id="two")
    run_export(tmp_path, xml, log, run_id="one")
    man = json.loads((tmp_path / "data/manifest.json").read_text())
    assert [s["id"] for s in man["scenarios"]] == ["one", "two"]
    assert man["scenarios"][0]["bundle"] == "one/bundle.json"


def test_export_is_reproducible(fixture_run, tmp_path):
    xml, log, _ = fixture_run
    a = run_export(tmp_path / "a", xml, log)
    b = run_export(tmp_path / "b", xml, log)
    for buf in a.json["buffers"]:
        assert (a.dir / buf["uri"]).read_bytes() == (b.dir / buf["uri"]).read_bytes()


def test_octahedral_normals_round_trip():
    rng = np.random.default_rng(3)
    n = rng.normal(size=(5000, 3))
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    back = ev.oct_decode(ev.oct_encode(n))
    ang = np.degrees(np.arccos(np.clip((n * back).sum(1), -1, 1)))
    assert ang.max() < 0.01


# ---------------------------------------------------------------------------------------------
# The real demo_view run
# ---------------------------------------------------------------------------------------------

real = pytest.mark.skipif(not (RUN_DIR / "cell_seed0.mjb").exists(),
                          reason=f"no demo_view run in {RUN_DIR} (set AMC_VIEWER_RUN_DIR)")


@pytest.fixture(scope="module")
def real_bundle(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("real_run")
    model = RUN_DIR / "cell_seed0.mjb"
    log = RUN_DIR / "demo_seed0.csv"
    bundle = run_export(tmp, model, log, "--scenario", str(RUN_DIR / "scenario_seed0.json"),
                        run_id="seed0")
    return bundle, load_model(model), log


@real
def test_real_run_frames_match_mujoco(real_bundle):
    bundle, model, log = real_bundle
    n = check_frames_match_mujoco(bundle, model, log)
    assert n >= 40


@real
def test_real_run_scene_round_trip(real_bundle):
    bundle, model, log = real_bundle
    check_scene_round_trip(bundle, model, log)
    roles = [b["role"] for b in bundle.json["scene"]["bodies"]]
    assert roles.count("item") == 12 and roles.count("robot") == 8


@real
def test_real_run_channels(real_bundle):
    bundle, model, log = real_bundle
    check_channels(bundle, model, log)
    ch = {c["id"]: c for c in bundle.json["channels"]}
    assert "tau" not in ch  # demo_view does not log torque; the bundle must not invent it
    assert ch["qd"]["limits"] is None  # the model has no velocity limits


@real
def test_real_run_fits_the_size_budget(real_bundle):
    bundle, _, _ = real_bundle
    total = sum(b["gzipLength"] for b in bundle.json["buffers"])
    total += len(gzip.compress((bundle.dir / "bundle.json").read_bytes()))
    assert total < 3_000_000
