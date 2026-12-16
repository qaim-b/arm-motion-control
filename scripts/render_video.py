#!/usr/bin/env python3
"""Offscreen rendering of the cell: a still PNG and/or an MP4/GIF from a qpos log.

The scene is not rebuilt here. The C++ side writes a hermetic compiled model (MJB, made by
Simulation::saveModelBinary, which embeds meshes and the seeded boxes) and a CSV log with header
"time,qpos_0,...". This script only restores qpos and renders, so what you see is exactly what
was simulated.

Run inside the dev container (MUJOCO_GL=osmesa is set there):

  build/.../apps/demo_view --seed 0 --out /ws/build/arm-motion-control/demo
  python3 scripts/render_video.py --model /ws/build/arm-motion-control/demo/cell_seed0.mjb \
      --log /ws/build/arm-motion-control/demo/demo_seed0.csv \
      --still docs/results/m0_cell.png --video /ws/build/arm-motion-control/demo/demo.mp4

Without --log the still shows the model's qpos0 (arm at q = 0, boxes at their initial poses).
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
os.environ.setdefault("PYOPENGL_PLATFORM", os.environ["MUJOCO_GL"])

import mujoco  # noqa: E402
import numpy as np  # noqa: E402


def load_model(path: Path) -> mujoco.MjModel:
    if path.suffix == ".mjb":
        return mujoco.MjModel.from_binary_path(str(path))
    return mujoco.MjModel.from_xml_path(str(path))


def load_log(path: Path, nq: int) -> tuple[np.ndarray, np.ndarray]:
    with path.open(newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        if header[0] != "time" or len(header) != nq + 1:
            sys.exit(f"{path}: expected 'time' + {nq} qpos columns, got {len(header)} columns")
        rows = np.array([[float(v) for v in row] for row in reader if row])
    if rows.size == 0:
        sys.exit(f"{path}: no rows")
    return rows[:, 0], rows[:, 1:]


def make_camera(args: argparse.Namespace) -> mujoco.MjvCamera:
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = args.lookat
    cam.distance = args.distance
    cam.azimuth = args.azimuth
    cam.elevation = args.elevation
    return cam


def render_frame(renderer: mujoco.Renderer, model: mujoco.MjModel, data: mujoco.MjData,
                 qpos: np.ndarray | None, cam: mujoco.MjvCamera) -> np.ndarray:
    if qpos is not None:
        data.qpos[:] = qpos
    mujoco.mj_forward(model, data)
    renderer.update_scene(data, camera=cam)
    return renderer.render()


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("--model", type=Path, required=True, help="compiled .mjb (preferred) or .xml")
    p.add_argument("--log", type=Path, help="CSV with header time,qpos_0..qpos_{nq-1}")
    p.add_argument("--still", type=Path, help="write a PNG of one log row (or qpos0)")
    p.add_argument("--row", type=int, default=0, help="log row for --still (negative: from end)")
    p.add_argument("--video", type=Path, help="write the whole log as .mp4 or .gif")
    p.add_argument("--fps", type=float, default=0.0, help="video fps (default: from log times)")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--gif-width", type=int, default=640, help="GIF frames are downscaled to this")
    p.add_argument("--lookat", type=float, nargs=3, default=[0.05, 0.0, -0.25])
    p.add_argument("--distance", type=float, default=3.3)
    p.add_argument("--azimuth", type=float, default=140.0)
    p.add_argument("--elevation", type=float, default=-22.0)
    args = p.parse_args()

    if not args.still and not args.video:
        p.error("nothing to do: give --still and/or --video")
    if args.video and not args.log:
        p.error("--video needs --log")

    model = load_model(args.model)
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, args.width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, args.height)
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=args.height, width=args.width)
    cam = make_camera(args)

    times = qposes = None
    if args.log:
        times, qposes = load_log(args.log, model.nq)

    import imageio.v2 as imageio  # local import: only needed for output

    if args.still:
        qpos = qposes[args.row] if qposes is not None else None
        frame = render_frame(renderer, model, data, qpos, cam)
        args.still.parent.mkdir(parents=True, exist_ok=True)
        imageio.imwrite(args.still, frame)
        label = f"row {args.row}" if qpos is not None else "qpos0"
        print(f"wrote {args.still} ({args.width}x{args.height}, {label})")

    if args.video:
        fps = args.fps
        if fps <= 0:
            fps = (len(times) - 1) / float(times[-1] - times[0]) if len(times) > 1 else 30.0
        args.video.parent.mkdir(parents=True, exist_ok=True)
        gif = args.video.suffix.lower() == ".gif"
        if gif:
            writer = imageio.get_writer(args.video, mode="I", duration=1.0 / fps, loop=0)
        else:
            writer = imageio.get_writer(args.video, fps=fps, codec="libx264", quality=7,
                                        macro_block_size=8)
        step = max(1, args.width // args.gif_width) if gif else 1
        with writer:
            for qpos in qposes:
                frame = render_frame(renderer, model, data, qpos, cam)
                writer.append_data(frame[::step, ::step] if gif else frame)
        print(f"wrote {args.video} ({len(qposes)} frames at {fps:.1f} fps)")
    renderer.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
