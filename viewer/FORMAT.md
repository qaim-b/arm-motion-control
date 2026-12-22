# Viewer data format, version 1

The viewer draws data. It does no robot maths: `scripts/export_viewer.py` runs MuJoCo's forward
kinematics once, offline, and writes the world pose of every moving body per frame. The browser
only places meshes at those poses. This file specifies:

1. [The bundle](#1-the-bundle): a recorded run, as static files.
2. [Producer inputs](#2-producer-inputs): what a C++ app writes so the exporter can add optional
   parts (planner tree, events, torques, limits, payload estimates) without viewer changes.
3. [The live stream](#3-the-live-stream): the WebSocket protocol for live mode, including the
   commands that go upstream.

Version rules: `version` is `MAJOR.MINOR` as a number (`1`, `1.1`, ...). The viewer reads every
1.x. A minor version may add fields and optional parts; readers ignore what they do not know. A
change that would make a 1.x reader draw something wrong is a major version.

Honesty rules, enforced by the viewer and the exporter:

- An optional part that is absent is hidden in the UI (no layer toggle, no plot column, no
  timeline marker). Nothing is filled in or estimated by the viewer, except the stop
  measurement described in [1.8](#18-events).
- Every channel says where it came from (`source`), and so do limits.
- Fixture data exists only in tests (`viewer/tests/`) and is named as such. The deployed page
  serves only bundles exported from real runs.

Commands:

```bash
# in the dev container, from the repository root (scripts/dev.sh '<cmd>' runs it there)
cmake --preset release -DAMC_BUILD_APPS=ON
cmake --build --preset release --target pick_place_run
/ws/build/arm-motion-control/release/apps/pick_place_run --seed 0 --out /ws/build/arm-motion-control/run
# (bench/run_m7_kitchen.sh runs the same command and saves its output in docs/results/kitchen/)
R=/ws/build/arm-motion-control/run
python3 scripts/export_viewer.py --model $R/cell_seed0.mjb --log $R/run_seed0.csv \
    --scenario $R/scenario_seed0.json --signals $R/computed_torque_seed0.csv --extras $R/extras_seed0.json \
    --frame-rate 25 --channel-rate 40 \
    --id seed0 --title "Groceries onto the shelves, seed 0 (TOPP-RA, computed torque)" \
    --producer "apps/pick_place_run --seed 0" \
    --description "Kitchen scene, seed 0: eight grocery items go from the counter onto the two shelf levels, planned by the M3 sequencer (RRT-Connect transits, straight descents and lifts, suction grasp). The tree layer shows the planner's search for the rice bag's transfer into the low shelf, under the middle board. Each planned segment is timed by TOPP-RA (M5): time-optimal along a spline through its waypoints, within the UR5e joint speed limit (180 deg/s), acceleration limits of 15 rad/s² (shoulder, elbow) and 25 rad/s² (wrists) chosen for this project, and 90% of the motor torque limits, with the held item as payload. Computed-torque control (M6) tracks it at 1 kHz on a simulated arm with joint friction, encoder noise and a 1 ms command delay that the controller does not model: the tool stays within 1.88 mm of the reference (0.88 mm RMS), and no held item touches anything during the transfers from the counter to the shelves." \
    --out viewer/public/data --manifest viewer/public/data/manifest.json

# on the host, in viewer/
npm install
npm run dev                      # http://localhost:5173/
npm run build                    # dist/ served under /arm-motion-control/ (what the smoke tests use)
npm run build:root               # dist/ for a host that serves the viewer at / (base /)
npm run mock                     # mock live server on ws://localhost:8765
                                 # then http://localhost:5173/?live
```

---

## 1. The bundle

```
data/
  manifest.json            list of scenarios
  <id>/
    bundle.json            everything except bulk arrays
    scene.bin.gz           mesh vertices, normals, indices
    frames.bin.gz          frame times, body poses, tool point
    channels.bin.gz        time series for the plots
    overlays.bin.gz        planner tree and planned path (only if present)
```

The viewer fetches `manifest.json`, then only the chosen scenario (lazy loading).

### 1.1 Manifest

```json
{ "format": "amc-viewer-manifest", "version": 1,
  "scenarios": [ { "id": "seed0", "title": "Groceries onto the shelves, seed 0 (TOPP-RA, computed torque)",
                   "description": "...",
                   "bundle": "seed0/bundle.json", "duration": 41.528, "gzipBytes": 1810142 } ] }
```

`bundle` is relative to the manifest. The exporter adds or replaces an entry with `--manifest`.

### 1.2 Buffers and views

`bundle.json` lists `buffers`; each is a gzip file of little-endian arrays:

```json
{ "uri": "frames.bin.gz", "byteLength": 290000, "encoding": "gzip", "gzipLength": 155318,
  "sha256": "<of the decompressed bytes>" }
```

The files are gzipped by the exporter (not by the web server), so the download size is the same
on any static host. The browser decompresses them with `DecompressionStream`; if a host already
removed the gzip layer, the viewer sees no gzip magic bytes and uses the bytes as they are.
`byteLength` is checked after decompression. A `uri` is a plain file name next to `bundle.json`.

Every array is addressed by a **view**:

```json
{ "buffer": "frames.bin.gz", "offset": 2164, "count": 541, "type": "f32", "components": 133 }
```

`type` is one of `f32 f64 u16 i16 u32 i8 u8`. The array holds `count x components` elements,
row-major (one row of `components` per item). Every view starts 4-byte aligned.

### 1.3 Top level of bundle.json

| field | meaning |
|---|---|
| `format`, `version` | `"amc-viewer-bundle"`, `1` |
| `id`, `title`, `description` | for the UI; `id` matches `[a-z0-9][a-z0-9-]*` |
| `units` | `{"length": "m", "time": "s", "angle": "rad"}`; z is up |
| `provenance` | exporter, MuJoCo version, the producing command, model and log file names with SHA-256, log rows and rate, notes |
| `time` | `{start, end}` of the run, seconds |
| `buffers` | see 1.2 |
| `scene` | see 1.4 |
| `frames` | see 1.5 |
| `channels` | see 1.6 (list, may be empty) |
| `events`, `annotations`, `targets` | see 1.8 to 1.10 (lists, may be empty) |
| `overlays` | see 1.11 (object, may be empty) |

### 1.4 Scene

`scene.bodies[i]` is MuJoCo body `i`:

| field | meaning |
|---|---|
| `name`, `label` | MuJoCo name; label for the UI (`rice_bag_03` -> `Rice bag 03`) |
| `role` | `world`; `robot` (the subtree holding the actuated joints); `item` (a body with a free joint, such as a box or a grocery item); `fixture` (everything else) |
| `parent` | parent body index |
| `pose` | world pose at the first frame: `[x, y, z, qw, qx, qy, qz]` |
| `track` | index in `frames.bodies`, or `-1` if the body never moves (then `pose` holds all run) |
| `item` | items only: `mass_kg`, `mass_source`, optional `size_m` |

`scene.joints`: the robot joints in qpos order: `name`, `label`, `type` (`hinge` or `slide`).
Channels have one column per joint, in this order.

`scene.geoms`: every drawable geom except planes. Poses are local to the body.

| field | meaning |
|---|---|
| `type` | `box sphere capsule cylinder ellipsoid mesh` |
| `body` | body index |
| `pos`, `quat` | local pose, quaternion `w, x, y, z` |
| `size` | MuJoCo sizes: box half extents; sphere radius; capsule and cylinder radius and half length along local z; ellipsoid semi-axes |
| `rgba` | MuJoCo's rule: the material colour unless the geom sets its own |
| `class` | `visual` (never collides), `collision` (collides, MuJoCo group 3 or above, hidden by default), `both` |
| `specular`, `shininess`, `group` | from the model, used for shading |
| `mesh` | index into `scene.meshes` (type `mesh` only) |

`scene.meshes[k]`: `vertexCount`, `triangleCount`, and three views:

- `positions`: `u16 x 3`, encoding `unorm16-bounds`: `p = min + q / 65535 * (max - min)` with the
  view's `min` and `max` (metres, mesh frame). Step: at most 9 µm on the UR5e meshes.
- `normals`: `i16 x 2`, encoding `oct-snorm16`: octahedral unit vectors, `x = e0 / 32767`,
  `y = e1 / 32767`, `z = 1 - |x| - |y|`; if `z < 0`: `x -= sign(x) * -z`, `y -= sign(y) * -z`;
  then normalise. Angular error below 0.01 degrees.
- `indices`: `u16 x 1` (or `u32` above 65535 vertices), three per triangle, counter-clockwise
  outward.

The exporter welds vertices that coincide (1 µm grid), drops degenerate triangles and gives each
vertex the area-weighted normal of the faces around it within a 35 degree crease angle, so hard
CAD edges stay hard. The triangles themselves are the model's, in order (not decimated).

`scene.ground`: `{z, geom}` of the world's plane, or `null`. The viewer draws its own ground at
that height. `scene.bounds`: `{min, max}`, the world AABB of all visual geoms swept over the run
(every 10th frame), for camera framing.

### 1.5 Frames

| field | meaning |
|---|---|
| `count` | F |
| `nominalRateHz` | the grid frames were picked on (60) |
| `time` | view `f32 x 1`, F times, strictly increasing |
| `bodies` | body indices of the B tracked bodies |
| `poses` | view `f32 x 7B`: per frame, per tracked body, `x y z qw qx qy qz` (world) |
| `tool`, `toolSite` | optional view `f32 x 3`: the tool point (site `tcp`) per frame |
| `source` | how the poses were computed |

Each frame is a real logged state: the log row nearest each point of a 60 Hz grid. The exporter
does not interpolate. Quaternion signs are made continuous (q and -q are the same rotation), so
the viewer can interpolate between neighbouring frames for smooth playback at any speed.
Tested: poses equal MuJoCo's `xpos`/`xquat` within 1e-6 on sampled frames
(`viewer/tests/py/test_export_viewer.py`).

### 1.6 Channels

A channel is a joint-space time series with one column per robot joint:

| field | meaning |
|---|---|
| `id` | `q`, `qd`, `qdd`, `tau`, `tau_ff`, `e`, or any other id with a label and unit |
| `label`, `unit`, `quantity` | e.g. `Joint velocity`, `rad/s`, `velocity` |
| `source` | e.g. `central difference of logged qpos (1000 Hz)` |
| `rateHz` | sample rate in the bundle |
| `time` | view `f32 x 1` |
| `values` | view `f32 x J` (J = number of joints) |
| `limits` | `{lower: [J], upper: [J], source}` or `null` |
| `peaks` | `{absMax: [J], tAbsMax: [J]}` from the full-rate data |

`q` comes from the log and `qd` from its central difference. `tau` and everything else come only
from a producer's signals file (2.2). Limits: `q` from `jnt_range`, `tau` from the actuators
(`forcerange`, else `ctrlrange x gear`), anything else only from the producer's `limits`. The
model has no velocity limits, so `qd` has limit lines only if a producer supplies them
(`pick_place_run` supplies the UR5e joint speed limit).

Channels are written at about 200 Hz (every k-th log row, no averaging). The viewer draws the
minimum and maximum of every pixel column, so no peak inside the bundle's samples is lost at any
zoom, and `peaks` keeps the exact maxima of the full-rate data.

The viewer shows channels as strips: one row per joint, one column per channel, the limits as
hatched keep-out zones, and the parts of a trace within 2 % of a limit in the limit colour.

### 1.7 Known channel ids

| id | label | unit | written by |
|---|---|---|---|
| `q` | Joint position | rad | the exporter, from the log |
| `qd` | Joint velocity | rad/s | the exporter (central difference), or a producer |
| `qdd` | Joint acceleration | rad/s² | producer (M5: TOPP-RA reference) |
| `tau` | Joint torque | N·m | producer (M6: applied motor torque) |
| `tau_ff` | Feed-forward torque | N·m | producer (M5/M6) |
| `e` | Tracking error | rad | producer (M6) |

### 1.8 Events

```json
{ "t": 4.21, "kind": "stop", "label": "Emergency stop", "item": "rice_bag_03", "t_end": 4.33 }
```

`kind` is one of `grasp release stop contact fault note phase`. `item` (optional) must name an
item body. `t_end` (optional) is the end of an interval; for a stop, when the arm was still.

For each `stop` the viewer shows the **stopping time and distance**: from `t` to `t_end`; if
`t_end` is absent, to the first `qd` sample at which every joint is at or below 0.01 rad/s (or,
without `qd`, the first frame at which the tool point moves slower than 1 mm/s). The distance is
the tool point's path length over that interval. This is the one measurement the viewer makes
itself, and the UI states the rule.

### 1.9 Annotations

```json
{ "label": "Payload mass", "value": 2.31, "unit": "kg",
  "reference": { "label": "true", "value": 2.35 }, "t": 5.2 }
```

Shown as a list under "Measured". For M7's payload estimate: estimate as `value`, the scenario's
true mass as `reference`.

### 1.10 Targets

```json
{ "kind": "pick", "label": "Rice bag 03 grasp", "pose": [0.42, 0.11, 0.18, 0, 1, 0, 0] }
```

`kind` is `pick`, `place` or `via`; `pose` is world `x y z qw qx qy qz` (unit quaternion).

### 1.11 Overlays

Joint-space data traced through FK by the exporter, so the viewer draws tool-point lines:

- `tree`: `segments` (view `f32 x 3`, two points per segment), `tree` (view `u8`, which tree
  each segment belongs to: 0 = start tree, 1 = goal tree), `edgeCount`, `source`. Each planner
  edge is subdivided so no joint moves more than 0.05 rad per piece, so a curved tool path
  looks curved.
- `path`: `points` (view `f32 x 3`, densified the same way), `waypoints` (view `f32 x 3`, one
  per joint-space waypoint), `source`.

---

## 2. Producer inputs

A milestone app writes these next to its MJB and qpos log; the exporter validates them and adds
them to the bundle. A bad input fails the export with the file and the field; nothing is
dropped silently.

### 2.1 Required

- `--model`: the hermetic compiled model (`Simulation::saveModelBinary`).
- `--log`: CSV `time,qpos_0,...,qpos_{nq-1}`, strictly increasing time. Write it at 1 kHz
  (`pick_place_run` logs every 1 ms step) so `qd` from differences is accurate.

### 2.2 `--signals FILE.csv`

CSV `time,<id>_0,...,<id>_{J-1},<id2>_0,...`: any number of channel groups, each with exactly J
columns, time inside the log's span. Example for M6:

```
time,tau_0,tau_1,tau_2,tau_3,tau_4,tau_5,e_0,e_1,e_2,e_3,e_4,e_5
0.000,0.12,-31.4,...
```

A group named `qd` replaces the exporter's finite-difference `qd`.

### 2.3 `--extras FILE.json`

All keys optional; unknown keys are an error (to catch typos).

```json
{
  "limits":  { "qd": { "lower": [-3.14, ...], "upper": [3.14, ...], "source": "UR5e datasheet via config/limits.yaml" } },
  "channels": { "jerk": { "label": "Joint jerk", "unit": "rad/s³" } },
  "events":  [ { "t": 2.10, "kind": "grasp", "item": "rice_bag_03", "label": "Grasp" } ],
  "annotations": [ { "label": "Payload mass", "value": 2.31, "unit": "kg", "reference": { "label": "true", "value": 2.35 } } ],
  "targets": [ { "kind": "pick", "label": "Rice bag 03", "pose": [0.42, 0.11, 0.18, 0, 1, 0, 0] } ],
  "tree":    { "edges": [ [0, q0..q5, q0'..q5'], ... ], "source": "RRT-Connect, seed 3, 812 nodes" },
  "path":    { "waypoints": [ [q0..q5], ... ], "source": "shortcut + cubic spline" },
  "notes":   [ "free text shown under provenance" ]
}
```

`tree.edges` rows are `[tree_id, q_a (J values), q_b (J values)]`. Joint values are radians in
`scene.joints` order. Event times must lie in the run; items must exist.

### 2.4 `--scenario FILE.json`

The scenario file `demo_view` and `pick_place_run` write (`boxes` or `items`: `name`, `mass_kg`, `size_m`). Adds
item masses and sizes for the item tooltip.

### 2.5 Which milestone adds what

| milestone | adds | through |
|---|---|---|
| M3 planning | planner tree, planned path, pick/place targets, grasp/release events | `--extras` |
| M5 TOPP-RA | `qd`, `qdd`, `tau_ff` reference, velocity and acceleration limits | `--signals`, `--extras.limits` |
| M6 control | applied `tau`, tracking error `e` | `--signals` |
| M7 payload, contact | contact and stop events, payload estimate vs true mass | `--extras` |

None of these needs a viewer change: layers, plot columns and timeline markers appear when the
data is there.

---

## 3. The live stream

Live mode (`?live=ws://host:port`) follows a WebSocket. Text frames, one JSON object each. The
viewer is a client; the server is the bridge in robot-control-server, or `viewer/dev/mock-live-server.mjs`
for testing (it replays a recorded bundle and says so in `hello.source`).

### 3.1 Server to viewer

**hello**, first message after the connection opens:

```json
{ "type": "hello", "protocol": "amc-live", "version": 1, "source": "bridge",
  "server": "rcs-bridge 0.3", "scene": { "bundle": "data/seed0/bundle.json" },
  "bodies": ["shoulder_link", "upper_arm_link", "...", "rice_bag_03"], "tool": true,
  "channels": [ { "id": "q", "label": "Joint position", "unit": "rad",
                  "limits": { "lower": [...], "upper": [...], "source": "..." }, "source": "encoders" },
                { "id": "qd" }, { "id": "tau" } ],
  "items": ["milk_carton_00", "...", "cracker_box_07"],
  "commands": ["send_job", "stop", "estop", "reset"] }
```

- `scene.bundle`: a bundle URL, resolved against the viewer's base URL; the viewer uses only its
  scene (meshes, geoms, colours).
- `bodies`: names of the bodies whose poses each `state` message carries, in order. Bodies not
  listed stay at the bundle's pose.
- `channels`: ids (known ids need no label or unit), optional limits and source.
- `source`: `mock` makes the viewer label the panel "Mock server".

**state**, at the stream rate (60 Hz is plenty):

```json
{ "type": "state", "t": 12.3456, "poses": [x, y, z, qw, qx, qy, qz, ...], "tool": [x, y, z],
  "ch": { "q": [6 values], "qd": [6 values], "tau": [6 values] } }
```

`t` is server time in seconds, increasing. If it goes backwards the viewer assumes a server
restart and clears its history. `poses` has 7 x `bodies.length` numbers (world frame).
A message with the wrong number of poses is ignored. The viewer keeps the last 120 s.

**status**, at a few Hz and on every state change:

```json
{ "type": "status", "t": 12.35, "state": "moving",
  "loop": { "rate_hz": 999.8, "jitter_p50_us": 3.1, "jitter_max_us": 41.0, "period_us": 1000 },
  "job": { "id": "J7", "item": "rice_bag_03", "phase": "Moving", "progress": 0.42 }, "fault": null }
```

- `state`: the controller's state machine: `idle`, `planning`, `moving`, `stopping` (controlled
  stop), `fault`, `estop`, `recovering`. Other strings are shown as they are.
- `loop`: measured by the server over the last second: rate, and the median and maximum of
  |period - nominal|.
- `job`: `null` when there is none. `progress` is 0..1.

**event**: as in 1.8 with `"type": "event"`. The server sends a `stop` event at the moment a
stop or emergency stop is commanded; the viewer measures stopping time and distance from the
stream (1.8) and marks it on the timeline, the plots and the 3D trail.

### 3.2 Viewer to server: commands

```json
{ "type": "command", "id": "c12", "cmd": "send_job", "args": { "item": "rice_bag_03" } }
{ "type": "command", "id": "c13", "cmd": "estop" }
{ "type": "command", "id": "c14", "cmd": "stop" }
{ "type": "command", "id": "c15", "cmd": "reset" }
```

`id` is unique per connection; the answer echoes it. Exactly one answer per command:

```json
{ "type": "ack", "id": "c12", "cmd": "send_job", "job": "J7" }
{ "type": "error", "id": "c12", "cmd": "send_job", "code": "busy", "message": "a job is running (state moving)" }
```

| cmd | accepted when | effect |
|---|---|---|
| `send_job` | `idle` | plan and run a pick-and-place of `args.item`; ack carries the job id |
| `stop` | `planning`, `moving` | controlled stop, then `idle` |
| `estop` | always (idempotent) | brake, `estop` until reset |
| `reset` | `estop` or `fault` with the arm still; a no-op ack in `idle` | `recovering`, then `idle` |

Error codes: `malformed` (not JSON, or no type/id/cmd; `id` is `null` if unreadable),
`unknown_command`, `invalid_argument` (e.g. unknown item), `busy` (a job is running),
`rejected` (not allowed in this state, e.g. reset while moving). The viewer times out a command
after 3 s without an answer. Emergency stop has no confirmation dialog: it is sent on the first
click.
