# arm-motion-control

A simulated UR5e arm in a kitchen. It takes eight grocery items off the counter and puts them on a two-level shelf unit without hitting it or the other items. Everything between "put the groceries away" and the motor torques is written here in C++20 with Eigen: kinematics, collision checking, planning, time-optimal timing, dynamics and control. MuJoCo 4.1 loads the model and runs the physics. Solo project.

Live viewer: https://arm-motion-control.vercel.app

The viewer plays back the recorded seed-0 kitchen run in 3D. You can scrub the timeline, orbit the camera, and turn on the planned path, one planner tree, the grasp targets and the collision shapes. One strip per joint shows velocity and torque against the limits.

## What is in the repo

The arm is the UR5e from MuJoCo Menagerie (`third_party/`, BSD-3-Clause), switched to torque motors in `models/ur5e_torque.xml`. The kitchen is `models/cell.xml`: a counter, the wall behind it and an open shelf unit with two boards. The arm carries a suction tool, modelled as a MuJoCo weld that is switched on at the grasp and off at the release. Each scene draws eight items from a catalogue of 12 grocery kinds, from a seed (`src/sim/scenario.cpp`).

| Folder | What it holds |
|---|---|
| `src/kinematics` | forward kinematics, geometric Jacobian, closed-form UR inverse kinematics (up to 8 solutions, with branch labels), damped least-squares IK |
| `src/collision` | capsule and box distances, GJK, a whole-robot checker, and edge checks with a displacement bound |
| `src/planning` | RRT-Connect to a goal set, shortcutting, straight Cartesian moves, the pick-place sequencer, the kitchen fetch |
| `src/dynamics` | spatial algebra, RNEA and CRBA, with the held item as a payload |
| `src/trajectory` | TOPP-RA (with a small 2D LP solver), cubic splines through the waypoints, a trapezoidal baseline |
| `src/control` | PD with gravity compensation, computed torque, a velocity filter |
| `src/sim` | the MuJoCo plant with friction, damping, encoder noise, a one-cycle delay and torque saturation |
| `apps/` | `pick_place_run` (plan, time and execute a whole scene), `demo_view` |
| `bench/` | acceptance runners and benchmarks; their output is committed in `docs/results/` |
| `viewer/` | the browser viewer (Vite, TypeScript, Three.js) and the kitchen helper's phone page |

MuJoCo's own kinematics, dynamics and distance functions are not used by the core code. Tests and benchmarks call them as references (`tests/support/mujoco_reference.hpp`), and the Python `toppra` package is the reference for the time parameterisation (`scripts/m5_toppra_compare.py`).

## Results

Every number below is copied from a file in `docs/results/`, written by the runner named in that file. Timings were taken in the Docker image on an 8-thread Intel i7-11370H. The M2 and M3 files at the top of `docs/results/` were measured on an earlier scene (a depalletising cell); the kitchen versions are in `docs/results/kitchen/`, and those are the ones quoted here.

### Kinematics

From `docs/results/m1_acceptance.txt` and `m1_benchmarks.txt`. Forward kinematics matches MuJoCo to 1.5e-15 m over 10,000 random configurations and 8 frames. The closed-form IK returned 70,966 solutions for 10,000 poses, all mapping back within 1.3e-15 m, and the original configuration was among them every time. The numeric IK converged within 100 iterations on 9,964 of 10,000 random targets. Mean times: 436 ns for FK of all frames, 2.39 µs for all analytic IK solutions, 14.1 µs for numeric IK from a random seed.

### Collision checking

From `docs/results/kitchen/m2_acceptance.txt`. Over 100,000 random shape pairs, the largest disagreement with MuJoCo's `mj_geomDistance` was 2.3e-15 m (90,439 pairs that MuJoCo reports as separated). A full check of the arm, as 12 parts against the 25 obstacles of the kitchen scene, takes 1.67 µs on average on collision-free configurations. Edge checks are not sampled at a fixed step: the step comes from a bound on how far any point of the arm can move (`include/amc/collision/path_check.hpp`), so a passing edge is collision-free between its samples too.

### Planning

From `docs/results/kitchen/m3_queries.txt` and `m3_sequence.txt`. RRT-Connect solved 1,000 of 1,000 random queries in the kitchen within the 1 s budget, with a median of 0.59 ms and a 95th percentile of 3.14 ms. A dense 1 mm re-check of all 2,000 returned paths (raw and shortcut) found no collisions. The full sequence, all eight items from the counter onto the shelves, was planned on 20 seeds; all 160 items were placed, the median planning time was 0.38 s per scene and the slowest was 0.65 s.

### Dynamics

From `docs/results/m4_acceptance.txt` and `m4_benchmarks.txt`. RNEA matches `mj_inverse` within 3.1e-13 N m over 10,000 random states, and within 8.0e-13 N m with a 4 kg payload. The CRBA mass matrix matches `mj_fullM` within 1.0e-14. RNEA takes 960 ns and CRBA 1.05 µs.

### Time-optimal trajectories

From `docs/results/m5_acceptance.txt` and `m5_toppra_comparison.txt`. On 20 reference paths, the TOPP-RA durations agree with the Python `toppra` 0.6.11 package to within 2.2e-5 percent. Sampled at 1 kHz and checked with RNEA, the worst ratio of speed, acceleration or torque to its limit is 1.002. The trajectories are faster than a per-segment trapezoidal profile on all 20 paths: 25.16 s in total against 31.06 s. With a 4 kg payload on the lifting test path, joint 2 reaches its torque limit and the motion stretches from 0.655 s to 0.725 s. One solve with 1,000 grid points takes 13.5 ms on average.

### Control

From `docs/results/m6_acceptance.txt`. The plant has joint friction, damping, encoder noise, a one-cycle delay and torque saturation. On the 20 benchmark trajectories at full speed, computed torque keeps the largest tool error at 2.21 mm; PD with gravity compensation reaches 4.35 mm at the same bandwidth. With link masses and inertias off by 10 percent in the controller's model, computed torque stays at 2.15 mm.

### The kitchen run

From `docs/results/kitchen/pick_place_run_seed0.txt` and `m7_seed0_comparison.txt`. Seed 0 is planned in 0.50 s (eight items, 49 segments), timed by TOPP-RA and executed in MuJoCo under computed torque. The run lasts 41.5 s, against 146.6 s for the earlier quintic timing on the same plan. The largest tool error is 1.88 mm (RMS 0.88 mm), the largest torque is 0.937 of the limit with no saturated steps, and the arm never touches anything but the item it holds. Every item ends within 2.5 mm of its planned shelf pose. With PD and gravity compensation instead, the largest tool error is 7.26 mm.

`docs/results/kitchen/m7_knot_grid.txt` records a bug and its fix. TOPP-RA only enforces the limits at its grid points. Where shortcutting left two waypoints close together, a uniform grid stepped over the curvature peak, and the sampled reference reached 3.4 times the acceleration limit on joint 5. A grid with 16 stages in every spline interval (`SplinePath::knotGrid`) brings the worst ratio down to 1.003.

### Kitchen helper

A second mode with one fixed kitchen (`models/kitchen/standard.kitchen`): eight named items on their shelf spots, and three handover spots at the front of the counter. Someone asks for an item and the arm brings it to the front.

From `docs/results/kitchen_helper/fetch_summary.txt`: 40 of 40 fetches succeeded (each item from a fresh kitchen, planner seeds 0 to 4). A fetch takes 6.3 to 7.7 s (median per item), and items end within 2.6 mm of the handover pose.

The phone page (`viewer/phone.html`) has one button per item and a STOP button. It was tested against the controller stack from a separate project, robot-control-server, running in Docker. From `docs/results/kitchen_helper/phone_stop.json`: in 6 trials the arm stopped every time. The controller acknowledged the press after a median of 15.4 ms, and the arm was at rest 72 ms (median, 84 ms worst) after the stop reached the control loop.

## How it is built

The planner works in joint space and hands each segment to the timing layer as waypoints. A cubic spline goes through them, it is re-checked for collisions at 1 mm, and TOPP-RA times it from rest to rest within the speed, acceleration and torque limits, with the held item included in the dynamics. The controller tracks the 1 kHz reference on the simulated plant. Grasp and release switch the suction weld at the end of a segment.

Results are produced by code, never typed in. Each acceptance runner in `bench/` calls the same check functions as the GoogleTest suite (`tests/support/`), at the full sample counts, and writes its own result file.

## Build and run

Everything builds inside a Linux container (Ubuntu 24.04, gcc 13, clang 18, MuJoCo 4.1.0, Eigen, GoogleTest, Google Benchmark).

```bash
docker build -t robotics-dev:mujoco-4.1.0 docker/
scripts/dev.sh "cmake --preset dev && cmake --build --preset dev && ctest --preset dev"
```

`scripts/dev.sh` runs a command in that image with the repo mounted at `/ws/arm-motion-control` and build trees in a Docker volume. The CMake presets are `dev` (gcc, Debug), `release`, `asan` (address and undefined-behaviour sanitizers), `tsan` and `clang-dev`. CI (`.github/workflows/ci.yml`) builds the image and runs `dev`, `clang-dev` and `asan`.

The result files are regenerated by the scripts in `bench/`, run through `scripts/dev.sh`:

```bash
scripts/dev.sh "bench/run_all.sh"           # kinematics, collision, planning (several minutes)
scripts/dev.sh "bench/run_m4_m5.sh"         # dynamics and TOPP-RA
scripts/dev.sh "bench/run_m6.sh"            # control
scripts/dev.sh "bench/run_m7_kitchen.sh"    # the seed-0 kitchen run and its comparisons
scripts/dev.sh "bench/run_kitchen_fetch.sh" # kitchen helper fetches
```

One scene on its own: `pick_place_run --seed N` from the release build (`apps/pick_place_run.cpp` lists the options for timing, controller and plant). `scripts/export_viewer.py` turns a run into a viewer bundle; the format is in `viewer/FORMAT.md`.

The viewer:

```bash
cd viewer
npm install
npm run dev      # http://127.0.0.1:5173
npm test         # unit tests
```

## Known limitations

- It is all simulation. Nothing here has run on a real arm.
- Only seed 0 of the kitchen has been executed end to end in MuJoCo. The other 19 seeds are planned and re-checked, not run.
- The kitchen run uses the nominal dynamics model. The 10 percent mass mismatch is tested only on the M6 benchmark trajectories.
- The controller is given each item's true mass and size. There is no payload estimation and no contact detection yet.
- In the seed-0 run the held item touches something for 55 simulation steps (55 ms) during lifts (`pick_place_run_seed0.txt`).
- The acceleration limits (15 rad/s² on joints 1 to 3, 25 rad/s² on the wrists) are this project's choice. The UR5e datasheet gives none (`include/amc/trajectory/toppra.hpp`).
- The kitchen helper has three handover spots, so after three fetches the counter is full. After a STOP the item stays on the suction cup, and there is no move yet that puts it down. The phone page has no login. Its STOP is a software stop over the network; a real arm would need a hardware emergency stop as well.
- The ThreadSanitizer run of the dynamics, timing and control tests is unfinished: it was stopped when the disk ran low, after 52 of 104 tests had passed (`docs/results/m4_m6_preset_check.txt`).
- Google Benchmark from the Ubuntu package reports itself as a debug build, so the absolute timings may be slightly pessimistic.
- The `ros2` branch holds a ROS 2 and MoveIt setup for the same kitchen. It has not been built yet.
