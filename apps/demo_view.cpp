// M0 demo: build a seeded cell, drive the arm through a few joint-space waypoints with a plain
// joint PD controller, and write what an offline renderer needs:
//
//   <out>/cell_seed<N>.mjb       hermetic compiled model (meshes embedded)
//   <out>/scenario_seed<N>.json  the generated boxes
//   <out>/demo_seed<N>.csv       time + full qpos at --fps
//
// Render with scripts/render_video.py (see its --help). Usage:
//   demo_view [--seed N] [--out DIR] [--fps F] [--segment-time T]
//
// The controller is a stand-in until M6: joint PD on a quintic joint-space reference, no gravity
// compensation (the core may not call MuJoCo dynamics, and our own dynamics arrive in M4), so the
// arm sags a few centimetres under gravity. The waypoints over the pallet and the place table
// come from the analytic IK (tool pointing down), choosing the solution closest to home.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/sim/simulation.hpp>
#include <amc/sim/trajectory_log.hpp>

namespace {

using amc::JointVector;
using amc::Pose;
using amc::Vector3;

struct Args {
  std::uint64_t seed = 0;
  std::string out = ".";
  double fps = 30.0;
  double segment_time = 2.0;  // s per waypoint move
};

Args parseArgs(int argc, char** argv) {
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    const auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw std::runtime_error("missing value for " + key);
      return argv[++i];
    };
    if (key == "--seed") {
      a.seed = std::stoull(next());
    } else if (key == "--out") {
      a.out = next();
    } else if (key == "--fps") {
      a.fps = std::stod(next());
    } else if (key == "--segment-time") {
      a.segment_time = std::stod(next());
    } else {
      throw std::runtime_error("unknown argument " + key +
                               " (use --seed N --out DIR --fps F --segment-time T)");
    }
  }
  return a;
}

// Tool pose at `point`, tool z axis pointing down (world -z), tool x along world x.
Pose topDown(const Vector3& point) {
  Pose p = Pose::Identity();
  p.linear() << 1, 0, 0, 0, -1, 0, 0, 0, -1;
  p.translation() = point;
  return p;
}

// Non-singular, in-limit IK solution closest to `reference` (2*pi copies considered).
bool ikNear(const amc::RobotModel& robot, const amc::UrAnalyticIk& ik, const Pose& target,
            const JointVector& reference, JointVector& out) {
  double best = 1e300;
  for (const amc::IkSolution& s : ik.solve(target)) {
    if (s.singular != 0 || !s.within_limits) continue;
    const JointVector q = amc::nearestEquivalent(robot, s.q, reference);
    const double d = (q - reference).norm();
    if (d < best) {
      best = d;
      out = q;
    }
  }
  return best < 1e300;
}

// True if any arm body other than the base (which sits on the pedestal) is in contact with a
// body outside the arm: pedestal, pallet, boxes, table, obstacle or floor.
bool armTouchesCell(const amc::sim::Simulation& sim) {
  const mjModel& m = sim.model();
  const mjData& d = sim.data();
  const int base = sim.robot().mjBaseBodyId();
  const auto in_arm = [&](int body) { return m.body_rootid[body] == m.body_rootid[base]; };
  for (int c = 0; c < static_cast<int>(d.ncon); ++c) {
    const int b1 = m.geom_bodyid[d.contact[c].geom[0]];
    const int b2 = m.geom_bodyid[d.contact[c].geom[1]];
    const bool arm1 = in_arm(b1) && b1 != base;
    const bool arm2 = in_arm(b2) && b2 != base;
    if (arm1 != arm2 && !(in_arm(b1) && in_arm(b2))) return true;
  }
  return false;
}

void writeScenarioJson(const std::string& path, const amc::sim::Scenario& sc) {
  std::ofstream f(path);
  if (!f) throw std::runtime_error("cannot write " + path);
  f.precision(6);
  f << "{\n  \"seed\": " << sc.config.seed << ",\n  \"n_boxes\": " << sc.boxes.size()
    << ",\n  \"redraws\": " << sc.redraws << ",\n  \"reach_m\": " << sc.config.reach
    << ",\n  \"boxes\": [\n";
  for (std::size_t i = 0; i < sc.boxes.size(); ++i) {
    const amc::sim::BoxSpec& b = sc.boxes[i];
    const Vector3 p = b.pose.translation();
    const Vector3 top = b.topCenter();
    const double reach = (top - sc.cell.shoulder_center).norm();
    f << "    {\"name\": \"" << b.name << "\", \"column\": " << b.column
      << ", \"layer\": " << b.layer << ", \"size_m\": [" << b.size.x() << ", " << b.size.y() << ", "
      << b.size.z() << "], \"mass_kg\": " << b.mass << ", \"position_m\": [" << p.x() << ", "
      << p.y() << ", " << p.z() << "], \"grasp_distance_from_shoulder_m\": " << reach << "}"
      << (i + 1 < sc.boxes.size() ? "," : "") << "\n";
  }
  f << "  ]\n}\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Args args = parseArgs(argc, argv);
    std::filesystem::create_directories(args.out);
    const std::string tag = "seed" + std::to_string(args.seed);

    amc::sim::ScenarioConfig config;
    config.seed = args.seed;
    amc::sim::Simulation sim = amc::sim::Simulation::create(config);
    const amc::RobotModel& robot = sim.robot();
    const amc::UrAnalyticIk ik(robot);
    const amc::sim::Scenario& sc = sim.scenario();

    const std::string mjb = args.out + "/cell_" + tag + ".mjb";
    const std::string json = args.out + "/scenario_" + tag + ".json";
    const std::string csv = args.out + "/demo_" + tag + ".csv";
    sim.saveModelBinary(mjb);
    writeScenarioJson(json, sc);

    // Waypoints: home -> above the last box generated (top layer) -> home -> 30 cm above the
    // place table -> home. The pre-grasp height is the largest of 15/10/5/0 cm with an IK
    // solution (the reach rule only guarantees the grasp point itself).
    const JointVector home = amc::sim::homeConfiguration();
    const Vector3 place(-0.62, 0.0, -0.245 + 0.30);
    JointVector q_pick = home;
    JointVector q_place = home;
    double clearance = -1.0;
    for (const double c : {0.15, 0.10, 0.05, 0.0}) {
      if (ikNear(robot, ik, sc.boxes.back().topDownGrasp(c), home, q_pick)) {
        clearance = c;
        break;
      }
    }
    if (clearance < 0) throw std::runtime_error("no IK solution above the pick box");
    if (!ikNear(robot, ik, topDown(place), home, q_place)) {
      throw std::runtime_error("no IK solution above the place table");
    }
    std::printf("pick waypoint %.2f m above %s\n", clearance, sc.boxes.back().name.c_str());
    const std::vector<JointVector> waypoints = {home, q_pick, home, q_place, home};

    JointVector kp;
    JointVector kd;
    kp << 3000, 3000, 2000, 300, 300, 100;
    kd << 150, 150, 100, 15, 15, 5;

    sim.reset();
    amc::sim::TrajectoryCsvWriter log(csv, sim.model());
    const double dt = sim.timestep();
    const auto steps_per_segment = static_cast<int>(std::lround(args.segment_time / dt));
    const double settle_time = 1.0;
    const auto total_steps = static_cast<int>(waypoints.size() - 1) * steps_per_segment +
                             static_cast<int>(std::lround(settle_time / dt));
    const double log_period = 1.0 / args.fps;
    double next_log = 0.0;
    double max_error = 0.0;
    double max_tool_error = 0.0;
    int contact_steps = 0;  // steps with a contact between an arm link and anything else
    std::vector<Vector3> box_start;
    for (int i = 0; i < sim.numBoxes(); ++i)
      box_start.push_back(sim.boxPose(i).translation());

    const auto wall_start = std::chrono::steady_clock::now();
    for (int k = 0; k < total_steps; ++k) {
      // Quintic time scaling between consecutive waypoints; hold the last one.
      const int seg = std::min(k / steps_per_segment, static_cast<int>(waypoints.size()) - 2);
      const double s =
          std::min(1.0, static_cast<double>(k - seg * steps_per_segment) / steps_per_segment);
      const double h = s * s * s * (10 - 15 * s + 6 * s * s);
      const double hd = 30 * s * s * (1 - s) * (1 - s) / args.segment_time;
      const JointVector& a = waypoints[static_cast<std::size_t>(seg)];
      const JointVector& b = waypoints[static_cast<std::size_t>(seg) + 1];
      const JointVector q_ref = a + h * (b - a);
      const JointVector qd_ref = hd * (b - a);

      const JointVector q = sim.jointPositions();
      const JointVector tau =
          kp.cwiseProduct(q_ref - q) + kd.cwiseProduct(qd_ref - sim.jointVelocities());
      sim.setJointTorques(tau);
      if (sim.time() + 1e-12 >= next_log) {
        log.write(sim.data());
        next_log += log_period;
      }
      max_error = std::max(max_error, (q_ref - q).cwiseAbs().maxCoeff());
      max_tool_error = std::max(
          max_tool_error,
          (amc::toolPose(robot, q_ref).translation() - sim.toolPose().translation()).norm());
      sim.step();
      if (armTouchesCell(sim)) ++contact_steps;
    }
    log.write(sim.data());
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();

    double max_box_motion = 0.0;
    for (int i = 0; i < sim.numBoxes(); ++i) {
      max_box_motion =
          std::max(max_box_motion,
                   (sim.boxPose(i).translation() - box_start[static_cast<std::size_t>(i)]).norm());
    }
    const double final_error = (sim.jointPositions() - home).cwiseAbs().maxCoeff();

    std::printf("seed %llu: %d boxes (%d redraws), model nq=%d nv=%d nbody=%d\n",
                static_cast<unsigned long long>(args.seed), sim.numBoxes(), sc.redraws,
                static_cast<int>(sim.model().nq), static_cast<int>(sim.model().nv),
                static_cast<int>(sim.model().nbody));
    std::printf("simulated %.2f s in %d steps, wall %.2f s (%.1fx real time)\n", sim.time(),
                total_steps, wall, sim.time() / wall);
    std::printf("max joint tracking error %.4f rad, max TCP error %.4f m, final error %.5f rad\n",
                max_error, max_tool_error, final_error);
    std::printf("max box displacement %.4f m (stack should stay put)\n", max_box_motion);
    std::printf("steps with arm-to-cell contact: %d of %d\n", contact_steps, total_steps);
    std::printf("wrote %s (%d rows), %s, %s\n", csv.c_str(), log.rows(), mjb.c_str(), json.c_str());
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "demo_view: %s\n", e.what());
    return 1;
  }
}
