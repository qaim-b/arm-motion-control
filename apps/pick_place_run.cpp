// One planned M3 run, executed in MuJoCo: plan the whole pick-place sequence for a seeded
// kitchen (every grocery item from the counter onto the shelves), time it, track it with the M0
// joint PD controller, and write what the viewer exporter needs (viewer/FORMAT.md, section 2):
//
//   <out>/cell_seed<N>.mjb         hermetic compiled model (meshes embedded)
//   <out>/scenario_seed<N>.json    the grocery items (kind, size, mass)
//   <out>/run_seed<N>.csv          time + full qpos, every 1 ms simulation step
//   <out>/m0_pd_seed<N>.csv        signals: applied torque tau_j and tracking error e_j = q_ref - q
//   <out>/extras_seed<N>.json      planned path, one RRT-Connect tree, grasp and release events,
//                                  pick and place targets, measured errors, notes
//
// Usage: pick_place_run [--seed N] [--out DIR] [--tree K]
//   --tree K  show the RRT-Connect tree of the K-th item's transfer (pick order); default: the
//             largest tree among transfers to the lowest shelf level that needed the planner.
//
// Stand-ins, until the later milestones are merged:
// - Timing (M5 replaces it with TOPP-RA): the reference runs along the planned waypoints (the
//   collision-checked straight edges) with a quintic time scaling per run of edges, no joint
//   faster than kJointSpeed. A transit is split into runs at corners sharper than kMaxCorner,
//   where the reference comes to rest; a Cartesian segment is one run, the tool no faster than
//   kToolSpeed. Before a grasp or release the arm holds kSettle seconds, the
//   action happens, and it holds again.
// - Control (M6 replaces it): the M0 joint PD of apps/demo_view, no gravity compensation, so the
//   arm sags under gravity and the item's weight. Grasp and release switch the suction weld.
// The run reports what the simulation measured: tracking errors, contacts between the arm and
// anything but the item it handles, and where each item came to rest against its planned pose.

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/planning/pick_place.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>
#include <amc/sim/trajectory_log.hpp>

#include "scenario_json.hpp"

namespace {

using amc::JointVector;
using amc::Pose;
using amc::Vector3;
namespace planning = amc::planning;

constexpr double kJointSpeed = 1.6;   // rad/s, peak per joint (about half the UR5e's pi rad/s)
constexpr double kToolSpeed = 0.2;    // m/s, peak tool speed on a Cartesian segment
constexpr double kMinEdgeTime = 0.4;  // s
constexpr double kMaxCorner = 5.0 * 3.14159265358979 / 180.0;  // rad, sharper: stop there
constexpr double kMinCartesianTime = 0.6;
constexpr double kSettle = 0.2;  // s, hold before and after a grasp or release
constexpr double kStartHold = 0.5;
constexpr double kEndHold = 1.0;
constexpr double kQuinticPeak = 1.875;  // peak of d/ds (10 s^3 - 15 s^4 + 6 s^5)

struct Args {
  std::uint64_t seed = 0;
  std::string out = ".";
  int tree = -1;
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
    } else if (key == "--tree") {
      a.tree = std::stoi(next());
    } else {
      throw std::runtime_error("unknown argument " + key + " (use --seed N --out DIR --tree K)");
    }
  }
  return a;
}

// "cereal_box_00" -> "Cereal box 00" (the exporter labels bodies the same way).
std::string labelOf(const std::string& name) {
  std::string s = name;
  std::replace(s.begin(), s.end(), '_', ' ');
  if (!s.empty()) s[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(s[0])));
  return s;
}

// A piece of the reference: a polyline traversed by one quintic in arc length, or a hold (one
// point).
struct Piece {
  std::vector<JointVector> points;
  std::vector<double> cum;  // arc length at each point
  double t0 = 0;
  double duration = 0;
  int segment = -1;  // index into plan.segments, -1 for holds
};

struct Action {
  double t = 0;
  planning::SegmentAction kind = planning::SegmentAction::kNone;
  int box = -1;
};

class Reference {
 public:
  // A transit: split at every corner sharper than kMaxCorner; each run is one quintic, so the
  // reference stops at sharp corners and passes nearly straight ones at speed. The slowest
  // joint sets the time of a run.
  void addTransit(const std::vector<JointVector>& waypoints, int segment) {
    std::vector<JointVector> run{waypoints.front()};
    for (std::size_t k = 1; k < waypoints.size(); ++k) {
      run.push_back(waypoints[k]);
      const bool last = k + 1 == waypoints.size();
      if (last || cornerAngle(waypoints[k - 1], waypoints[k], waypoints[k + 1]) > kMaxCorner) {
        addPolyline(run, durationOf(run, kMinEdgeTime), segment);
        run = {waypoints[k]};
      }
    }
  }
  // A Cartesian segment: the tool speed sets the time, unless a joint would be too fast.
  void addCartesian(std::vector<JointVector> points, double tool_distance, int segment) {
    const double duration =
        std::max(durationOf(points, kMinCartesianTime), kQuinticPeak * tool_distance / kToolSpeed);
    addPolyline(std::move(points), duration, segment);
  }
  void addHold(const JointVector& q, double duration) {
    Piece p;
    p.points = {q};
    p.cum = {0.0};
    p.duration = duration;
    push(std::move(p));
  }
  [[nodiscard]] double end() const { return t_; }
  [[nodiscard]] const std::vector<Piece>& pieces() const { return pieces_; }

  // Reference position and velocity at time t; `cursor` advances monotonically.
  void evaluate(double t, std::size_t& cursor, JointVector& q, JointVector& qd) const {
    while (cursor + 1 < pieces_.size() && t >= pieces_[cursor].t0 + pieces_[cursor].duration)
      ++cursor;
    const Piece& p = pieces_[cursor];
    qd.setZero();
    if (p.points.size() == 1) {
      q = p.points.front();
      return;
    }
    const double s = std::clamp((t - p.t0) / p.duration, 0.0, 1.0);
    const double h = s * s * s * (10 - 15 * s + 6 * s * s);
    const double hd = 30 * s * s * (1 - s) * (1 - s) / p.duration;
    const double length = p.cum.back();
    const double arc = h * length;
    const auto it = std::upper_bound(p.cum.begin(), p.cum.end(), arc);
    const std::size_t k =
        std::min(static_cast<std::size_t>(std::max<std::ptrdiff_t>(it - p.cum.begin(), 1)) - 1,
                 p.points.size() - 2);
    const double edge = p.cum[k + 1] - p.cum[k];
    const JointVector dir =
        edge > 1e-12 ? JointVector((p.points[k + 1] - p.points[k]) / edge) : JointVector::Zero();
    q = p.points[k] + dir * std::clamp(arc - p.cum[k], 0.0, edge);
    qd = dir * (length * hd);
  }

 private:
  static double cornerAngle(const JointVector& a, const JointVector& b, const JointVector& c) {
    const JointVector u = b - a;
    const JointVector v = c - b;
    const double n = u.norm() * v.norm();
    return n < 1e-15 ? 0.0 : std::acos(std::clamp(u.dot(v) / n, -1.0, 1.0));
  }
  // Shortest quintic along the polyline with no joint above kJointSpeed: along the polyline a
  // joint moves at |direction_j| * total length * h'(s) / T, and h' peaks at kQuinticPeak.
  static double durationOf(const std::vector<JointVector>& points, double min_time) {
    double length = 0;
    double steepest = 0;  // largest |direction_j| over all edges and joints
    for (std::size_t k = 1; k < points.size(); ++k) {
      const JointVector d = points[k] - points[k - 1];
      const double n = d.norm();
      length += n;
      if (n > 1e-15) steepest = std::max(steepest, d.cwiseAbs().maxCoeff() / n);
    }
    return std::max(min_time, kQuinticPeak * length * steepest / kJointSpeed);
  }
  void addPolyline(std::vector<JointVector> points, double duration, int segment) {
    Piece p;
    p.points = std::move(points);
    p.cum.assign(p.points.size(), 0.0);
    for (std::size_t k = 1; k < p.points.size(); ++k)
      p.cum[k] = p.cum[k - 1] + (p.points[k] - p.points[k - 1]).norm();
    if (p.cum.back() < 1e-12) return;
    p.duration = duration;
    p.segment = segment;
    push(std::move(p));
  }
  void push(Piece p) {
    p.t0 = t_;
    t_ += p.duration;
    pieces_.push_back(std::move(p));
  }
  std::vector<Piece> pieces_;
  double t_ = 0;
};

void writeJointArray(std::ostream& f, const JointVector& q) {
  f << "[";
  for (int j = 0; j < 6; ++j)
    f << (j == 0 ? "" : ", ") << q[j];
  f << "]";
}

void writePose(std::ostream& f, const Pose& p) {
  const Eigen::Quaterniond q(p.linear());
  const Vector3 t = p.translation();
  f << "[" << t.x() << ", " << t.y() << ", " << t.z() << ", " << q.w() << ", " << q.x() << ", "
    << q.y() << ", " << q.z() << "]";
}

// v with `digits` digits after the point.
std::string fixed(double v, int digits) {
  std::ostringstream s;
  s << std::fixed << std::setprecision(digits) << v;
  return s.str();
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
    const amc::sim::Scenario& sc = sim.scenario();
    const amc::sim::CellCollisionModel cell = amc::sim::makeCellCollisionModel(sim.model(), sc);

    // ---- plan ----------------------------------------------------------------------------
    planning::PickPlaceOptions options;
    options.seed = args.seed;
    options.rrt.record_tree = true;
    const planning::PickPlacePlan plan =
        planning::planPickPlace(cell.checker, cell.box_ids, sc, options);
    if (!plan.success) throw std::runtime_error("planning failed: " + plan.failure);
    std::printf("planned %zu items in %.2f s: %zu segments, %d deferrals\n", plan.boxes.size(),
                plan.planning_time, plan.segments.size(), plan.deferrals);

    // ---- time it -------------------------------------------------------------------------
    Reference ref;
    std::vector<Action> actions;
    ref.addHold(options.start, kStartHold);
    std::vector<double> segment_start(plan.segments.size(), 0.0);
    std::vector<double> segment_end(plan.segments.size(), 0.0);
    for (std::size_t i = 0; i < plan.segments.size(); ++i) {
      const planning::PathSegment& s = plan.segments[i];
      segment_start[i] = ref.end();
      if (s.cartesian) {
        const double tool_distance = (amc::toolPose(robot, s.waypoints.back()).translation() -
                                      amc::toolPose(robot, s.waypoints.front()).translation())
                                         .norm();
        ref.addCartesian(s.waypoints, tool_distance, static_cast<int>(i));
      } else {
        ref.addTransit(s.waypoints, static_cast<int>(i));
      }
      if (s.action_at_end != planning::SegmentAction::kNone) {
        ref.addHold(s.waypoints.back(), kSettle);
        actions.push_back({ref.end(), s.action_at_end, s.box});
        ref.addHold(s.waypoints.back(), kSettle);
      }
      segment_end[i] = ref.end();
    }
    ref.addHold(plan.segments.back().waypoints.back(), kEndHold);
    {
      std::array<double, 7> time_by_kind{};
      std::array<int, 7> edges_by_kind{};
      for (const Piece& p : ref.pieces()) {
        if (p.segment < 0) continue;
        const auto kind =
            static_cast<std::size_t>(plan.segments[static_cast<std::size_t>(p.segment)].kind);
        time_by_kind[kind] += p.duration;
        edges_by_kind[kind] += 1;
      }
      std::printf("timed %.1f s:", ref.end());
      for (std::size_t k = 0; k < time_by_kind.size(); ++k) {
        std::printf(" %s %.1f s (%d runs)",
                    planning::toString(static_cast<planning::SegmentKind>(k)), time_by_kind[k],
                    edges_by_kind[k]);
      }
      std::printf("\n");
    }

    // Items' handling windows: from the start of their descent to the end of their retreat.
    const int n_items = static_cast<int>(sc.boxes.size());
    std::vector<double> handle_from(static_cast<std::size_t>(n_items), 0.0);
    std::vector<double> handle_to(static_cast<std::size_t>(n_items), 0.0);
    std::vector<int> descend_segment(static_cast<std::size_t>(n_items), -1);
    std::vector<int> place_segment(static_cast<std::size_t>(n_items), -1);
    for (std::size_t i = 0; i < plan.segments.size(); ++i) {
      const planning::PathSegment& s = plan.segments[i];
      if (s.box < 0) continue;
      const auto b = static_cast<std::size_t>(s.box);
      if (s.kind == planning::SegmentKind::kDescend) {
        handle_from[b] = segment_start[i];
        descend_segment[b] = static_cast<int>(i);
      }
      if (s.kind == planning::SegmentKind::kPlace) place_segment[b] = static_cast<int>(i);
      if (s.kind == planning::SegmentKind::kRetreat) handle_to[b] = segment_end[i];
    }

    // The tree to show: a transfer that needed the planner, preferably to the lowest level.
    int tree_box = -1;
    if (args.tree >= 0) {
      if (args.tree >= static_cast<int>(plan.boxes.size())) throw std::runtime_error("bad --tree");
      tree_box = args.tree;
    } else {
      for (int pass = 0; pass < 2 && tree_box < 0; ++pass) {
        std::size_t best = 0;
        for (std::size_t k = 0; k < plan.boxes.size(); ++k) {
          const planning::BoxPlan& b = plan.boxes[k];
          if (b.transfer.direct || b.transfer.tree.empty()) continue;
          if (pass == 0 && b.place_level != 0) continue;
          if (b.transfer.tree.size() > best) {
            best = b.transfer.tree.size();
            tree_box = static_cast<int>(k);
          }
        }
      }
    }

    // ---- write model and scenario ----------------------------------------------------------
    const std::string mjb = args.out + "/cell_" + tag + ".mjb";
    const std::string scenario_json = args.out + "/scenario_" + tag + ".json";
    const std::string log_csv = args.out + "/run_" + tag + ".csv";
    const std::string signals_csv = args.out + "/m0_pd_" + tag + ".csv";
    const std::string extras_json = args.out + "/extras_" + tag + ".json";
    sim.saveModelBinary(mjb);
    amc::apps::writeScenarioJson(scenario_json, sc);

    // ---- simulate -------------------------------------------------------------------------
    JointVector kp;
    JointVector kd;
    kp << 3000, 3000, 2000, 300, 300, 100;
    kd << 150, 150, 100, 15, 15, 5;

    sim.reset();
    const mjModel& m = sim.model();
    const mjData& d = sim.data();
    std::vector<int> item_body(static_cast<std::size_t>(n_items));
    for (int i = 0; i < n_items; ++i) {
      item_body[static_cast<std::size_t>(i)] =
          mj_name2id(&m, mjOBJ_BODY, sc.boxes[static_cast<std::size_t>(i)].name.c_str());
    }
    const int base = robot.mjBaseBodyId();
    const auto in_arm = [&](int body) {
      return m.body_rootid[body] == m.body_rootid[base] && body != base;
    };
    const auto body_name = [&](int body) {
      const char* n = mj_id2name(&m, mjOBJ_BODY, body);
      return std::string(n != nullptr ? n : "world");
    };

    amc::sim::TrajectoryCsvWriter log(log_csv, m);
    std::ofstream sig(signals_csv);
    if (!sig) throw std::runtime_error("cannot write " + signals_csv);
    sig << "time";
    for (const char* g : {"tau", "e"}) {
      for (int j = 0; j < 6; ++j)
        sig << "," << g << "_" << j;
    }
    sig << "\n";
    sig << std::setprecision(7);

    const double dt = sim.timestep();
    const auto total_steps = static_cast<long>(std::ceil(ref.end() / dt));
    std::size_t cursor = 0;
    std::size_t next_action = 0;
    std::vector<double> event_time(actions.size(), 0.0);
    double max_error = 0.0;
    double max_tool_error = 0.0;
    long arm_contact_steps = 0;
    long held_contact_steps = 0;
    std::set<std::string> arm_pairs;
    std::set<std::string> held_pairs;
    std::vector<Vector3> start_pos;
    for (int i = 0; i < n_items; ++i)
      start_pos.push_back(sim.boxPose(i).translation());
    double max_waiting_drift = 0.0;  // items still on the counter, before their turn
    std::string waiting_drift_item;

    const auto wall_start = std::chrono::steady_clock::now();
    JointVector q_ref;
    JointVector qd_ref;
    for (long k = 0; k < total_steps; ++k) {
      const double t = sim.time();
      while (next_action < actions.size() && t + 1e-9 >= actions[next_action].t) {
        const Action& a = actions[next_action];
        if (a.kind == planning::SegmentAction::kGrasp) {
          sim.attachBox(a.box);
        } else {
          sim.detachBox();
        }
        event_time[next_action] = t;
        ++next_action;
      }
      ref.evaluate(t, cursor, q_ref, qd_ref);
      const JointVector q = sim.jointPositions();
      const JointVector e = q_ref - q;
      const JointVector tau = kp.cwiseProduct(e) + kd.cwiseProduct(qd_ref - sim.jointVelocities());
      sim.setJointTorques(tau);
      log.write(d);
      sig << t;
      for (int j = 0; j < 6; ++j)
        sig << "," << tau[j];
      for (int j = 0; j < 6; ++j)
        sig << "," << e[j];
      sig << "\n";
      max_error = std::max(max_error, e.cwiseAbs().maxCoeff());
      max_tool_error = std::max(
          max_tool_error,
          (amc::toolPose(robot, q_ref).translation() - sim.toolPose().translation()).norm());
      sim.step();

      // Contacts after the step. The handled item is exempt from its descent to its retreat.
      const double t1 = sim.time();
      int active = -1;
      for (int i = 0; i < n_items; ++i) {
        const auto ii = static_cast<std::size_t>(i);
        if (t1 >= handle_from[ii] && t1 <= handle_to[ii]) active = item_body[ii];
      }
      const int held =
          sim.attachedBox() >= 0 ? item_body[static_cast<std::size_t>(sim.attachedBox())] : -1;
      const int piece_segment = ref.pieces()[cursor].segment;
      const bool transferring =
          piece_segment >= 0 && plan.segments[static_cast<std::size_t>(piece_segment)].kind ==
                                    planning::SegmentKind::kTransfer;
      bool arm_touch = false;
      bool held_touch = false;
      for (int c = 0; c < static_cast<int>(d.ncon); ++c) {
        const int b1 = m.geom_bodyid[d.contact[c].geom[0]];
        const int b2 = m.geom_bodyid[d.contact[c].geom[1]];
        const bool a1 = in_arm(b1);
        const bool a2 = in_arm(b2);
        if (a1 != a2 && (a1 ? b2 : b1) != active && (a1 ? b2 : b1) != base) {
          arm_touch = true;
          arm_pairs.insert(body_name(a1 ? b1 : b2) + " - " + body_name(a1 ? b2 : b1));
        }
        if (transferring && held >= 0 && (b1 == held) != (b2 == held)) {
          const int other = b1 == held ? b2 : b1;
          if (!in_arm(other)) {
            held_touch = true;
            held_pairs.insert(body_name(held) + " - " + body_name(other));
          }
        }
      }
      if (arm_touch) ++arm_contact_steps;
      if (held_touch) ++held_contact_steps;
      for (int i = 0; i < n_items; ++i) {
        const auto ii = static_cast<std::size_t>(i);
        if (t1 >= handle_from[ii]) continue;
        const double drift = (sim.boxPose(i).translation() - start_pos[ii]).norm();
        if (drift > max_waiting_drift) {
          max_waiting_drift = drift;
          waiting_drift_item = sc.boxes[ii].name;
        }
      }
    }
    log.write(d);
    sig.close();
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();

    // Where each item came to rest, against its planned shelf pose.
    double max_place_error = 0.0;
    std::string place_error_item;
    for (const planning::BoxPlan& b : plan.boxes) {
      const double err = (sim.boxPose(b.box).translation() - b.place_pose.translation()).norm();
      if (err > max_place_error) {
        max_place_error = err;
        place_error_item = sc.boxes[static_cast<std::size_t>(b.box)].name;
      }
    }

    // ---- extras ---------------------------------------------------------------------------
    std::ofstream f(extras_json);
    if (!f) throw std::runtime_error("cannot write " + extras_json);
    f << std::setprecision(8);
    f << "{\n\"events\": [\n";
    bool first = true;
    for (std::size_t i = 0; i < actions.size(); ++i) {
      const bool grasp = actions[i].kind == planning::SegmentAction::kGrasp;
      f << (first ? "" : ",\n") << "  {\"t\": " << event_time[i] << ", \"kind\": \""
        << (grasp ? "grasp" : "release") << "\", \"item\": \""
        << sc.boxes[static_cast<std::size_t>(actions[i].box)].name << "\", \"label\": \""
        << (grasp ? "Grasp" : "Release") << "\"}";
      first = false;
    }
    double tree_t0 = 0;
    std::string tree_item;
    if (tree_box >= 0) {
      const planning::BoxPlan& b = plan.boxes[static_cast<std::size_t>(tree_box)];
      tree_item = sc.boxes[static_cast<std::size_t>(b.box)].name;
      for (std::size_t i = 0; i < plan.segments.size(); ++i) {
        if (plan.segments[i].box == b.box &&
            plan.segments[i].kind == planning::SegmentKind::kTransfer) {
          tree_t0 = segment_start[i];
          f << (first ? "" : ",\n") << "  {\"t\": " << segment_start[i]
            << ", \"kind\": \"note\", \"label\": \"Transfer with the RRT-Connect tree shown\", "
               "\"item\": \""
            << tree_item << "\", \"t_end\": " << segment_end[i] << "}";
          first = false;
        }
      }
    }
    f << "\n],\n\"targets\": [\n";
    first = true;
    for (const planning::BoxPlan& b : plan.boxes) {
      const auto bi = static_cast<std::size_t>(b.box);
      const std::string label = labelOf(sc.boxes[bi].name);
      const int ds = descend_segment[bi];
      const int ps = place_segment[bi];
      if (ds >= 0) {
        f << (first ? "" : ",\n") << "  {\"kind\": \"pick\", \"label\": \"" << label
          << " pick\", \"pose\": ";
        writePose(
            f, amc::toolPose(robot, plan.segments[static_cast<std::size_t>(ds)].waypoints.back()));
        f << "}";
        first = false;
      }
      if (ps >= 0) {
        f << ",\n  {\"kind\": \"place\", \"label\": \"" << label << " on shelf level "
          << b.place_level << "\", \"pose\": ";
        writePose(
            f, amc::toolPose(robot, plan.segments[static_cast<std::size_t>(ps)].waypoints.back()));
        f << "}";
      }
    }
    f << "\n],\n\"annotations\": [\n"
      << "  {\"label\": \"Max TCP tracking error\", \"value\": " << max_tool_error
      << ", \"unit\": \"m\"},\n"
      << "  {\"label\": \"Max item rest error vs plan\", \"value\": " << max_place_error
      << ", \"unit\": \"m\"}\n],\n";
    if (tree_box >= 0) {
      const planning::BoxPlan& b = plan.boxes[static_cast<std::size_t>(tree_box)];
      f << "\"tree\": {\"edges\": [\n";
      for (std::size_t i = 0; i < b.transfer.tree.size(); ++i) {
        const planning::TreeEdge& e = b.transfer.tree[i];
        f << (i == 0 ? "" : ",\n") << "  [" << e.tree;
        for (int j = 0; j < 6; ++j)
          f << ", " << e.parent[j];
        for (int j = 0; j < 6; ++j)
          f << ", " << e.child[j];
        f << "]";
      }
      f << "\n], \"source\": \"RRT-Connect, transfer of " << tree_item << " to shelf level "
        << b.place_level << ", sequencer seed " << args.seed << ", " << b.transfer.tree_nodes
        << " nodes in both trees, " << b.transfer.iterations << " iterations\"},\n";
    }
    f << "\"path\": {\"waypoints\": [\n";
    first = true;
    const JointVector* last = nullptr;
    for (const planning::PathSegment& s : plan.segments) {
      for (const JointVector& q : s.waypoints) {
        if (last != nullptr && (q - *last).norm() < 1e-12) continue;
        f << (first ? "  " : ",\n  ");
        writeJointArray(f, q);
        first = false;
        last = &q;
      }
    }
    f << "\n], \"source\": \"planPickPlace, seed " << args.seed << ": " << plan.segments.size()
      << " segments; transits by RRT-Connect then shortcuts, descents, lifts and retreats as "
         "straight tool lines\"},\n";
    f << "\"notes\": [\n"
      << "  \"Plan: M3 pick-place sequencer (planning time " << fixed(plan.planning_time, 2)
      << " s, " << plan.deferrals
      << " deferrals). Every item from the counter onto a shelf spot it fits.\",\n"
      << "  \"Timing is a stand-in until M5: each transit is timed as a "
         "quintic along the planned waypoints per run of nearly straight edges (stopping at "
         "corners sharper than 5 degrees), no joint faster than 1.6 rad/s; each Cartesian "
         "segment is one quintic, the tool no faster than 0.2 m/s; 0.2 s holds around grasp and "
         "release. Not time-optimal.\",\n"
      << "  \"Control is a stand-in until M6: the M0 joint PD (kp 3000 3000 2000 300 300 100, kd "
         "150 150 100 15 15 5) at 1 kHz, no gravity compensation, so the arm sags under gravity "
         "and the item's weight. Suction is a MuJoCo weld switched on and off at the events.\",\n"
      << "  \"Measured in the simulation: max joint tracking error " << fixed(max_error, 4)
      << " rad; steps with the arm touching anything but the handled "
      << "item: " << arm_contact_steps << "; steps with the held item touching anything during "
      << "transfers: " << held_contact_steps << ".\"";
    if (tree_box >= 0) {
      f << ",\n  \"The tree layer shows the transfer of " << tree_item
        << " (from t = " << fixed(tree_t0, 1) << " s).\"";
    }
    f << "\n]\n}\n";
    f.close();

    std::printf("simulated %.2f s in %ld steps, wall %.2f s (%.1fx real time)\n", sim.time(),
                total_steps, wall, sim.time() / wall);
    std::printf("max joint tracking error %.4f rad, max TCP error %.4f m\n", max_error,
                max_tool_error);
    std::printf("steps with the arm touching anything but the handled item: %ld\n",
                arm_contact_steps);
    for (const std::string& p : arm_pairs)
      std::printf("  %s\n", p.c_str());
    std::printf("steps with the held item touching anything during transfers: %ld\n",
                held_contact_steps);
    for (const std::string& p : held_pairs)
      std::printf("  %s\n", p.c_str());
    std::printf("max drift of items waiting on the counter: %.4f m (%s)\n", max_waiting_drift,
                waiting_drift_item.c_str());
    std::printf("max item rest error vs planned shelf pose: %.4f m (%s)\n", max_place_error,
                place_error_item.c_str());
    for (const planning::BoxPlan& b : plan.boxes) {
      const auto bi = static_cast<std::size_t>(b.box);
      std::printf("  %-16s level %d spot %d  rest error %.4f m\n", sc.boxes[bi].name.c_str(),
                  b.place_level, b.place_spot,
                  (sim.boxPose(b.box).translation() - b.place_pose.translation()).norm());
    }
    if (tree_box >= 0) {
      std::printf("tree: transfer of %s, %zu edges\n", tree_item.c_str(),
                  plan.boxes[static_cast<std::size_t>(tree_box)].transfer.tree.size());
    }
    std::printf("wrote %s (%d rows), %s, %s, %s, %s\n", log_csv.c_str(), log.rows(),
                signals_csv.c_str(), extras_json.c_str(), mjb.c_str(), scenario_json.c_str());
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "pick_place_run: %s\n", e.what());
    return 1;
  }
}
