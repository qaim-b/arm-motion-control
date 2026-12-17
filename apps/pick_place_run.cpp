// One planned run, executed in MuJoCo: plan the whole pick-place sequence for a seeded kitchen
// (every grocery item from the counter onto the shelves), time it, track it with a joint
// controller on the simulated arm, and write what the viewer exporter needs (viewer/FORMAT.md,
// section 2):
//
//   <out>/cell_seed<N>.mjb             hermetic compiled model of the plant (meshes embedded)
//   <out>/scenario_seed<N>.json        the grocery items (kind, size, mass)
//   <out>/run_seed<N>.csv              time + full qpos, every 1 ms simulation step
//   <out>/<controller>_seed<N>.csv     signals: applied torque tau_j and tracking error
//                                      e_j = q_ref - q (true q)
//   <out>/extras_seed<N>.json          planned path, one RRT-Connect tree, grasp and release
//                                      events, pick and place targets, joint speed limits,
//                                      measured errors, notes
//
// Usage: pick_place_run [--seed N] [--out DIR] [--tree K] [--timing toppra|quintic]
//                       [--controller computed-torque|pd-gravity|m0-pd] [--plant realistic|ideal]
//                       [--grid N] [--knot-stages M]
//                       [--kitchen FILE|standard --fetch NAME[,NAME...]|all] [--tag TAG]
//   --kitchen, --fetch  the kitchen helper (sim/kitchen.hpp, planning/fetch.hpp): the items of a
//             fixed kitchen stand on their shelf spots, and the run fetches the named items one
//             after the other to the handover spots on the counter (planFetch, each from the
//             world the previous fetches left, so the handover spots fill up in order; for
//             independent trials, run once per item). Files are tagged --tag (default
//             "kitchen") instead of seed<N>. Every fetched item gets a "fetch:" line with its
//             verdict (see kFetch*), and the exit code is 3 if any item failed.
//   --tree K  show the RRT-Connect tree of the K-th item's transfer (pick order); default: the
//             largest tree among transfers to the lowest shelf level that needed the planner.
//   --grid N, --knot-stages M  TOPP-RA grid: SplinePath::knotGrid(N, M), defaults 1000 and 16;
//             M = 0 gives the uniform grid of N stages instead (for comparison only).
//   Defaults: --timing toppra --controller computed-torque --plant realistic.
//   The stand-in run from before M5/M6: --timing quintic --controller m0-pd --plant ideal.
//
// Timing
// - toppra (M5): every planned segment becomes one C2 cubic spline through its waypoints
//   (trajectory::SplinePath), timed by TOPP-RA from rest to rest on a grid through the spline's
//   knots (SplinePath::knotGrid: a uniform grid misses the curvature peaks where shortcutting
//   left waypoints close together, and the timing then breaks the limits). The spline leaves the
//   planner's straight, collision-checked edges between waypoints, so it is re-checked in the
//   segment's own scene (planning::sceneChecker, 1 mm samples): it must stay as clear as the plan,
//   i.e. its smallest clearance must be at least min(planner margin, the waypoint polyline's own
//   smallest clearance). If not, the edges are subdivided (kSubdivide) so the spline hugs them
//   more closely; if no subdivision passes, the segment is timed edge by edge, each edge a
//   straight line from rest to rest (exactly the planner's edges). Limits: joint speed and
//   acceleration from trajectory::KinematicLimits::ur5e(), and kTorqueLimitScale of the motor
//   torque limits through the M4 dynamics model, which carries the held item (its mass and size
//   from the scenario, a solid box at the planned grasp) on lift, transfer and place segments.
// - quintic (the stand-in from before M5): the reference runs along the planned waypoints with a
//   quintic time scaling per run of edges, no joint faster than kJointSpeed. A transit is split
//   into runs at corners sharper than kMaxCorner, where the reference comes to rest; a Cartesian
//   segment is one run, the tool no faster than kToolSpeed.
// Either way, before a grasp or release the arm holds kSettle seconds, the action happens (the
// suction weld is switched), and it holds again.
//
// Control
// - computed-torque (M6): tau = RNEA(q, qd, qdd_ref + wn^2 e + 2 zeta wn ed) in the controller's
//   own M4 model, wn = kNaturalFrequency, zeta = 1. The held item's mass and inertia (from the
//   scenario, at the planned grasp) are set on that model at the grasp and cleared at release.
// - pd-gravity (M6): tau = Kp e + Kd ed + g(q), Kp and Kd for the same wn at the home inertia,
//   gravity with the held item, as above.
// - m0-pd (the stand-in from before M6): the M0 joint PD of apps/demo_view, no gravity
//   compensation.
//
// Plant
// - realistic (M6, sim::Plant): joint Coulomb friction and viscous damping the controller does
//   not model, torque saturation, encoder noise and quantisation, a one-cycle command delay. The
//   controller sees only the encoder; velocity is a filtered difference (VelocityEstimator).
// - ideal: none of those, and the controller reads the true joint positions and velocities.
// Contacts are on in both. The run reports what the simulation measured: tracking errors against
// the true state, torque use, contacts between the arm and anything but the item it handles,
// contacts of the held item, and where each item came to rest against its planned pose.

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <amc/collision/path_check.hpp>
#include <amc/control/joint_controllers.hpp>
#include <amc/control/velocity_estimator.hpp>
#include <amc/dynamics/dynamics_model.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/planning/fetch.hpp>
#include <amc/planning/pick_place.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/kitchen.hpp>
#include <amc/sim/plant.hpp>
#include <amc/sim/simulation.hpp>
#include <amc/sim/trajectory_log.hpp>
#include <amc/trajectory/spline_path.hpp>
#include <amc/trajectory/toppra.hpp>
#include <amc/trajectory/trajectory.hpp>

#include "scenario_json.hpp"

namespace {

using amc::JointVector;
using amc::Pose;
using amc::Vector3;
namespace planning = amc::planning;
namespace trajectory = amc::trajectory;
namespace dynamics = amc::dynamics;
namespace control = amc::control;

// Quintic stand-in timing.
constexpr double kJointSpeed = 1.6;   // rad/s, peak per joint (about half the UR5e's pi rad/s)
constexpr double kToolSpeed = 0.2;    // m/s, peak tool speed on a Cartesian segment
constexpr double kMinEdgeTime = 0.4;  // s
constexpr double kMaxCorner = 5.0 * 3.14159265358979 / 180.0;  // rad, sharper: stop there
constexpr double kMinCartesianTime = 0.6;
constexpr double kQuinticPeak = 1.875;  // peak of d/ds (10 s^3 - 15 s^4 + 6 s^5)
// Both timings.
constexpr double kSettle = 0.2;  // s, hold before and after a grasp or release
constexpr double kStartHold = 0.5;
constexpr double kEndHold = 1.0;
// TOPP-RA timing (M5).
constexpr double kTorqueLimitScale = 0.9;  // headroom for feedback (docs/notes/M6-control.md)
constexpr std::array<double, 4> kSubdivide{0.2, 0.1, 0.05, 0.025};  // rad, edge pieces
constexpr double kCheckResolution = 1e-3;  // m, displacement bound between check samples
// Control (M6 gains).
constexpr double kNaturalFrequency = 80.0;  // rad/s
constexpr double kDampingRatio = 1.0;
constexpr double kVelocityCutoff = 100.0;  // Hz
// Kitchen fetch verdict: the item must end released, upright and near its planned handover
// pose. 1 cm leaves room for the 2 mm drop and the small slide of a box set down on a counter.
constexpr double kFetchMaxRestError = 0.01;  // m, item centre vs planned handover pose
constexpr double kFetchMaxTilt = 5.0;        // deg, item z axis from vertical

enum class Timing : std::uint8_t { kToppra, kQuintic };
enum class ControllerKind : std::uint8_t { kComputedTorque, kPdGravity, kM0Pd };
enum class PlantKind : std::uint8_t { kRealistic, kIdeal };

struct Args {
  std::uint64_t seed = 0;
  std::string out = ".";
  int tree = -1;
  int grid = 1000;       // TOPP-RA stages (knotGrid intervals)
  int knot_stages = 16;  // knotGrid min_stages; 0: uniform grid
  Timing timing = Timing::kToppra;
  ControllerKind controller = ControllerKind::kComputedTorque;
  PlantKind plant = PlantKind::kRealistic;
  std::string kitchen;             // kitchen file, "" = seeded scenario
  std::vector<std::string> fetch;  // item names, or {"all"}
  std::string tag;
};

const char* toString(Timing t) {
  return t == Timing::kToppra ? "toppra" : "quintic";
}
const char* toString(ControllerKind c) {
  switch (c) {
    case ControllerKind::kComputedTorque:
      return "computed-torque";
    case ControllerKind::kPdGravity:
      return "pd-gravity";
    case ControllerKind::kM0Pd:
      return "m0-pd";
  }
  return "?";
}
const char* toString(PlantKind p) {
  return p == PlantKind::kRealistic ? "realistic" : "ideal";
}
// File-name stem of the signals file.
const char* fileStem(ControllerKind c) {
  switch (c) {
    case ControllerKind::kComputedTorque:
      return "computed_torque";
    case ControllerKind::kPdGravity:
      return "pd_gravity";
    case ControllerKind::kM0Pd:
      return "m0_pd";
  }
  return "?";
}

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
    } else if (key == "--grid") {
      a.grid = std::stoi(next());
      if (a.grid < 1) throw std::runtime_error("--grid must be >= 1");
    } else if (key == "--knot-stages") {
      a.knot_stages = std::stoi(next());
      if (a.knot_stages < 0) throw std::runtime_error("--knot-stages must be >= 0");
    } else if (key == "--kitchen") {
      a.kitchen = next();
      if (a.kitchen == "standard") a.kitchen = amc::sim::standardKitchenPath();
    } else if (key == "--fetch") {
      std::stringstream ss(next());
      std::string item;
      while (std::getline(ss, item, ','))
        if (!item.empty()) a.fetch.push_back(item);
    } else if (key == "--tag") {
      a.tag = next();
    } else if (key == "--tree") {
      a.tree = std::stoi(next());
    } else if (key == "--timing") {
      const std::string v = next();
      if (v == "toppra") {
        a.timing = Timing::kToppra;
      } else if (v == "quintic") {
        a.timing = Timing::kQuintic;
      } else {
        throw std::runtime_error("--timing must be toppra or quintic");
      }
    } else if (key == "--controller") {
      const std::string v = next();
      if (v == "computed-torque") {
        a.controller = ControllerKind::kComputedTorque;
      } else if (v == "pd-gravity") {
        a.controller = ControllerKind::kPdGravity;
      } else if (v == "m0-pd") {
        a.controller = ControllerKind::kM0Pd;
      } else {
        throw std::runtime_error("--controller must be computed-torque, pd-gravity or m0-pd");
      }
    } else if (key == "--plant") {
      const std::string v = next();
      if (v == "realistic") {
        a.plant = PlantKind::kRealistic;
      } else if (v == "ideal") {
        a.plant = PlantKind::kIdeal;
      } else {
        throw std::runtime_error("--plant must be realistic or ideal");
      }
    } else {
      throw std::runtime_error(
          "unknown argument " + key +
          " (use --seed N --out DIR --tree K --timing T --controller C "
          "--plant P --grid N --knot-stages M --kitchen F --fetch A,B --tag T)");
    }
  }
  if (a.kitchen.empty() != a.fetch.empty()) {
    throw std::runtime_error("--kitchen and --fetch go together");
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

// A piece of the reference: a hold (one point), a polyline traversed by one quintic in arc
// length, or a TOPP-RA-timed spline.
struct Piece {
  enum class Kind : std::uint8_t { kHold, kQuintic, kTimed };
  Kind kind = Kind::kHold;
  std::vector<JointVector> points;               // hold: one point; quintic: the polyline
  std::vector<double> cum;                       // quintic: arc length at each point
  std::unique_ptr<trajectory::SplinePath> path;  // timed
  std::unique_ptr<trajectory::TimedPath> timed;  // timed, points into *path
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
  // Quintic stand-in. A transit: split at every corner sharper than kMaxCorner; each run is one
  // quintic, so the reference stops at sharp corners and passes nearly straight ones at speed.
  // The slowest joint sets the time of a run.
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
  // Quintic stand-in. A Cartesian segment: the tool speed sets the time, unless a joint would be
  // too fast.
  void addCartesian(std::vector<JointVector> points, double tool_distance, int segment) {
    const double duration =
        std::max(durationOf(points, kMinCartesianTime), kQuinticPeak * tool_distance / kToolSpeed);
    addPolyline(std::move(points), duration, segment);
  }
  // TOPP-RA: a spline with its time-optimal parameterisation.
  void addTimed(std::unique_ptr<trajectory::SplinePath> path,
                trajectory::PathParameterization parameterization, int segment) {
    Piece p;
    p.kind = Piece::Kind::kTimed;
    p.path = std::move(path);
    p.timed = std::make_unique<trajectory::TimedPath>(*p.path, std::move(parameterization));
    p.duration = p.timed->duration();
    p.segment = segment;
    push(std::move(p));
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

  // Reference q, qd, qdd at time t; `cursor` advances monotonically. out.tau is left zero.
  void evaluate(double t, std::size_t& cursor, trajectory::TrajectoryPoint& out) const {
    while (cursor + 1 < pieces_.size() && t >= pieces_[cursor].t0 + pieces_[cursor].duration)
      ++cursor;
    const Piece& p = pieces_[cursor];
    out.t = t;
    out.qd.setZero();
    out.qdd.setZero();
    out.tau.setZero();
    if (p.kind == Piece::Kind::kTimed) {
      trajectory::TrajectoryPoint local;
      p.timed->evaluate(t - p.t0, local);
      out.q = local.q;
      out.qd = local.qd;
      out.qdd = local.qdd;
      return;
    }
    if (p.points.size() == 1) {
      out.q = p.points.front();
      return;
    }
    const double s = std::clamp((t - p.t0) / p.duration, 0.0, 1.0);
    const double h = s * s * s * (10 - 15 * s + 6 * s * s);
    const double hd = 30 * s * s * (1 - s) * (1 - s) / p.duration;
    const double hdd = 60 * s * (1 - s) * (1 - 2 * s) / (p.duration * p.duration);
    const double length = p.cum.back();
    const double arc = h * length;
    const auto it = std::upper_bound(p.cum.begin(), p.cum.end(), arc);
    const std::size_t k =
        std::min(static_cast<std::size_t>(std::max<std::ptrdiff_t>(it - p.cum.begin(), 1)) - 1,
                 p.points.size() - 2);
    const double edge = p.cum[k + 1] - p.cum[k];
    const JointVector dir =
        edge > 1e-12 ? JointVector((p.points[k + 1] - p.points[k]) / edge) : JointVector::Zero();
    out.q = p.points[k] + dir * std::clamp(arc - p.cum[k], 0.0, edge);
    out.qd = dir * (length * hd);
    // Within a run the polyline's corners are below kMaxCorner; their kinks are not in qdd.
    out.qdd = dir * (length * hdd);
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
    p.kind = Piece::Kind::kQuintic;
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

// How the TOPP-RA paths were made (see the file comment).
struct SmoothingStats {
  int spline = 0;      // segments: spline through the planner's waypoints passed the re-check
  int subdivided = 0;  // passed after subdividing the edges
  int edge_by_edge = 0;
  double min_clearance = std::numeric_limits<double>::infinity();  // over the timed paths, m
  long samples = 0;
};

std::vector<JointVector> subdivide(const std::vector<JointVector>& w, double spacing) {
  std::vector<JointVector> out{w.front()};
  for (std::size_t k = 1; k < w.size(); ++k) {
    const JointVector d = w[k] - w[k - 1];
    const int n = std::max(1, static_cast<int>(std::ceil(d.norm() / spacing)));
    for (int i = 1; i <= n; ++i)
      out.emplace_back(w[k - 1] + d * (static_cast<double>(i) / static_cast<double>(n)));
  }
  return out;
}

// The paths TOPP-RA times for one segment: one spline, or one straight spline per edge.
std::vector<std::unique_ptr<trajectory::SplinePath>> smoothSegment(
    const std::vector<JointVector>& waypoints, const amc::collision::CollisionChecker& checker,
    double margin, SmoothingStats& stats) {
  std::vector<JointVector> w;
  for (const JointVector& q : waypoints) {
    if (w.empty() || (q - w.back()).norm() > 1e-9) w.push_back(q);
  }
  std::vector<std::unique_ptr<trajectory::SplinePath>> out;
  if (w.size() < 2) return out;
  amc::collision::PathCheckOptions o;
  o.resolution = kCheckResolution;
  o.compute_clearance = true;
  const amc::collision::PathCheckResult poly = amc::collision::checkPath(checker, w, o);
  const double required = std::min(margin, poly.min_clearance);
  for (std::size_t attempt = 0; attempt <= kSubdivide.size(); ++attempt) {
    auto path = std::make_unique<trajectory::SplinePath>(
        attempt == 0 ? w : subdivide(w, kSubdivide[attempt - 1]));
    const amc::collision::PathCheckResult r = amc::collision::checkPath(
        checker, [&path](double s) { return path->q(s); }, 0.0, path->sEnd(), o);
    if (r.min_clearance >= required) {
      ++(attempt == 0 ? stats.spline : stats.subdivided);
      stats.min_clearance = std::min(stats.min_clearance, r.min_clearance);
      stats.samples += r.samples;
      out.push_back(std::move(path));
      return out;
    }
  }
  ++stats.edge_by_edge;
  stats.min_clearance = std::min(stats.min_clearance, poly.min_clearance);
  stats.samples += poly.samples;
  for (std::size_t k = 1; k < w.size(); ++k) {
    const std::array<JointVector, 2> edge{w[k - 1], w[k]};
    out.push_back(std::make_unique<trajectory::SplinePath>(edge));
  }
  return out;
}

// The stand-in joint PD of M0 (apps/demo_view): no model, no gravity compensation.
class M0PdController final : public control::JointController {
 public:
  M0PdController() {
    kp_ << 3000, 3000, 2000, 300, 300, 100;
    kd_ << 150, 150, 100, 15, 15, 5;
  }
  [[nodiscard]] const char* name() const noexcept override { return "m0_pd"; }
  void compute(const trajectory::TrajectoryPoint& reference, const JointVector& q,
               const JointVector& qd, JointVector& tau) noexcept override {
    const JointVector e = reference.q - q;
    tau = kp_.cwiseProduct(e) + kd_.cwiseProduct(reference.qd - qd);
  }

 private:
  JointVector kp_;
  JointVector kd_;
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

// "[a, b, c]" with `digits` significant digits.
std::string list(const JointVector& v, int digits = 3) {
  std::ostringstream s;
  s << std::setprecision(digits) << "[";
  for (int j = 0; j < 6; ++j)
    s << (j == 0 ? "" : ", ") << v[j];
  s << "]";
  return s.str();
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Args args = parseArgs(argc, argv);
    std::filesystem::create_directories(args.out);
    const bool kitchen_mode = !args.kitchen.empty();
    const std::string tag = !args.tag.empty() ? args.tag
                            : kitchen_mode    ? std::string("kitchen")
                                              : "seed" + std::to_string(args.seed);
    std::printf("config: timing %s, controller %s, plant %s, TOPP-RA grid %d, knot stages %d\n",
                toString(args.timing), toString(args.controller), toString(args.plant), args.grid,
                args.knot_stages);

    amc::sim::ScenarioConfig config;
    config.seed = args.seed;
    amc::sim::PlantOptions plant_options = args.plant == PlantKind::kIdeal
                                               ? amc::sim::PlantOptions::ideal()
                                               : amc::sim::PlantOptions{};
    plant_options.contacts = true;
    amc::sim::Kitchen kitchen;
    if (kitchen_mode) kitchen = amc::sim::loadKitchen(args.kitchen);
    amc::sim::Plant plant(
        kitchen_mode ? amc::sim::Simulation::create(kitchen) : amc::sim::Simulation::create(config),
        plant_options);
    amc::sim::Simulation& sim = plant.simulation();
    const amc::RobotModel& robot = sim.robot();
    const amc::sim::Scenario& sc = sim.scenario();
    const amc::sim::CellCollisionModel cell = amc::sim::makeCellCollisionModel(sim.model(), sc);
    const dynamics::DynamicsModel nominal(robot);  // armature from the file; no damping there
    const trajectory::KinematicLimits limits = trajectory::KinematicLimits::ur5e();
    const JointVector tau_max = robot.torqueLimits();

    // ---- plan ----------------------------------------------------------------------------
    planning::PickPlaceOptions options;
    options.seed = args.seed;
    options.rrt.record_tree = true;
    planning::PickPlacePlan plan;
    if (!kitchen_mode) {
      plan = planning::planPickPlace(cell.checker, cell.box_ids, sc, options);
    } else {
      // One fetch after the other, each planned in the world the previous ones left: fetched
      // items stand at their handover poses. Each fetch's scenes are relative to that world, so
      // the world is merged into them (sceneChecker applies removals, then placements).
      std::vector<int> items;
      for (const std::string& name : args.fetch) {
        if (name == "all") {
          for (int i = 0; i < static_cast<int>(kitchen.items.size()); ++i)
            items.push_back(i);
          continue;
        }
        const int i = amc::sim::findItem(kitchen, name);
        if (i < 0) throw std::runtime_error("no item '" + name + "' in " + args.kitchen);
        items.push_back(i);
      }
      planning::SceneState world;
      plan.success = true;
      for (const int item : items) {
        const amc::collision::CollisionChecker base =
            planning::sceneChecker(cell.checker, cell.box_ids, sc, world);
        planning::PickPlacePlan one =
            planning::planFetch(base, cell.box_ids, sc, item, kitchen.handover, options);
        plan.planning_time += one.planning_time;
        if (!one.success) {
          plan.success = false;
          plan.failure = one.failure;
          break;
        }
        for (planning::PathSegment& seg : one.segments) {
          seg.scene.removed_boxes.insert(seg.scene.removed_boxes.begin(),
                                         world.removed_boxes.begin(), world.removed_boxes.end());
          seg.scene.placed.insert(seg.scene.placed.begin(), world.placed.begin(),
                                  world.placed.end());
          plan.segments.push_back(std::move(seg));
        }
        world.removed_boxes.push_back(item);
        world.placed.push_back({item, one.boxes[0].place_pose});
        plan.boxes.push_back(std::move(one.boxes[0]));
      }
    }
    if (!plan.success) throw std::runtime_error("planning failed: " + plan.failure);
    std::printf("planned %zu items in %.2f s: %zu segments, %d deferrals\n", plan.boxes.size(),
                plan.planning_time, plan.segments.size(), plan.deferrals);

    // The held item as a payload: mass and size from the scenario, a solid box at the planned
    // grasp (BoxPlan::tool_T_box, the item's centre in the tool frame).
    const int n_items = static_cast<int>(sc.boxes.size());
    std::vector<dynamics::Payload> payload(static_cast<std::size_t>(n_items));
    for (const planning::BoxPlan& b : plan.boxes) {
      const amc::sim::BoxSpec& box = sc.boxes[static_cast<std::size_t>(b.box)];
      payload[static_cast<std::size_t>(b.box)] =
          dynamics::Payload::solidBox(box.mass, box.size, b.tool_T_box);
    }

    // ---- time it -------------------------------------------------------------------------
    Reference ref;
    std::vector<Action> actions;
    SmoothingStats smoothing;
    trajectory::ToppraOptions toppra_options;
    toppra_options.torque_limit_scale = kTorqueLimitScale;
    toppra_options.grid_intervals = args.grid;
    ref.addHold(options.start, kStartHold);
    std::vector<double> segment_start(plan.segments.size(), 0.0);
    std::vector<double> segment_end(plan.segments.size(), 0.0);
    const auto timing_start = std::chrono::steady_clock::now();
    for (std::size_t i = 0; i < plan.segments.size(); ++i) {
      const planning::PathSegment& s = plan.segments[i];
      segment_start[i] = ref.end();
      if (args.timing == Timing::kToppra) {
        const amc::collision::CollisionChecker checker =
            planning::sceneChecker(cell.checker, cell.box_ids, sc, s.scene);
        const double margin = s.cartesian ? options.cartesian.margin : options.rrt.margin;
        dynamics::DynamicsModel model = nominal;
        if (s.scene.held_box >= 0) {
          const amc::sim::BoxSpec& box = sc.boxes[static_cast<std::size_t>(s.scene.held_box)];
          model.setPayload(dynamics::Payload::solidBox(box.mass, box.size, s.scene.tool_T_box));
        }
        for (auto& path : smoothSegment(s.waypoints, checker, margin, smoothing)) {
          const trajectory::Toppra toppra(limits, model, toppra_options);
          trajectory::PathParameterization p =
              args.knot_stages == 0
                  ? toppra.solve(*path)
                  : toppra.solve(*path, path->knotGrid(args.grid, args.knot_stages));
          if (!p.ok()) {
            throw std::runtime_error("TOPP-RA failed on segment " + std::to_string(i) + ": " +
                                     trajectory::toString(p.status));
          }
          ref.addTimed(std::move(path), std::move(p), static_cast<int>(i));
        }
      } else if (s.cartesian) {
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
    const double timing_wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - timing_start).count();
    double motion_time = 0.0;  // the reference without holds
    {
      std::array<double, 7> time_by_kind{};
      std::array<int, 7> edges_by_kind{};
      for (const Piece& p : ref.pieces()) {
        if (p.segment < 0) continue;
        const auto kind =
            static_cast<std::size_t>(plan.segments[static_cast<std::size_t>(p.segment)].kind);
        time_by_kind[kind] += p.duration;
        edges_by_kind[kind] += 1;
        motion_time += p.duration;
      }
      std::printf("timed %.1f s:", ref.end());
      for (std::size_t k = 0; k < time_by_kind.size(); ++k) {
        std::printf(" %s %.1f s (%d runs)",
                    planning::toString(static_cast<planning::SegmentKind>(k)), time_by_kind[k],
                    edges_by_kind[k]);
      }
      std::printf("\n");
      std::printf("motion %.3f s, holds %.3f s, total %.3f s; timing computed in %.2f s\n",
                  motion_time, ref.end() - motion_time, ref.end(), timing_wall);
    }
    if (args.timing == Timing::kToppra) {
      std::printf(
          "paths: %d of %zu segments a spline through the planner's waypoints, %d after "
          "subdividing the edges, %d edge by edge; min clearance of the timed paths %.4f m "
          "(%ld samples at 1 mm)\n",
          smoothing.spline, plan.segments.size(), smoothing.subdivided, smoothing.edge_by_edge,
          smoothing.min_clearance, smoothing.samples);
    }

    // Items' handling windows: from the start of their descent to the end of their retreat.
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
    const std::string signals_csv = args.out + "/" + fileStem(args.controller) + "_" + tag + ".csv";
    const std::string extras_json = args.out + "/extras_" + tag + ".json";
    sim.saveModelBinary(mjb);
    amc::apps::writeScenarioJson(scenario_json, sc);

    // ---- controller ------------------------------------------------------------------------
    std::unique_ptr<control::JointController> controller;
    dynamics::DynamicsModel* controller_model = nullptr;  // gets the held item's payload
    switch (args.controller) {
      case ControllerKind::kComputedTorque: {
        auto c = std::make_unique<control::ComputedTorqueController>(nominal, kNaturalFrequency,
                                                                     kDampingRatio);
        controller_model = &c->model();
        controller = std::move(c);
        break;
      }
      case ControllerKind::kPdGravity: {
        auto c = std::make_unique<control::PdGravityController>(
            nominal, control::PdGains::fromBandwidth(nominal, options.start, kNaturalFrequency,
                                                     kDampingRatio));
        controller_model = &c->model();
        controller = std::move(c);
        break;
      }
      case ControllerKind::kM0Pd:
        controller = std::make_unique<M0PdController>();
        break;
    }
    const bool ideal = args.plant == PlantKind::kIdeal;

    // ---- simulate -------------------------------------------------------------------------
    const JointVector tau_hold = controller_model != nullptr
                                     ? controller_model->gravity(options.start)
                                     : JointVector::Zero();
    plant.reset(options.start, tau_hold);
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
    double sum_sq_joint = 0.0;
    double max_tool_error = 0.0;
    double sum_sq_tool = 0.0;
    double max_tool_error_t = 0.0;
    double max_torque_ratio = 0.0;   // applied
    double max_command_ratio = 0.0;  // commanded, before the plant's clamp
    long saturated_steps = 0;
    JointVector ref_peak_velocity = JointVector::Zero();  // max |qd_ref| / limit, per joint
    JointVector ref_peak_acceleration = JointVector::Zero();
    JointVector ref_peak_torque = JointVector::Zero();  // max |RNEA(ref)| / motor limit
    dynamics::DynamicsModel ref_model = nominal;
    int ref_model_box = -1;
    long arm_contact_steps = 0;
    std::set<std::string> arm_pairs;
    // Held item touching anything but the arm, while carried: lift, transfer, place.
    constexpr std::array<planning::SegmentKind, 3> kHeldKinds{planning::SegmentKind::kLift,
                                                              planning::SegmentKind::kTransfer,
                                                              planning::SegmentKind::kPlace};
    std::array<long, 3> held_contact_steps{};
    std::array<std::set<std::string>, 3> held_pairs;
    std::vector<Vector3> start_pos;
    for (int i = 0; i < n_items; ++i)
      start_pos.push_back(sim.boxPose(i).translation());
    double max_waiting_drift = 0.0;  // items still on the counter, before their turn
    std::string waiting_drift_item;

    amc::control::VelocityEstimator estimator(dt, kVelocityCutoff);
    JointVector q_meas = ideal ? plant.positions() : plant.measuredPositions();
    estimator.reset(q_meas);
    const auto wall_start = std::chrono::steady_clock::now();
    trajectory::TrajectoryPoint point;
    JointVector tau_cmd = JointVector::Zero();
    for (long k = 0; k < total_steps; ++k) {
      const double t = sim.time();
      while (next_action < actions.size() && t + 1e-9 >= actions[next_action].t) {
        const Action& a = actions[next_action];
        if (a.kind == planning::SegmentAction::kGrasp) {
          sim.attachBox(a.box);
          if (controller_model != nullptr) {
            controller_model->setPayload(payload[static_cast<std::size_t>(a.box)]);
          }
        } else {
          sim.detachBox();
          if (controller_model != nullptr) controller_model->clearPayload();
        }
        event_time[next_action] = t;
        ++next_action;
      }
      ref.evaluate(t, cursor, point);

      // Sense and control.
      JointVector qd_used;
      if (ideal) {
        q_meas = plant.positions();
        qd_used = plant.velocities();
      } else {
        if (k > 0) {
          q_meas = plant.measuredPositions();
          estimator.update(q_meas);
        }
        qd_used = estimator.velocity();
      }
      controller->compute(point, q_meas, qd_used, tau_cmd);

      // Errors against the true state, before the step.
      const JointVector q = plant.positions();
      const JointVector e = point.q - q;
      log.write(d);
      max_error = std::max(max_error, e.cwiseAbs().maxCoeff());
      sum_sq_joint += e.squaredNorm();
      // Tool error from our FK (M1, equal to MuJoCo's within 1e-6) at the true q and at q_ref, as
      // in sim::trackTrajectory. Not sim.toolPose(): after mj_step, MuJoCo's site_xpos still
      // belongs to the qpos before the step, 1 ms behind q, which adds speed x 1 ms.
      const double tool_error =
          (amc::toolPose(robot, point.q).translation() - amc::toolPose(robot, q).translation())
              .norm();
      sum_sq_tool += tool_error * tool_error;
      if (tool_error > max_tool_error) {
        max_tool_error = tool_error;
        max_tool_error_t = t;
      }

      // The reference against the limits (TOPP-RA's are kinematic limits and the motor torque
      // limits scaled by kTorqueLimitScale; these ratios are to the full limits).
      if (sim.attachedBox() != ref_model_box) {
        ref_model_box = sim.attachedBox();
        if (ref_model_box >= 0) {
          ref_model.setPayload(payload[static_cast<std::size_t>(ref_model_box)]);
        } else {
          ref_model.clearPayload();
        }
      }
      ref_peak_velocity =
          ref_peak_velocity.cwiseMax(point.qd.cwiseAbs().cwiseQuotient(limits.velocity));
      ref_peak_acceleration =
          ref_peak_acceleration.cwiseMax(point.qdd.cwiseAbs().cwiseQuotient(limits.acceleration));
      ref_peak_torque =
          ref_peak_torque.cwiseMax(ref_model.inverseDynamics(point.q, point.qd, point.qdd)
                                       .cwiseAbs()
                                       .cwiseQuotient(tau_max));

      plant.step(tau_cmd);
      const JointVector& applied = plant.appliedTorque();
      max_torque_ratio =
          std::max(max_torque_ratio, applied.cwiseAbs().cwiseQuotient(tau_max).maxCoeff());
      max_command_ratio =
          std::max(max_command_ratio, tau_cmd.cwiseAbs().cwiseQuotient(tau_max).maxCoeff());
      if (plant.saturated()) ++saturated_steps;
      sig << t;
      for (int j = 0; j < 6; ++j)
        sig << "," << applied[j];
      for (int j = 0; j < 6; ++j)
        sig << "," << e[j];
      sig << "\n";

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
      int held_phase = -1;  // index into kHeldKinds
      if (piece_segment >= 0) {
        const planning::SegmentKind kind =
            plan.segments[static_cast<std::size_t>(piece_segment)].kind;
        for (std::size_t h = 0; h < kHeldKinds.size(); ++h) {
          if (kHeldKinds[h] == kind) held_phase = static_cast<int>(h);
        }
      }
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
        if (held_phase >= 0 && held >= 0 && (b1 == held) != (b2 == held)) {
          const int other = b1 == held ? b2 : b1;
          if (!in_arm(other)) {
            held_touch = true;
            held_pairs[static_cast<std::size_t>(held_phase)].insert(body_name(held) + " - " +
                                                                    body_name(other));
          }
        }
      }
      if (arm_touch) ++arm_contact_steps;
      if (held_touch) ++held_contact_steps[static_cast<std::size_t>(held_phase)];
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
    const double steps = static_cast<double>(std::max(total_steps, 1L));
    const double rms_joint_error = std::sqrt(sum_sq_joint / (steps * 6.0));
    const double rms_tool_error = std::sqrt(sum_sq_tool / steps);
    const long transfer_contact_steps = held_contact_steps[1];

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
        f << ",\n  {\"kind\": \"place\", \"label\": \"" << label
          << (b.place_level >= 0 ? " on shelf level " + std::to_string(b.place_level)
                                 : " at handover spot " + std::to_string(b.place_spot))
          << "\", \"pose\": ";
        writePose(
            f, amc::toolPose(robot, plan.segments[static_cast<std::size_t>(ps)].waypoints.back()));
        f << "}";
      }
    }
    f << "\n],\n\"annotations\": [\n"
      << "  {\"label\": \"Max TCP tracking error\", \"value\": " << max_tool_error
      << ", \"unit\": \"m\"},\n"
      << "  {\"label\": \"RMS TCP tracking error\", \"value\": " << rms_tool_error
      << ", \"unit\": \"m\"},\n"
      << "  {\"label\": \"Max item rest error vs plan\", \"value\": " << max_place_error
      << ", \"unit\": \"m\"}\n],\n";
    f << "\"limits\": {\"qd\": {\"lower\": ";
    writeJointArray(f, -limits.velocity);
    f << ", \"upper\": ";
    writeJointArray(f, limits.velocity);
    f << ", \"source\": \"UR5e joint speed limit, 180 deg/s on every joint "
         "(trajectory::KinematicLimits::ur5e)\"}},\n";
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
    f << "\n], \"source\": \""
      << (kitchen_mode ? "planFetch, " + kitchen.name
                       : "planPickPlace, seed " + std::to_string(args.seed))
      << ": " << plan.segments.size()
      << " segments; transits by RRT-Connect then shortcuts, descents, lifts and retreats as "
         "straight tool lines\"},\n";
    f << "\"notes\": [\n"
      << "  \"Plan: M3 pick-place sequencer (planning time " << fixed(plan.planning_time, 2)
      << " s, " << plan.deferrals << " deferrals). "
      << (kitchen_mode ? "Kitchen helper: each requested item from its shelf spot to a handover "
                         "spot on the counter, then back to the start pose."
                       : "Every item from the counter onto a shelf spot it fits.")
      << "\",\n";
    if (args.timing == Timing::kToppra) {
      f << "  \"Timing: TOPP-RA (M5), time-optimal from rest to rest on each planned segment, "
           "along a C2 cubic spline through its waypoints (grid through the spline's knots). "
           "Limits: joint speed "
        << list(limits.velocity) << " rad/s, acceleration " << list(limits.acceleration)
        << " rad/s^2, " << fixed(100.0 * kTorqueLimitScale, 0)
        << "% of the motor torque limits, with the held item's mass and inertia as payload. "
           "Each spline was re-checked for collision in its segment's scene (1 mm samples) and "
           "had to stay as clear as the plan: "
        << smoothing.spline << " of " << plan.segments.size() << " segments passed as planned, "
        << smoothing.subdivided << " after subdividing their edges, " << smoothing.edge_by_edge
        << " were timed edge by edge; smallest clearance "
        << fixed(1000.0 * smoothing.min_clearance, 1)
        << " mm. 0.2 s holds around grasp and release.\",\n";
    } else {
      f << "  \"Timing: the quintic stand-in from before M5. Each transit is timed as a "
           "quintic along the planned waypoints per run of nearly straight edges (stopping at "
           "corners sharper than 5 degrees), no joint faster than 1.6 rad/s; each Cartesian "
           "segment is one quintic, the tool no faster than 0.2 m/s; 0.2 s holds around grasp "
           "and release. Not time-optimal.\",\n";
    }
    switch (args.controller) {
      case ControllerKind::kComputedTorque:
        f << "  \"Control: computed torque (M6), tau = RNEA(q, qd, qdd_ref + wn^2 e + 2 zeta wn "
             "ed) in the controller's own M4 model, wn = "
          << fixed(kNaturalFrequency, 0)
          << " rad/s, zeta = 1, at 1 kHz. The held item's mass and inertia (from the scenario) "
             "are set on that model at the grasp and cleared at release. Suction is a MuJoCo "
             "weld switched on and off at the events.\",\n";
        break;
      case ControllerKind::kPdGravity:
        f << "  \"Control: PD + gravity compensation (M6), Kp = M_ii(home) wn^2, Kd = 2 zeta wn "
             "M_ii(home), wn = "
          << fixed(kNaturalFrequency, 0)
          << " rad/s, zeta = 1, at 1 kHz; gravity from the M4 model with the held item. Suction "
             "is a MuJoCo weld switched on and off at the events.\",\n";
        break;
      case ControllerKind::kM0Pd:
        f << "  \"Control: the M0 joint PD stand-in (kp 3000 3000 2000 300 300 100, kd 150 150 "
             "100 15 15 5) at 1 kHz, no gravity compensation, so the arm sags under gravity and "
             "the item's weight. Suction is a MuJoCo weld switched on and off at the "
             "events.\",\n";
        break;
    }
    if (ideal) {
      f << "  \"Plant: MuJoCo at 1 kHz, contacts on, no joint friction, damping, sensor noise "
           "or delay; the controller reads the true joint state.\",\n";
    } else {
      f << "  \"Plant (M6): MuJoCo at 1 kHz with contacts on, joint Coulomb friction "
        << list(plant_options.frictionloss) << " N m and damping " << list(plant_options.damping)
        << " N m s/rad that the controller does not model, encoder noise "
        << fixed(1e6 * plant_options.encoder_noise, 0)
        << " urad plus 19-bit quantisation, velocity from a " << fixed(kVelocityCutoff, 0)
        << " Hz filtered difference, a " << plant_options.delay_cycles
        << "-cycle command delay, torque saturation at the motor limits. Errors are measured "
           "against the true state.\",\n";
    }
    f << "  \"Measured in the simulation: max TCP tracking error "
      << fixed(1000.0 * max_tool_error, 1) << " mm (RMS " << fixed(1000.0 * rms_tool_error, 2)
      << " mm); max joint tracking error " << fixed(max_error, 4) << " rad; max |torque|/limit "
      << fixed(max_torque_ratio, 3)
      << "; steps with the arm touching anything but the handled item: " << arm_contact_steps
      << "; steps with the held item touching anything during transfers: " << transfer_contact_steps
      << ".\"";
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
    std::printf(
        "RMS joint tracking error %.3e rad, RMS TCP error %.5f m, max TCP error at t = "
        "%.3f s\n",
        rms_joint_error, rms_tool_error, max_tool_error_t);
    std::printf(
        "max |applied torque|/limit %.3f, max |commanded torque|/limit %.3f, "
        "saturated steps %ld\n",
        max_torque_ratio, max_command_ratio, saturated_steps);
    std::printf("reference peaks / full limits: |qd| %s, |qdd| %s, |tau = RNEA(ref)| %s\n",
                list(ref_peak_velocity, 4).c_str(), list(ref_peak_acceleration, 4).c_str(),
                list(ref_peak_torque, 4).c_str());
    std::printf("steps with the arm touching anything but the handled item: %ld\n",
                arm_contact_steps);
    for (const std::string& p : arm_pairs)
      std::printf("  %s\n", p.c_str());
    std::printf("steps with the held item touching anything during transfers: %ld\n",
                transfer_contact_steps);
    for (const std::string& p : held_pairs[1])
      std::printf("  %s\n", p.c_str());
    std::printf("steps with the held item touching anything during lifts: %ld, places: %ld\n",
                held_contact_steps[0], held_contact_steps[2]);
    for (const std::size_t h : {std::size_t{0}, std::size_t{2}}) {
      for (const std::string& p : held_pairs[h])
        std::printf("  %s: %s\n", planning::toString(kHeldKinds[h]), p.c_str());
    }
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
    int fetched_ok = 0;
    if (kitchen_mode) {
      // The verdict per fetched item, from the simulation's final state.
      for (const planning::BoxPlan& b : plan.boxes) {
        const Pose rest = sim.boxPose(b.box);
        const double err = (rest.translation() - b.place_pose.translation()).norm();
        const double tilt =
            std::acos(std::clamp(rest.linear()(2, 2), -1.0, 1.0)) * 180.0 / 3.14159265358979;
        const bool released = sim.attachedBox() != b.box;
        const bool ok = released && err <= kFetchMaxRestError && tilt <= kFetchMaxTilt &&
                        arm_contact_steps == 0 && transfer_contact_steps == 0;
        fetched_ok += ok ? 1 : 0;
        std::printf(
            "fetch: item=%s ok=%d handover=%d rest_error_mm=%.1f tilt_deg=%.2f released=%d\n",
            sc.boxes[static_cast<std::size_t>(b.box)].name.c_str(), ok ? 1 : 0, b.place_spot,
            1000.0 * err, tilt, released ? 1 : 0);
      }
      std::printf("fetch summary: %d of %zu ok\n", fetched_ok, plan.boxes.size());
    }
    if (tree_box >= 0) {
      std::printf("tree: transfer of %s, %zu edges\n", tree_item.c_str(),
                  plan.boxes[static_cast<std::size_t>(tree_box)].transfer.tree.size());
    }
    std::printf("wrote %s (%d rows), %s, %s, %s, %s\n", log_csv.c_str(), log.rows(),
                signals_csv.c_str(), extras_json.c_str(), mjb.c_str(), scenario_json.c_str());
    std::printf(
        "summary: timing=%s controller=%s plant=%s total_s=%.3f motion_s=%.3f "
        "max_tcp_mm=%.2f rms_tcp_mm=%.2f max_joint_rad=%.4f max_tau_ratio=%.3f "
        "saturated_steps=%ld held_transfer_contact_steps=%ld arm_contact_steps=%ld "
        "max_rest_error_mm=%.1f\n",
        toString(args.timing), toString(args.controller), toString(args.plant), ref.end(),
        motion_time, 1000.0 * max_tool_error, 1000.0 * rms_tool_error, max_error, max_torque_ratio,
        saturated_steps, transfer_contact_steps, arm_contact_steps, 1000.0 * max_place_error);
    return kitchen_mode && fetched_ok != static_cast<int>(plan.boxes.size()) ? 3 : 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "pick_place_run: %s\n", e.what());
    return 1;
  }
}
