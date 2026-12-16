#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>

#include <amc/planning/pick_place.hpp>
#include <amc/planning/random.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

namespace amc::planning {
namespace {

using collision::CollisionChecker;
using collision::RobotBody;
using Clock = std::chrono::steady_clock;

Pose shiftedUp(const Pose& T, double dz) {
  Pose out = T;
  out.translation().z() += dz;
  return out;
}

std::vector<JointVector> reversed(std::vector<JointVector> v) {
  std::reverse(v.begin(), v.end());
  return v;
}

// Why (yaw, branch) candidates were rejected, for the failure message.
struct Rejections {
  int ik = 0;  // IK solutions in the goal set (limits, singularity filtered)
  std::map<std::string, int> reasons;
  void add(const std::string& why) { ++reasons[why]; }
  [[nodiscard]] std::string str() const {
    std::string out = std::to_string(ik) + " IK candidates";
    for (const auto& [why, n] : reasons)
      out += ", " + std::to_string(n) + " " + why;
    return out;
  }
};

// One feasible (yaw, branch) choice at a grasp or place pose, with its Cartesian segments.
struct Candidate {
  int yaw = 0;
  IkBranch branch;
  JointVector goal;               // transit goal (pre-grasp / pre-place)
  std::vector<JointVector> down;  // goal -> pose (descend / place)
  std::vector<JointVector> up;    // pose -> lift / retreat end
  Pose tool_T_box = Pose::Identity();
  Pose box_pose = Pose::Identity();  // place: world pose of the box at release
  double lift_height = 0.0;          // pick: m
  double approach = 0.0;             // pick: pre-grasp height above the grasp, m
};

std::string liftName(double h, double full) {
  return h >= full ? "(full)" : "(short)";
}

class Sequencer {
 public:
  Sequencer(const CollisionChecker& cell, std::span<const int> box_ids,
            const sim::Scenario& scenario, const PickPlaceOptions& options)
      : cell_(cell), box_ids_(box_ids), scenario_(scenario), options_(options), ik_(cell.robot()) {}

  PickPlacePlan run() {
    const auto t0 = Clock::now();
    PickPlacePlan plan;
    if (box_ids_.size() != scenario_.boxes.size()) {
      throw std::invalid_argument("planPickPlace: one obstacle id per scenario box required");
    }
    JointVector q = options_.start;
    std::vector<int> removed;
    while (removed.size() < scenario_.boxes.size()) {
      // Free boxes in order of preference; the first one that can be planned is taken. A box
      // is deferred when it cannot be picked yet, e.g. when the arm would have to lean over a
      // neighbour to reach it; removing the neighbour first usually frees it.
      std::string deferred;
      bool picked = false;
      for (int box : freeBoxesByPreference(scenario_, removed)) {
        if (planBox(box, q, removed, plan)) {
          removed.push_back(box);
          picked = true;
          break;
        }
        deferred += (deferred.empty() ? "" : "; ") + plan.failure;
        plan.failure.clear();
        ++plan.deferrals;
      }
      if (!picked) {
        plan.failure = "no free box can be picked next: " + deferred;
        plan.planning_time = seconds(t0);
        return plan;
      }
    }
    if (options_.return_home) {
      SceneState scene;
      scene.removed_boxes = removed;
      const CollisionChecker checker = sceneChecker(cell_, box_ids_, scenario_, scene);
      const std::array<JointVector, 1> goal{options_.start};
      PlanResult r = transit(checker, q, goal, 1000);
      if (!r.success()) {
        plan.failure = std::string("return home: ") + toString(r.status);
        plan.planning_time = seconds(t0);
        return plan;
      }
      plan.segments.push_back({SegmentKind::kReturn, -1, false,
                               shortcut(checker, r.path, 1000, nullptr), SegmentAction::kNone,
                               scene});
    }
    plan.success = true;
    plan.planning_time = seconds(t0);
    return plan;
  }

 private:
  static double seconds(Clock::time_point t0) {
    return std::chrono::duration<double>(Clock::now() - t0).count();
  }

  const sim::BoxSpec& spec(int box) const { return scenario_.boxes[static_cast<std::size_t>(box)]; }
  std::string name(int box) const { return spec(box).name; }

  // Obstacle the box rests on: the box below it in its column, or the pallet deck.
  std::string supportOf(int box) const {
    for (const sim::BoxSpec& other : scenario_.boxes) {
      if (other.column == spec(box).column && other.layer == spec(box).layer - 1) {
        return other.name;
      }
    }
    return "pallet_deck";
  }

  // Free transit with up to max_attempts seeds; the seed depends on (seed, salt, attempt).
  PlanResult transit(const CollisionChecker& checker, const JointVector& start,
                     std::span<const JointVector> goals, std::uint64_t salt) const {
    PlanResult r;
    for (int attempt = 0; attempt < options_.max_attempts; ++attempt) {
      RrtConnectOptions o = options_.rrt;
      o.seed = mixSeed(mixSeed(options_.seed, salt), static_cast<std::uint64_t>(attempt));
      r = planRrtConnect(checker, start, goals, o);
      if (r.success() || r.status == PlanStatus::kInvalidStart ||
          r.status == PlanStatus::kNoValidGoal) {
        break;
      }
    }
    return r;
  }

  std::vector<JointVector> shortcut(const CollisionChecker& checker, std::vector<JointVector> path,
                                    std::uint64_t salt, ShortcutStats* stats) const {
    ShortcutOptions o = options_.shortcut;
    o.margin = options_.rrt.margin;
    o.seed = mixSeed(mixSeed(options_.seed, salt), 7);
    return shortcutPath(checker, std::move(path), o, stats);
  }

  bool planBox(int box, JointVector& q, const std::vector<int>& removed, PickPlacePlan& plan) {
    BoxPlan record;
    record.box = box;
    const sim::BoxSpec& b = spec(box);
    const Vector3 half = 0.5 * b.size;
    const auto salt = static_cast<std::uint64_t>(box);

    // ---------------------------------------------------------------- scenes
    SceneState approach_scene;
    approach_scene.removed_boxes = removed;
    SceneState descend_scene = approach_scene;
    descend_scene.allowed_contacts.push_back({RobotBody::kTool, b.name});
    SceneState held_scene = approach_scene;  // box on the tool (tool_T_box set per candidate)
    held_scene.removed_boxes.push_back(box);
    held_scene.held_box = box;
    SceneState lift_scene = held_scene;
    lift_scene.allowed_contacts.push_back({RobotBody::kHeldBox, supportOf(box)});
    SceneState place_scene = held_scene;
    place_scene.allowed_contacts.push_back({RobotBody::kHeldBox, "table_belt"});
    SceneState after_scene = approach_scene;  // box released and carried away
    after_scene.removed_boxes.push_back(box);
    SceneState retreat_scene = after_scene;
    retreat_scene.placed_box = box;
    retreat_scene.allowed_contacts.push_back({RobotBody::kTool, b.name});

    const CollisionChecker approach_checker =
        sceneChecker(cell_, box_ids_, scenario_, approach_scene);
    const CollisionChecker descend_checker =
        sceneChecker(cell_, box_ids_, scenario_, descend_scene);
    const CollisionChecker after_checker = sceneChecker(cell_, box_ids_, scenario_, after_scene);

    // Lift until the box bottom clears every remaining box top.
    double highest_other = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < scenario_.boxes.size(); ++i) {
      const int other = static_cast<int>(i);
      if (other == box || std::find(removed.begin(), removed.end(), other) != removed.end()) {
        continue;
      }
      highest_other = std::max(highest_other, scenario_.boxes[i].topCenter().z());
    }
    const double bottom = b.topCenter().z() - b.size.z();
    // Preferred: lift the box above every remaining box, so the transfer starts in the open.
    // Fallback: a short lift off the support; the transfer planner then finds the way out
    // between the neighbours (their gaps are wider than its margin, else the lift end fails
    // the margin check). The tall pallets need it: a top-layer box at the far columns cannot
    // be raised by its own height with the tool pointing down.
    const double full_lift =
        std::max(options_.min_lift, highest_other - bottom + options_.lift_clearance);
    std::vector<double> lift_heights{full_lift};
    if (full_lift > options_.min_lift + 1e-9) lift_heights.push_back(options_.min_lift);

    // ---------------------------------------------------------------- pick candidates
    std::vector<Candidate> picks;
    Rejections pick_rejections;
    std::vector<double> approach_heights{options_.approach_distance};
    if (options_.min_approach_distance < options_.approach_distance) {
      approach_heights.push_back(options_.min_approach_distance);
    }
    const std::vector<Pose> grasps = yawSymmetricTopDownGrasps(b, options_.grasp_yaws);
    for (int yaw = 0; yaw < static_cast<int>(grasps.size()); ++yaw) {
      const Pose& grasp = grasps[static_cast<std::size_t>(yaw)];
      held_scene.tool_T_box = grasp.inverse() * b.pose;
      lift_scene.tool_T_box = held_scene.tool_T_box;
      const CollisionChecker lift_checker = sceneChecker(cell_, box_ids_, scenario_, lift_scene);
      const CollisionChecker held_checker = sceneChecker(cell_, box_ids_, scenario_, held_scene);
      const std::array<Pose, 1> pose{grasp};
      GoalSetOptions at_pose = options_.goal;
      at_pose.margin = -1.0;  // contact at the grasp is intended; the descent checks the rest
      for (const GoalCandidate& g : goalSet(descend_checker, ik_, pose, q, at_pose)) {
        ++pick_rejections.ik;
        // Pre-grasp height: approach_distance, or min_approach_distance where the higher one is
        // out of reach (far boxes of a tall pallet).
        CartesianPath up;
        double approach = 0.0;
        for (double d : approach_heights) {
          const std::string which = d >= options_.approach_distance ? "(full)" : "(short)";
          up =
              planCartesianLine(descend_checker, ik_, g.q, shiftedUp(grasp, d), options_.cartesian);
          if (!up.success()) {
            pick_rejections.add("descent " + which + " " + toString(up.status));
            continue;
          }
          if (!approach_checker.isCollisionFree(up.waypoints.back(), options_.rrt.margin)) {
            pick_rejections.add("pre-grasp " + which + " within margin");
            up.status = CartesianStatus::kCollision;
            continue;
          }
          approach = d;
          break;
        }
        if (!up.success()) continue;
        CartesianPath lift;
        double lift_height = 0.0;
        for (double h : lift_heights) {
          lift = planCartesianLine(lift_checker, ik_, g.q, shiftedUp(grasp, h), options_.cartesian);
          if (!lift.success()) {
            pick_rejections.add("lift " + liftName(h, full_lift) + " " + toString(lift.status));
            continue;
          }
          if (!held_checker.isCollisionFree(lift.waypoints.back(), options_.rrt.margin)) {
            pick_rejections.add("lift " + liftName(h, full_lift) + " end within margin");
            lift.status = CartesianStatus::kCollision;
            continue;
          }
          lift_height = h;
          break;
        }
        if (!lift.success()) continue;
        Candidate c;
        c.yaw = yaw;
        c.branch = g.branch;
        c.goal = up.waypoints.back();
        c.down = reversed(up.waypoints);
        c.up = lift.waypoints;
        c.tool_T_box = held_scene.tool_T_box;
        c.lift_height = lift_height;
        c.approach = approach;
        picks.push_back(std::move(c));
      }
    }
    record.pick_candidates = static_cast<int>(picks.size());
    if (picks.empty()) {
      plan.failure = "no feasible grasp for " + b.name + " (" + pick_rejections.str() + ")";
      return false;
    }
    std::vector<JointVector> pick_goals;
    for (const Candidate& c : picks)
      pick_goals.push_back(c.goal);
    record.approach = transit(approach_checker, q, pick_goals, 100 + salt);
    if (!record.approach.success()) {
      plan.failure = "approach to " + b.name + ": " + toString(record.approach.status);
      return false;
    }
    const Candidate& pick = picks[static_cast<std::size_t>(record.approach.goal_index)];
    record.grasp_yaw = pick.yaw;
    record.lift_height = pick.lift_height;
    record.full_lift = pick.lift_height >= full_lift;
    record.approach_height = pick.approach;
    record.pick_branch = pick.branch;
    record.tool_T_box = pick.tool_T_box;
    held_scene.tool_T_box = pick.tool_T_box;
    lift_scene.tool_T_box = pick.tool_T_box;
    place_scene.tool_T_box = pick.tool_T_box;

    // ---------------------------------------------------------------- place candidates
    const CollisionChecker held_checker = sceneChecker(cell_, box_ids_, scenario_, held_scene);
    const CollisionChecker place_checker = sceneChecker(cell_, box_ids_, scenario_, place_scene);
    const JointVector q_lift = pick.up.back();
    const Pose box_T_tool = pick.tool_T_box.inverse();
    std::vector<Candidate> places;
    Rejections place_rejections;
    for (int yaw = 0; yaw < options_.place_yaws; ++yaw) {
      Pose box_pose = scenario_.cell.place_top;
      box_pose.translation() +=
          scenario_.cell.place_top.linear() * Vector3(0, 0, half.z() + options_.place_clearance);
      box_pose.linear() = scenario_.cell.place_top.linear() *
                          Eigen::AngleAxisd(kTwoPi * yaw / options_.place_yaws, Vector3::UnitZ())
                              .toRotationMatrix();
      const Pose tool_pose = box_pose * box_T_tool;
      retreat_scene.placed_box_pose = box_pose;
      const CollisionChecker retreat_checker =
          sceneChecker(cell_, box_ids_, scenario_, retreat_scene);
      const std::array<Pose, 1> pose{tool_pose};
      GoalSetOptions at_pose = options_.goal;
      at_pose.margin = -1.0;
      for (const GoalCandidate& g : goalSet(place_checker, ik_, pose, q_lift, at_pose)) {
        ++place_rejections.ik;
        const CartesianPath up =
            planCartesianLine(place_checker, ik_, g.q,
                              shiftedUp(tool_pose, options_.approach_distance), options_.cartesian);
        if (!up.success()) {
          place_rejections.add(std::string("place descent ") + toString(up.status));
          continue;
        }
        if (!held_checker.isCollisionFree(up.waypoints.back(), options_.rrt.margin)) {
          place_rejections.add("pre-place within margin");
          continue;
        }
        const CartesianPath retreat =
            planCartesianLine(retreat_checker, ik_, g.q,
                              shiftedUp(tool_pose, options_.retreat_distance), options_.cartesian);
        if (!retreat.success()) {
          place_rejections.add(std::string("retreat ") + toString(retreat.status));
          continue;
        }
        if (!after_checker.isCollisionFree(retreat.waypoints.back(), options_.rrt.margin)) {
          place_rejections.add("retreat end within margin");
          continue;
        }
        Candidate c;
        c.yaw = yaw;
        c.branch = g.branch;
        c.goal = up.waypoints.back();
        c.down = reversed(up.waypoints);
        c.up = retreat.waypoints;
        c.box_pose = box_pose;
        places.push_back(std::move(c));
      }
    }
    record.place_candidates = static_cast<int>(places.size());
    if (places.empty()) {
      plan.failure = "no feasible place pose for " + b.name + " (" + place_rejections.str() + ")";
      return false;
    }
    std::vector<JointVector> place_goals;
    for (const Candidate& c : places)
      place_goals.push_back(c.goal);
    record.transfer = transit(held_checker, q_lift, place_goals, 200 + salt);
    if (!record.transfer.success()) {
      plan.failure = "transfer of " + b.name + ": " + toString(record.transfer.status);
      return false;
    }
    const Candidate& place = places[static_cast<std::size_t>(record.transfer.goal_index)];
    record.place_yaw = place.yaw;
    record.place_branch = place.branch;
    record.place_pose = place.box_pose;
    retreat_scene.placed_box_pose = place.box_pose;

    // ---------------------------------------------------------------- segments
    plan.segments.push_back(
        {SegmentKind::kApproach, box, false,
         shortcut(approach_checker, record.approach.path, 300 + salt, &record.approach_shortcut),
         SegmentAction::kNone, approach_scene});
    plan.segments.push_back(
        {SegmentKind::kDescend, box, true, pick.down, SegmentAction::kGrasp, descend_scene});
    plan.segments.push_back(
        {SegmentKind::kLift, box, true, pick.up, SegmentAction::kNone, lift_scene});
    plan.segments.push_back(
        {SegmentKind::kTransfer, box, false,
         shortcut(held_checker, record.transfer.path, 400 + salt, &record.transfer_shortcut),
         SegmentAction::kNone, held_scene});
    plan.segments.push_back(
        {SegmentKind::kPlace, box, true, place.down, SegmentAction::kRelease, place_scene});
    plan.segments.push_back(
        {SegmentKind::kRetreat, box, true, place.up, SegmentAction::kNone, retreat_scene});
    q = place.up.back();
    plan.boxes.push_back(std::move(record));
    return true;
  }

  const CollisionChecker& cell_;
  std::span<const int> box_ids_;
  const sim::Scenario& scenario_;
  const PickPlaceOptions& options_;
  UrAnalyticIk ik_;
};

}  // namespace

PickPlaceOptions::PickPlaceOptions() : start(sim::homeConfiguration()) {
  rrt.time_limit = 5.0;
}

const char* toString(SegmentKind kind) noexcept {
  switch (kind) {
    case SegmentKind::kApproach:
      return "approach";
    case SegmentKind::kDescend:
      return "descend";
    case SegmentKind::kLift:
      return "lift";
    case SegmentKind::kTransfer:
      return "transfer";
    case SegmentKind::kPlace:
      return "place";
    case SegmentKind::kRetreat:
      return "retreat";
    case SegmentKind::kReturn:
      return "return";
  }
  return "?";
}

std::vector<int> freeBoxesByPreference(const sim::Scenario& scenario,
                                       std::span<const int> removed) {
  const auto gone = [&](int i) {
    return std::find(removed.begin(), removed.end(), i) != removed.end();
  };
  const auto n = static_cast<int>(scenario.boxes.size());
  std::vector<int> free;
  for (int i = 0; i < n; ++i) {
    if (gone(i)) continue;
    const sim::BoxSpec& b = scenario.boxes[static_cast<std::size_t>(i)];
    bool covered = false;
    for (int j = 0; j < n; ++j) {
      const sim::BoxSpec& o = scenario.boxes[static_cast<std::size_t>(j)];
      if (!gone(j) && o.column == b.column && o.layer > b.layer) covered = true;
    }
    if (!covered) free.push_back(i);
  }
  // Highest top face first; index order breaks ties (stable).
  std::stable_sort(free.begin(), free.end(), [&](int a, int b) {
    return scenario.boxes[static_cast<std::size_t>(a)].topCenter().z() >
           scenario.boxes[static_cast<std::size_t>(b)].topCenter().z();
  });
  return free;
}

std::vector<int> pickOrder(const sim::Scenario& scenario) {
  std::vector<int> order;
  while (order.size() < scenario.boxes.size())
    order.push_back(freeBoxesByPreference(scenario, order).front());
  return order;
}

CollisionChecker sceneChecker(const CollisionChecker& cell, std::span<const int> box_ids,
                              const sim::Scenario& scenario, const SceneState& scene) {
  CollisionChecker c = cell;
  for (int b : scene.removed_boxes)
    c.setObstacleEnabled(box_ids[static_cast<std::size_t>(b)], false);
  if (scene.held_box >= 0) {
    const sim::BoxSpec& box = scenario.boxes[static_cast<std::size_t>(scene.held_box)];
    c.attachBox(scene.tool_T_box, 0.5 * box.size,
                box_ids[static_cast<std::size_t>(scene.held_box)]);
  }
  if (scene.placed_box >= 0) {
    const auto id = box_ids[static_cast<std::size_t>(scene.placed_box)];
    const sim::BoxSpec& box = scenario.boxes[static_cast<std::size_t>(scene.placed_box)];
    c.setObstacleShape(id, collision::Shape::box(scene.placed_box_pose, 0.5 * box.size));
    c.setObstacleEnabled(id, true);
  }
  for (const auto& [body, name] : scene.allowed_contacts) {
    const int id = c.findObstacle(name);
    if (id < 0) throw std::invalid_argument("sceneChecker: unknown obstacle '" + name + "'");
    c.setAllowed(body, id, true);
  }
  return c;
}

PickPlacePlan planPickPlace(const CollisionChecker& cell, std::span<const int> box_ids,
                            const sim::Scenario& scenario, const PickPlaceOptions& options) {
  return Sequencer(cell, box_ids, scenario, options).run();
}

}  // namespace amc::planning
