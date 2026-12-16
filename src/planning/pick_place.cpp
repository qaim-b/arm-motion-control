#include <algorithm>
#include <array>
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

// Why candidates were rejected, for the failure message.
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

// One feasible choice at a grasp or place pose, with its Cartesian segments.
struct Candidate {
  int yaw = 0;
  int spot = -1;  // place: spot on the level
  IkBranch branch;
  JointVector goal;               // transit goal (pre-grasp / pre-place)
  std::vector<JointVector> down;  // goal -> pose (descend / place)
  std::vector<JointVector> up;    // pose -> lift / retreat end
  Pose tool_T_box = Pose::Identity();
  Pose box_pose = Pose::Identity();  // place: world pose of the item at release
  double lift_height = 0.0;          // pick: m
  double approach = 0.0;             // pre-grasp / pre-place height above the pose, m
  double retreat = 0.0;              // place: retreat height, m
};

std::string heightName(double h, double preferred) {
  return h >= preferred ? "(full)" : "(short)";
}

class Sequencer {
 public:
  Sequencer(const CollisionChecker& cell, std::span<const int> box_ids,
            const sim::Scenario& scenario, const PickPlaceOptions& options)
      : cell_(cell), box_ids_(box_ids), scenario_(scenario), options_(options), ik_(cell.robot()) {
    for (const sim::ShelfLevel& level : scenario_.cell.shelves)
      occupied_.emplace_back(level.spots.size(), false);
    heights_.push_back(options_.approach_distance);
    if (options_.min_approach_distance < options_.approach_distance) {
      heights_.push_back(options_.min_approach_distance);
    }
  }

  PickPlacePlan run() {
    const auto t0 = Clock::now();
    PickPlacePlan plan;
    if (box_ids_.size() != scenario_.boxes.size()) {
      throw std::invalid_argument("planPickPlace: one obstacle id per scenario item required");
    }
    JointVector q = options_.start;
    while (removed_.size() < scenario_.boxes.size()) {
      // Items in order of preference; the first one that can be planned is taken. An item is
      // deferred when it cannot be put away yet.
      std::string deferred;
      bool picked = false;
      for (int box : freeBoxesByPreference(scenario_, removed_)) {
        if (planBox(box, q, plan)) {
          picked = true;
          break;
        }
        deferred += (deferred.empty() ? "" : "; ") + plan.failure;
        plan.failure.clear();
        ++plan.deferrals;
      }
      if (!picked) {
        plan.failure = "no item can be put away next: " + deferred;
        plan.planning_time = seconds(t0);
        return plan;
      }
    }
    if (options_.return_home) {
      SceneState scene;
      scene.removed_boxes = removed_;
      scene.placed = placed_;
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

  bool planBox(int box, JointVector& q, PickPlacePlan& plan) {
    BoxPlan record;
    record.box = box;
    const sim::BoxSpec& b = spec(box);
    const auto salt = static_cast<std::uint64_t>(box);

    // ---------------------------------------------------------------- scenes
    SceneState approach_scene;
    approach_scene.removed_boxes = removed_;
    approach_scene.placed = placed_;
    SceneState descend_scene = approach_scene;
    descend_scene.allowed_contacts.push_back({RobotBody::kTool, b.name});
    SceneState held_scene = approach_scene;  // item on the tool (tool_T_box set per candidate)
    held_scene.removed_boxes.push_back(box);
    held_scene.held_box = box;
    SceneState lift_scene = held_scene;
    lift_scene.allowed_contacts.push_back({RobotBody::kHeldBox, b.support});

    const CollisionChecker approach_checker =
        sceneChecker(cell_, box_ids_, scenario_, approach_scene);
    const CollisionChecker descend_checker =
        sceneChecker(cell_, box_ids_, scenario_, descend_scene);

    // Lift until the item's bottom clears every item still on the counter.
    double highest_other = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < scenario_.boxes.size(); ++i) {
      const int other = static_cast<int>(i);
      if (other == box || std::find(removed_.begin(), removed_.end(), other) != removed_.end()) {
        continue;
      }
      highest_other = std::max(highest_other, scenario_.boxes[i].topCenter().z());
    }
    const double bottom = b.topCenter().z() - b.size.z();
    // Preferred: lift the item above everything left on the counter, so the transfer starts in
    // the open. Fallback: a short lift; the transfer planner then finds the way out. A tall item
    // cannot always be raised by its own height with the tool pointing down.
    const double full_lift =
        std::max(options_.min_lift, highest_other - bottom + options_.lift_clearance);
    std::vector<double> lift_heights{full_lift};
    if (full_lift > options_.min_lift + 1e-9) lift_heights.push_back(options_.min_lift);

    // ---------------------------------------------------------------- pick candidates
    std::vector<Candidate> picks;
    Rejections pick_rejections;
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
        // out of reach.
        CartesianPath up;
        double approach = 0.0;
        for (double d : heights_) {
          const std::string which = heightName(d, options_.approach_distance);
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
            pick_rejections.add("lift " + heightName(h, full_lift) + " " + toString(lift.status));
            continue;
          }
          if (!held_checker.isCollisionFree(lift.waypoints.back(), options_.rrt.margin)) {
            pick_rejections.add("lift " + heightName(h, full_lift) + " end within margin");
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

    // ---------------------------------------------------------------- shelf: level by level
    const CollisionChecker held_checker = sceneChecker(cell_, box_ids_, scenario_, held_scene);
    const JointVector q_lift = pick.up.back();
    const Pose box_T_tool = pick.tool_T_box.inverse();
    std::string place_failures;
    const Candidate* place = nullptr;
    std::vector<Candidate> places;
    SceneState place_scene;
    SceneState after_scene;
    const std::vector<int> levels = shelfPreference(scenario_, box, options_.heavy_item_mass);
    for (int level : levels) {
      ++record.levels_tried;
      const sim::ShelfLevel& shelf = scenario_.cell.shelves[static_cast<std::size_t>(level)];
      place_scene = held_scene;
      place_scene.allowed_contacts.push_back({RobotBody::kHeldBox, shelf.board});
      const CollisionChecker place_checker = sceneChecker(cell_, box_ids_, scenario_, place_scene);
      places.clear();
      Rejections rejections;
      const std::vector<bool>& taken = occupied_[static_cast<std::size_t>(level)];
      for (int spot = 0; spot < static_cast<int>(shelf.spots.size()); ++spot) {
        if (taken[static_cast<std::size_t>(spot)]) continue;
        for (int yaw = 0; yaw < options_.place_yaws; ++yaw) {
          const int quarter = yaw * 4 / options_.place_yaws;
          if (!sim::fitsShelf(shelf, b, quarter)) continue;
          const Pose box_pose = sim::shelfPose(shelf, spot, b, quarter, options_.place_clearance);
          const Pose tool_pose = box_pose * box_T_tool;
          SceneState after = held_scene;  // released: on the shelf, no longer on the tool
          after.held_box = -1;
          after.placed.push_back({box, box_pose});
          SceneState retreat_scene = after;
          retreat_scene.allowed_contacts.push_back({RobotBody::kTool, b.name});
          const CollisionChecker after_checker = sceneChecker(cell_, box_ids_, scenario_, after);
          const CollisionChecker retreat_checker =
              sceneChecker(cell_, box_ids_, scenario_, retreat_scene);
          const std::array<Pose, 1> pose{tool_pose};
          GoalSetOptions at_pose = options_.goal;
          at_pose.margin = -1.0;
          for (const GoalCandidate& g : goalSet(place_checker, ik_, pose, q_lift, at_pose)) {
            ++rejections.ik;
            // Pre-place: approach_distance above, or min_approach_distance under a low board.
            CartesianPath up;
            double approach = 0.0;
            for (double d : heights_) {
              const std::string which = heightName(d, options_.approach_distance);
              up = planCartesianLine(place_checker, ik_, g.q, shiftedUp(tool_pose, d),
                                     options_.cartesian);
              if (!up.success()) {
                rejections.add("place descent " + which + " " + toString(up.status));
                continue;
              }
              if (!held_checker.isCollisionFree(up.waypoints.back(), options_.rrt.margin)) {
                rejections.add("pre-place " + which + " within margin");
                up.status = CartesianStatus::kCollision;
                continue;
              }
              approach = d;
              break;
            }
            if (!up.success()) continue;
            CartesianPath retreat;
            double retreat_height = 0.0;
            for (double d : {options_.retreat_distance, options_.min_approach_distance}) {
              const std::string which = heightName(d, options_.retreat_distance);
              retreat = planCartesianLine(retreat_checker, ik_, g.q, shiftedUp(tool_pose, d),
                                          options_.cartesian);
              if (!retreat.success()) {
                rejections.add("retreat " + which + " " + toString(retreat.status));
                continue;
              }
              if (!after_checker.isCollisionFree(retreat.waypoints.back(), options_.rrt.margin)) {
                rejections.add("retreat " + which + " end within margin");
                retreat.status = CartesianStatus::kCollision;
                continue;
              }
              retreat_height = d;
              break;
            }
            if (!retreat.success()) continue;
            Candidate c;
            c.yaw = quarter;
            c.spot = spot;
            c.branch = g.branch;
            c.goal = up.waypoints.back();
            c.down = reversed(up.waypoints);
            c.up = retreat.waypoints;
            c.box_pose = box_pose;
            c.approach = approach;
            c.retreat = retreat_height;
            places.push_back(std::move(c));
          }
        }
      }
      record.place_candidates = static_cast<int>(places.size());
      if (places.empty()) {
        place_failures += (place_failures.empty() ? "" : "; ") + shelf.board +
                          ": no feasible spot (" + rejections.str() + ")";
        continue;
      }
      std::vector<JointVector> place_goals;
      for (const Candidate& c : places)
        place_goals.push_back(c.goal);
      record.transfer = transit(held_checker, q_lift, place_goals,
                                200 + salt + 1000 * static_cast<std::uint64_t>(level));
      if (!record.transfer.success()) {
        place_failures += (place_failures.empty() ? "" : "; ") + shelf.board + ": transfer " +
                          toString(record.transfer.status);
        continue;
      }
      place = &places[static_cast<std::size_t>(record.transfer.goal_index)];
      record.place_level = level;
      break;
    }
    if (place == nullptr) {
      plan.failure = "no shelf for " + b.name + " (" +
                     (levels.empty() ? std::string("fits no level") : place_failures) + ")";
      return false;
    }
    record.place_spot = place->spot;
    record.place_yaw = place->yaw;
    record.place_branch = place->branch;
    record.place_pose = place->box_pose;
    record.place_height = place->approach;
    record.retreat_height = place->retreat;
    after_scene = held_scene;
    after_scene.held_box = -1;
    after_scene.placed.push_back({box, place->box_pose});
    SceneState retreat_scene = after_scene;
    retreat_scene.allowed_contacts.push_back({RobotBody::kTool, b.name});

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
        {SegmentKind::kPlace, box, true, place->down, SegmentAction::kRelease, place_scene});
    plan.segments.push_back(
        {SegmentKind::kRetreat, box, true, place->up, SegmentAction::kNone, retreat_scene});
    q = place->up.back();
    removed_.push_back(box);
    placed_.push_back({box, place->box_pose});
    occupied_[static_cast<std::size_t>(record.place_level)]
             [static_cast<std::size_t>(record.place_spot)] = true;
    plan.boxes.push_back(std::move(record));
    return true;
  }

  const CollisionChecker& cell_;
  std::span<const int> box_ids_;
  const sim::Scenario& scenario_;
  const PickPlaceOptions& options_;
  UrAnalyticIk ik_;
  std::vector<double> heights_;  // approach / place heights: preferred, then fallback
  std::vector<int> removed_;
  std::vector<PlacedBox> placed_;
  std::vector<std::vector<bool>> occupied_;  // per level, per spot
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
  std::vector<int> free;
  for (int i = 0; i < static_cast<int>(scenario.boxes.size()); ++i) {
    if (std::find(removed.begin(), removed.end(), i) == removed.end()) free.push_back(i);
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

std::vector<int> shelfPreference(const sim::Scenario& scenario, int item, double heavy_item_mass) {
  const sim::BoxSpec& b = scenario.boxes.at(static_cast<std::size_t>(item));
  std::vector<int> levels;
  for (int l = 0; l < static_cast<int>(scenario.cell.shelves.size()); ++l) {
    if (sim::fitsShelf(scenario.cell.shelves[static_cast<std::size_t>(l)], b)) levels.push_back(l);
  }
  // Shelves are sorted lowest first: heavy items keep that order, light ones go high first.
  if (b.mass < heavy_item_mass) std::reverse(levels.begin(), levels.end());
  return levels;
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
  for (const PlacedBox& p : scene.placed) {
    const auto id = box_ids[static_cast<std::size_t>(p.box)];
    const sim::BoxSpec& box = scenario.boxes[static_cast<std::size_t>(p.box)];
    c.setObstacleShape(id, collision::Shape::box(p.pose, 0.5 * box.size));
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
