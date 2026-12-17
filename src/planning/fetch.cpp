#include <algorithm>
#include <array>
#include <chrono>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <amc/planning/fetch.hpp>
#include <amc/planning/random.hpp>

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

double seconds(Clock::time_point t0) {
  return std::chrono::duration<double>(Clock::now() - t0).count();
}

// Why candidates were rejected, for the failure message.
struct Rejections {
  int ik = 0;
  std::map<std::string, int> reasons;
  void add(const std::string& why) { ++reasons[why]; }
  [[nodiscard]] std::string str() const {
    std::string out = std::to_string(ik) + " IK candidates";
    for (const auto& [why, n] : reasons)
      out += ", " + std::to_string(n) + " " + why;
    return out;
  }
};

// One feasible choice at a grasp or release pose, with its straight moves.
struct Candidate {
  int yaw = 0;
  IkBranch branch;
  JointVector goal;               // transit goal (above the pose)
  std::vector<JointVector> down;  // goal -> pose
  std::vector<JointVector> up;    // pose -> lift / retreat end
  Pose tool_T_box = Pose::Identity();
  Pose box_pose = Pose::Identity();  // release: the item's world pose
  double approach = 0.0;
  double up_height = 0.0;
};

// Straight down to `pose` from the first of `heights` that works: the move must be feasible in
// `down_checker` and its top end clear by `margin` in `top_checker`. Then straight up from the
// pose by the first of `up_heights` that works, in `up_checker`, its end clear in `end_checker`.
bool straightMoves(const UrAnalyticIk& ik, const JointVector& q_at_pose, const Pose& pose,
                   std::span<const double> heights, std::span<const double> up_heights,
                   const CollisionChecker& down_checker, const CollisionChecker& top_checker,
                   const CollisionChecker& up_checker, const CollisionChecker& end_checker,
                   const PickPlaceOptions& o, const std::string& what, Rejections& rejections,
                   Candidate& c) {
  CartesianPath down;
  for (double d : heights) {
    down = planCartesianLine(down_checker, ik, q_at_pose, shiftedUp(pose, d), o.cartesian);
    if (!down.success()) {
      rejections.add(what + " descent " + std::to_string(d) + " " + toString(down.status));
      continue;
    }
    if (!top_checker.isCollisionFree(down.waypoints.back(), o.rrt.margin)) {
      rejections.add(what + " top " + std::to_string(d) + " within margin");
      down.status = CartesianStatus::kCollision;
      continue;
    }
    c.approach = d;
    break;
  }
  if (!down.success()) return false;
  CartesianPath up;
  for (double h : up_heights) {
    up = planCartesianLine(up_checker, ik, q_at_pose, shiftedUp(pose, h), o.cartesian);
    if (!up.success()) {
      rejections.add(what + " up " + std::to_string(h) + " " + toString(up.status));
      continue;
    }
    if (!end_checker.isCollisionFree(up.waypoints.back(), o.rrt.margin)) {
      rejections.add(what + " up " + std::to_string(h) + " end within margin");
      up.status = CartesianStatus::kCollision;
      continue;
    }
    c.up_height = h;
    break;
  }
  if (!up.success()) return false;
  c.goal = down.waypoints.back();
  c.down = reversed(down.waypoints);
  c.up = up.waypoints;
  return true;
}

class Fetcher {
 public:
  Fetcher(const CollisionChecker& cell, std::span<const int> box_ids, const sim::Scenario& scenario,
          int item, std::span<const sim::HandoverSpot> handover, const PickPlaceOptions& options)
      : cell_(cell),
        box_ids_(box_ids),
        scenario_(scenario),
        item_(item),
        handover_(handover),
        o_(options),
        ik_(cell.robot()) {
    heights_.push_back(o_.approach_distance);
    if (o_.min_approach_distance < o_.approach_distance) {
      heights_.push_back(o_.min_approach_distance);
    }
    lifts_.push_back(o_.approach_distance);
    if (o_.min_lift < o_.approach_distance) lifts_.push_back(o_.min_lift);
    retreats_.push_back(o_.retreat_distance);
    if (o_.min_approach_distance < o_.retreat_distance) {
      retreats_.push_back(o_.min_approach_distance);
    }
  }

  PickPlacePlan run() {
    const auto t0 = Clock::now();
    PickPlacePlan plan;
    if (box_ids_.size() != scenario_.boxes.size()) {
      throw std::invalid_argument("planFetch: one obstacle id per scenario item required");
    }
    if (item_ < 0 || item_ >= static_cast<int>(scenario_.boxes.size())) {
      throw std::invalid_argument("planFetch: no such item");
    }
    plan.success = plan_item(plan);
    plan.planning_time = seconds(t0);
    return plan;
  }

 private:
  PlanResult transit(const CollisionChecker& checker, const JointVector& start,
                     std::span<const JointVector> goals, std::uint64_t salt) const {
    PlanResult r;
    for (int attempt = 0; attempt < o_.max_attempts; ++attempt) {
      RrtConnectOptions ro = o_.rrt;
      ro.seed = mixSeed(mixSeed(o_.seed, salt), static_cast<std::uint64_t>(attempt));
      r = planRrtConnect(checker, start, goals, ro);
      if (r.success() || r.status == PlanStatus::kInvalidStart ||
          r.status == PlanStatus::kNoValidGoal) {
        break;
      }
    }
    return r;
  }

  std::vector<JointVector> shortcut(const CollisionChecker& checker, std::vector<JointVector> path,
                                    std::uint64_t salt, ShortcutStats* stats) const {
    ShortcutOptions so = o_.shortcut;
    so.margin = o_.rrt.margin;
    so.seed = mixSeed(mixSeed(o_.seed, salt), 7);
    return shortcutPath(checker, std::move(path), so, stats);
  }

  CollisionChecker checker(const SceneState& s) const {
    return sceneChecker(cell_, box_ids_, scenario_, s);
  }

  bool plan_item(PickPlacePlan& plan) {
    const sim::BoxSpec& b = scenario_.boxes[static_cast<std::size_t>(item_)];
    const auto salt = static_cast<std::uint64_t>(item_);
    BoxPlan record;
    record.box = item_;
    record.place_level = -1;

    // ---------------------------------------------------------------- scenes
    SceneState approach_scene;
    SceneState descend_scene = approach_scene;
    descend_scene.allowed_contacts.push_back({RobotBody::kTool, b.name});
    SceneState held_scene = approach_scene;
    held_scene.removed_boxes.push_back(item_);
    held_scene.held_box = item_;
    SceneState lift_scene = held_scene;
    lift_scene.allowed_contacts.push_back({RobotBody::kHeldBox, b.support});
    const CollisionChecker approach_checker = checker(approach_scene);
    const CollisionChecker descend_checker = checker(descend_scene);

    // ---------------------------------------------------------------- grasp on the shelf
    std::vector<Candidate> picks;
    Rejections pick_rejections;
    const std::vector<Pose> grasps = yawSymmetricTopDownGrasps(b, o_.grasp_yaws);
    for (int yaw = 0; yaw < static_cast<int>(grasps.size()); ++yaw) {
      const Pose& grasp = grasps[static_cast<std::size_t>(yaw)];
      held_scene.tool_T_box = grasp.inverse() * b.pose;
      lift_scene.tool_T_box = held_scene.tool_T_box;
      const CollisionChecker lift_checker = checker(lift_scene);
      const CollisionChecker held_checker = checker(held_scene);
      const std::array<Pose, 1> pose{grasp};
      GoalSetOptions at_pose = o_.goal;
      at_pose.margin = -1.0;  // contact at the grasp is intended; the moves check the rest
      for (const GoalCandidate& g : goalSet(descend_checker, ik_, pose, o_.start, at_pose)) {
        ++pick_rejections.ik;
        Candidate c;
        if (!straightMoves(ik_, g.q, grasp, heights_, lifts_, descend_checker, approach_checker,
                           lift_checker, held_checker, o_, "pick", pick_rejections, c)) {
          continue;
        }
        c.yaw = yaw;
        c.branch = g.branch;
        c.tool_T_box = held_scene.tool_T_box;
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
    record.approach = transit(approach_checker, o_.start, pick_goals, 100 + salt);
    if (!record.approach.success()) {
      plan.failure = "approach to " + b.name + ": " + toString(record.approach.status);
      return false;
    }
    const Candidate& pick = picks[static_cast<std::size_t>(record.approach.goal_index)];
    record.grasp_yaw = pick.yaw;
    record.pick_branch = pick.branch;
    record.tool_T_box = pick.tool_T_box;
    record.approach_height = pick.approach;
    record.lift_height = pick.up_height;
    record.full_lift = pick.up_height >= o_.approach_distance;
    held_scene.tool_T_box = pick.tool_T_box;
    lift_scene.tool_T_box = pick.tool_T_box;
    const CollisionChecker held_checker = checker(held_scene);
    const JointVector q_lift = pick.up.back();
    const Pose box_T_tool = pick.tool_T_box.inverse();

    // ---------------------------------------------------------------- handover, spot by spot
    SceneState place_scene = held_scene;
    place_scene.allowed_contacts.push_back({RobotBody::kHeldBox, scenario_.cell.counter});
    const CollisionChecker place_checker = checker(place_scene);
    std::string failures;
    std::vector<Candidate> places;
    const Candidate* place = nullptr;
    for (int h = 0; h < static_cast<int>(handover_.size()) && place == nullptr; ++h) {
      ++record.levels_tried;
      places.clear();
      Rejections rejections;
      for (int yaw = 0; yaw < o_.place_yaws; ++yaw) {
        const int quarter = yaw * 4 / o_.place_yaws;
        const Pose box_pose = sim::handoverPose(
            scenario_.cell, handover_[static_cast<std::size_t>(h)], b, quarter, o_.place_clearance);
        const Pose tool_pose = box_pose * box_T_tool;
        SceneState after = held_scene;  // released: on the counter, off the tool
        after.held_box = -1;
        after.placed.push_back({item_, box_pose});
        SceneState retreat_scene = after;
        retreat_scene.allowed_contacts.push_back({RobotBody::kTool, b.name});
        const CollisionChecker after_checker = checker(after);
        const CollisionChecker retreat_checker = checker(retreat_scene);
        const std::array<Pose, 1> pose{tool_pose};
        GoalSetOptions at_pose = o_.goal;
        at_pose.margin = -1.0;
        for (const GoalCandidate& g : goalSet(place_checker, ik_, pose, q_lift, at_pose)) {
          ++rejections.ik;
          Candidate c;
          if (!straightMoves(ik_, g.q, tool_pose, heights_, retreats_, place_checker, held_checker,
                             retreat_checker, after_checker, o_, "place", rejections, c)) {
            continue;
          }
          c.yaw = quarter;
          c.branch = g.branch;
          c.box_pose = box_pose;
          places.push_back(std::move(c));
        }
      }
      record.place_candidates = static_cast<int>(places.size());
      const std::string spot = "handover " + std::to_string(h);
      if (places.empty()) {
        failures +=
            (failures.empty() ? "" : "; ") + spot + ": no feasible pose (" + rejections.str() + ")";
        continue;
      }
      std::vector<JointVector> goals;
      for (const Candidate& c : places)
        goals.push_back(c.goal);
      record.transfer =
          transit(held_checker, q_lift, goals, 200 + salt + 1000 * static_cast<std::uint64_t>(h));
      if (!record.transfer.success()) {
        failures += (failures.empty() ? "" : "; ") + spot + ": transfer " +
                    toString(record.transfer.status);
        continue;
      }
      place = &places[static_cast<std::size_t>(record.transfer.goal_index)];
      record.place_spot = h;
    }
    if (place == nullptr) {
      plan.failure = "no handover spot for " + b.name + " (" + failures + ")";
      return false;
    }
    record.place_yaw = place->yaw;
    record.place_branch = place->branch;
    record.place_pose = place->box_pose;
    record.place_height = place->approach;
    record.retreat_height = place->up_height;
    SceneState after_scene = held_scene;
    after_scene.held_box = -1;
    after_scene.placed.push_back({item_, place->box_pose});
    SceneState retreat_scene = after_scene;
    retreat_scene.allowed_contacts.push_back({RobotBody::kTool, b.name});

    // ---------------------------------------------------------------- segments
    plan.segments.push_back(
        {SegmentKind::kApproach, item_, false,
         shortcut(approach_checker, record.approach.path, 300 + salt, &record.approach_shortcut),
         SegmentAction::kNone, approach_scene});
    plan.segments.push_back(
        {SegmentKind::kDescend, item_, true, pick.down, SegmentAction::kGrasp, descend_scene});
    plan.segments.push_back(
        {SegmentKind::kLift, item_, true, pick.up, SegmentAction::kNone, lift_scene});
    plan.segments.push_back(
        {SegmentKind::kTransfer, item_, false,
         shortcut(held_checker, record.transfer.path, 400 + salt, &record.transfer_shortcut),
         SegmentAction::kNone, held_scene});
    plan.segments.push_back(
        {SegmentKind::kPlace, item_, true, place->down, SegmentAction::kRelease, place_scene});
    plan.segments.push_back(
        {SegmentKind::kRetreat, item_, true, place->up, SegmentAction::kNone, retreat_scene});
    if (o_.return_home) {
      const CollisionChecker after_checker = checker(after_scene);
      const std::array<JointVector, 1> goal{o_.start};
      PlanResult r = transit(after_checker, place->up.back(), goal, 500 + salt);
      if (!r.success()) {
        plan.failure = std::string("return home: ") + toString(r.status);
        return false;
      }
      plan.segments.push_back({SegmentKind::kReturn, -1, false,
                               shortcut(after_checker, r.path, 600 + salt, nullptr),
                               SegmentAction::kNone, after_scene});
    }
    plan.boxes.push_back(std::move(record));
    return true;
  }

  const CollisionChecker& cell_;
  std::span<const int> box_ids_;
  const sim::Scenario& scenario_;
  int item_;
  std::span<const sim::HandoverSpot> handover_;
  const PickPlaceOptions& o_;
  UrAnalyticIk ik_;
  std::vector<double> heights_;   // pre-grasp / pre-place heights: preferred, then fallback
  std::vector<double> lifts_;     // lift off the shelf
  std::vector<double> retreats_;  // up from the counter after the release
};

}  // namespace

PickPlacePlan planFetch(const CollisionChecker& cell, std::span<const int> box_ids,
                        const sim::Scenario& scenario, int item,
                        std::span<const sim::HandoverSpot> handover,
                        const PickPlaceOptions& options) {
  return Fetcher(cell, box_ids, scenario, item, handover, options).run();
}

}  // namespace amc::planning
