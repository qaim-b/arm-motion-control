#pragma once
// Pick-place sequencer (M3): plans putting the groceries away, from the counter onto the shelves,
// as a list of joint-space waypoint segments.
//
// Pick order: the items still on the counter are tried tallest (highest top face) first, and
// the first one that can be planned is taken. Taking the tall items first keeps the wrist, which
// rides 0.22 m above the suction cup, clear of tall neighbours when the flat items are picked.
// An item is deferred when no plan exists for it yet. The lift height always clears every item
// still on the counter.
//
// Where it goes: every shelf level the item fits (sim::fitsShelf: headroom, spot width, board
// depth), heavy items (>= heavy_item_mass) on the lowest such level first, light ones on the
// highest first. On a level, every free spot at every quarter-turn yaw that fits is a candidate;
// the transfer plans to all of them at once (a goal set), so the planner picks the spot it
// reaches. If a level has no feasible candidate or the transfer fails, the next level is tried.
//
// For each item, eight steps (PLAN.md): approach, descend, grasp, lift, transit, descend,
// release, retreat. They become six segments; grasp and release are actions at the end of a
// segment:
//   kApproach  free transit to the pre-grasp (RRT-Connect to a goal set, then shortcuts)
//   kDescend   straight down to the grasp (Cartesian, one IK branch)      -> action kGrasp
//              from approach_distance above it (min_approach_distance where that is out of
//              reach)
//   kLift      straight up with the item, until its bottom clears every item left on the
//              counter (or, if that is out of reach, by min_lift)
//   kTransfer  free transit holding the item to above its shelf spot (goal set, shortcuts)
//   kPlace     straight down to the release pose                          -> action kRelease
//              from approach_distance above it (min_approach_distance under a low board)
//   kRetreat   straight up without the item, by retreat_distance (or min_approach_distance)
// and after the last item (optionally) kReturn: free transit back to the start configuration.
//
// Goal sets. Pick: 4 grasp yaws (quarter turns about the item's z axis) x up to 8 IK branches.
// A (yaw, branch) candidate is kept only if its whole descent and lift are feasible on that
// branch; its pre-grasp configuration is then a goal of the approach query. The planner picks
// the candidate it reaches (nearest first, see rrt_connect.hpp). Place: free spots x 4 item yaws
// x 8 branches on one level, each with a feasible place descent and retreat.
//
// Allowed contacts. Intended contacts are allowed per segment, nothing else:
//   kDescend  tool <-> the item being picked;
//   kLift     held item <-> what it stood on (the counter top);
//   kPlace    held item <-> its shelf board;
//   kRetreat  tool <-> the item just released.
// Items put away stay on their shelf as obstacles for every later segment.
//
// Every segment records its SceneState, so sceneChecker() can rebuild the exact collision world
// of that segment (e.g. to re-check a smoothed spline through the waypoints later).

#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <amc/collision/collision_checker.hpp>
#include <amc/core/types.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/planning/cartesian_path.hpp>
#include <amc/planning/goal_set.hpp>
#include <amc/planning/rrt_connect.hpp>
#include <amc/planning/shortcut.hpp>
#include <amc/sim/scenario.hpp>

namespace amc::planning {

enum class SegmentKind : std::uint8_t {
  kApproach,
  kDescend,
  kLift,
  kTransfer,
  kPlace,
  kRetreat,
  kReturn,
};
[[nodiscard]] const char* toString(SegmentKind kind) noexcept;

/// Done when the robot reaches the last waypoint of the segment.
enum class SegmentAction : std::uint8_t { kNone, kGrasp, kRelease };

/// An item standing on a shelf.
struct PlacedBox {
  int box = -1;                  ///< scenario index
  Pose pose = Pose::Identity();  ///< world pose of its centre
};

/// The collision world during one segment, relative to the cell checker (static obstacles plus
/// every scenario item at its initial pose on the counter).
struct SceneState {
  std::vector<int> removed_boxes;      ///< items gone from the counter (incl. a held one)
  int held_box = -1;                   ///< scenario index of the item on the tool, or -1
  Pose tool_T_box = Pose::Identity();  ///< held item centre in the tool (TCP) frame
  std::vector<PlacedBox> placed;       ///< items on the shelves (obstacles at these poses)
  /// (robot body, obstacle name) pairs allowed to touch during this segment.
  std::vector<std::pair<collision::RobotBody, std::string>> allowed_contacts;
};

struct PathSegment {
  SegmentKind kind = SegmentKind::kApproach;
  int box = -1;                        ///< scenario item index (-1 for kReturn)
  bool cartesian = false;              ///< straight tool line: do not shortcut or re-plan
  std::vector<JointVector> waypoints;  ///< straight joint-space edges between them
  SegmentAction action_at_end = SegmentAction::kNone;
  SceneState scene;
};

/// What was chosen for one item.
struct BoxPlan {
  int box = -1;
  int grasp_yaw = 0;  ///< grasp rotated by grasp_yaw * 90 deg about the item's z axis
  IkBranch pick_branch;
  int place_level = -1;  ///< index into scenario.cell.shelves
  int place_spot = -1;   ///< index into that level's spots
  int place_yaw = 0;     ///< item turned by place_yaw * 90 deg in the level frame
  IkBranch place_branch;
  Pose tool_T_box = Pose::Identity();
  Pose place_pose = Pose::Identity();  ///< world pose of the item centre at release
  double lift_height = 0.0;            ///< m (full lift, or min_lift as the fallback)
  bool full_lift = true;               ///< false: the min_lift fallback was used
  double approach_height = 0.0;        ///< m, pre-grasp height above the grasp pose
  double place_height = 0.0;           ///< m, pre-place height above the release pose
  double retreat_height = 0.0;         ///< m, retreat height above the release pose
  int pick_candidates = 0;             ///< valid (yaw, branch) pick goals
  int place_candidates = 0;            ///< valid (spot, yaw, branch) place goals on its level
  int levels_tried = 0;                ///< shelf levels tried before this one succeeded, + 1
  PlanResult approach;                 ///< RRT-Connect result before shortcutting
  PlanResult transfer;
  ShortcutStats approach_shortcut;
  ShortcutStats transfer_shortcut;
};

struct PickPlaceOptions {
  PickPlaceOptions();
  RrtConnectOptions rrt;                ///< transits (margin, step, time limit per attempt)
  ShortcutOptions shortcut;             ///< applied to transits (margin taken from rrt)
  CartesianOptions cartesian;           ///< descents, lifts, retreats
  GoalSetOptions goal;                  ///< IK filtering of grasp / place poses
  double approach_distance = 0.10;      ///< m, pre-grasp and pre-place height above the pose
  double min_approach_distance = 0.05;  ///< m, fallback where 0.10 is out of reach or blocked
  double retreat_distance = 0.10;       ///< m, straight up after release
  double min_lift = 0.05;               ///< m, also the fallback lift
  double lift_clearance = 0.03;         ///< m, lifted item bottom above the tallest on the counter
  double place_clearance = 0.002;       ///< m, item bottom above the shelf board at release
  double heavy_item_mass = 0.45;        ///< kg, at least this: lowest fitting shelf first
  int grasp_yaws = 4;
  int place_yaws = 4;
  int max_attempts = 3;  ///< RRT-Connect attempts (new seed each) per transit
  bool return_home = true;
  JointVector start;  ///< default: sim::homeConfiguration()
  std::uint64_t seed = 0;
};

struct PickPlacePlan {
  bool success = false;
  std::string failure;  ///< what failed (empty on success)
  std::vector<PathSegment> segments;
  std::vector<BoxPlan> boxes;  ///< in pick order
  int deferrals = 0;           ///< times a preferred item could not be planned yet and was skipped
  double planning_time = 0.0;  ///< s
};

/// Items not in `removed`, highest top face first (ties: lower index first). The sequencer tries
/// them in this order.
[[nodiscard]] std::vector<int> freeBoxesByPreference(const sim::Scenario& scenario,
                                                     std::span<const int> removed);

/// The preferred pick order if every item were pickable when its turn comes: repeatedly the
/// first of freeBoxesByPreference. planPickPlace may defer items (see above).
[[nodiscard]] std::vector<int> pickOrder(const sim::Scenario& scenario);

/// Shelf levels `item` fits, in the order the sequencer tries them (see "Where it goes").
[[nodiscard]] std::vector<int> shelfPreference(const sim::Scenario& scenario, int item,
                                               double heavy_item_mass);

/// Plan the full sequence. `cell` holds the static scene and every scenario item as an obstacle;
/// box_ids[i] is the obstacle id of scenario item i (sim::makeCellCollisionModel builds both).
[[nodiscard]] PickPlacePlan planPickPlace(const collision::CollisionChecker& cell,
                                          std::span<const int> box_ids,
                                          const sim::Scenario& scenario,
                                          const PickPlaceOptions& options = {});

/// The collision checker of one segment's scene (copy of `cell`, modified).
[[nodiscard]] collision::CollisionChecker sceneChecker(const collision::CollisionChecker& cell,
                                                       std::span<const int> box_ids,
                                                       const sim::Scenario& scenario,
                                                       const SceneState& scene);

}  // namespace amc::planning
