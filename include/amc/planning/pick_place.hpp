#pragma once
// Pick-place sequencer (M3): plans the whole depalletising run as a list of joint-space
// waypoint segments.
//
// Pick order: the free boxes (nothing stacked on them) are tried highest top face first, and the
// first one that can be planned is taken. Usually that is the highest box, so the tool comes
// down from above into free space. A box is deferred when no plan exists for it yet: with a
// 12-box pallet the top layer is at shoulder height, and reaching the far boxes means leaning
// the upper arm over the near ones, so the near ones go first. The lift height always clears
// every remaining box, whichever order results.
//
// For each box, eight steps (PLAN.md): approach, descend, grasp, lift, transit, descend, release,
// retreat. They become six segments; grasp and release are actions at the end of a segment:
//   kApproach  free transit to the pre-grasp (RRT-Connect to a goal set, then shortcuts)
//   kDescend   straight down to the grasp (Cartesian, one IK branch)      -> action kGrasp
//              from approach_distance above it (min_approach_distance where that is out of
//              reach)
//   kLift      straight up with the box, until its bottom clears every remaining box (or, if
//              that is out of reach, by min_lift, leaving the way out to the transfer planner)
//   kTransfer  free transit holding the box to above the place pose (goal set, shortcuts)
//   kPlace     straight down to the release pose                          -> action kRelease
//   kRetreat   straight up without the box
// and after the last box (optionally) kReturn: free transit back to the start configuration.
//
// Goal sets. Pick: 4 grasp yaws (quarter turns about the box's z axis) x up to 8 IK branches.
// A (yaw, branch) candidate is kept only if its whole descent and lift are feasible on that
// branch; its pre-grasp configuration is then a goal of the approach query. The planner picks
// the candidate it reaches (nearest first, see rrt_connect.hpp). Place: 4 box yaws on the belt
// (box edges along the belt) x 8 branches, each with feasible descent and retreat.
//
// Allowed contacts. Intended contacts are allowed per segment, nothing else:
//   kDescend  tool <-> the box being picked;
//   kLift     held box <-> what it was resting on (the box below or the pallet deck);
//   kPlace    held box <-> the belt;
//   kRetreat  tool <-> the box just released.
// The conveyor carries each placed box away: it is an obstacle during its retreat only.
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

/// The collision world during one segment, relative to the cell checker (static obstacles plus
/// every scenario box at its initial pose).
struct SceneState {
  std::vector<int> removed_boxes;      ///< scenario boxes gone from the pallet (incl. a held one)
  int held_box = -1;                   ///< scenario index of the box on the tool, or -1
  Pose tool_T_box = Pose::Identity();  ///< held box centre in the tool (TCP) frame
  int placed_box = -1;                 ///< box standing on the belt during this segment, or -1
  Pose placed_box_pose = Pose::Identity();  ///< its world pose
  /// (robot body, obstacle name) pairs allowed to touch during this segment.
  std::vector<std::pair<collision::RobotBody, std::string>> allowed_contacts;
};

struct PathSegment {
  SegmentKind kind = SegmentKind::kApproach;
  int box = -1;                        ///< scenario box index (-1 for kReturn)
  bool cartesian = false;              ///< straight tool line: do not shortcut or re-plan
  std::vector<JointVector> waypoints;  ///< straight joint-space edges between them
  SegmentAction action_at_end = SegmentAction::kNone;
  SceneState scene;
};

/// What was chosen for one box.
struct BoxPlan {
  int box = -1;
  int grasp_yaw = 0;  ///< grasp rotated by grasp_yaw * 90 deg about the box z axis
  IkBranch pick_branch;
  int place_yaw = 0;  ///< box placed with yaw place_yaw * 90 deg (belt frame)
  IkBranch place_branch;
  Pose tool_T_box = Pose::Identity();
  Pose place_pose = Pose::Identity();  ///< world pose of the box centre at release
  double lift_height = 0.0;            ///< m (full lift, or min_lift as the fallback)
  bool full_lift = true;               ///< false: the min_lift fallback was used
  double approach_height = 0.0;        ///< m, pre-grasp height above the grasp pose
  int pick_candidates = 0;             ///< valid (yaw, branch) pick goals
  int place_candidates = 0;
  PlanResult approach;  ///< RRT-Connect result before shortcutting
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
  double min_approach_distance = 0.05;  ///< m, pre-grasp fallback where 0.10 is out of reach
  double retreat_distance = 0.10;       ///< m, straight up after release
  double min_lift = 0.05;               ///< m, also the fallback lift
  double lift_clearance = 0.03;         ///< m, lifted box bottom above the highest remaining box
  double place_clearance = 0.002;       ///< m, box bottom above the belt at release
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
  int deferrals = 0;           ///< times a preferred box could not be planned yet and was skipped
  double planning_time = 0.0;  ///< s
};

/// Boxes not in `removed` with nothing stacked on them, highest top face first (ties: lower
/// index first). The sequencer tries them in this order.
[[nodiscard]] std::vector<int> freeBoxesByPreference(const sim::Scenario& scenario,
                                                     std::span<const int> removed);

/// The preferred pick order if every box were pickable when its turn comes: repeatedly the
/// first of freeBoxesByPreference. planPickPlace may defer boxes (see above).
[[nodiscard]] std::vector<int> pickOrder(const sim::Scenario& scenario);

/// Plan the full sequence. `cell` holds the static cell and every scenario box as an obstacle;
/// box_ids[i] is the obstacle id of scenario box i (sim::makeCellCollisionModel builds both).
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
