#pragma once
// Fetch planner for the kitchen helper: take one item from its shelf spot and put it down at a
// handover spot on the counter, then go back to the start configuration.
//
// It is the pick-place sequencer (pick_place.hpp) run the other way: the pick is on a shelf
// board, the place is on the counter. The plan has the same segments, so everything that runs a
// PickPlacePlan (apps/pick_place_run, the rcs job pipeline) runs a fetch unchanged:
//   kApproach  free transit to above the item (goal set over grasp yaws and IK branches)
//   kDescend   straight down to the grasp                               -> action kGrasp
//   kLift      straight up with the item, approach_distance (min_lift where the board above
//              is in the way)
//   kTransfer  free transit holding the item to above a handover spot (goal set over the item
//              yaws and IK branches at that spot)
//   kPlace     straight down to the release pose on the counter          -> action kRelease
//   kRetreat   straight up without the item
//   kReturn    free transit back to options.start (if options.return_home)
//
// Handover spots are tried in order; a spot is skipped when no candidate there is feasible,
// which is what happens when an earlier fetch left an item on it (that item is an obstacle in
// `cell`). Allowed contacts are the sequencer's: the tool with the item it grasps, the held item
// with the board it is lifted from and with the counter it is put down on, the tool with the
// item just released.

#include <span>

#include <amc/collision/collision_checker.hpp>
#include <amc/planning/pick_place.hpp>
#include <amc/sim/kitchen.hpp>
#include <amc/sim/scenario.hpp>

namespace amc::planning {

/// Plan fetching scenario item `item` to one of `handover` (tried in order). `cell` and
/// `box_ids` as for planPickPlace: every scenario item is an obstacle at its scenario pose in
/// `cell`, and items elsewhere are already moved there by the caller (sceneChecker).
/// The result's single BoxPlan has place_level = -1 and place_spot = the handover index used.
[[nodiscard]] PickPlacePlan planFetch(const collision::CollisionChecker& cell,
                                      std::span<const int> box_ids, const sim::Scenario& scenario,
                                      int item, std::span<const sim::HandoverSpot> handover,
                                      const PickPlaceOptions& options = {});

}  // namespace amc::planning
