#pragma once
// A fixed kitchen for the kitchen helper: named items that live on the shelves, and handover
// spots on the counter where a fetched item is put down for the person who asked for it.
//
// The seeded scenarios (scenario.hpp) put random groceries on the counter for the arm to put
// away. A kitchen is the other way round and is not random: every item has its own shelf spot,
// written in a small text file (models/kitchen/standard.kitchen), and the arm fetches one item at
// a time from there to a handover spot. The cell (counter, wall, shelf unit) is the same
// models/cell.xml.
//
// File format: one record per line, '#' starts a comment, fields are separated by blanks.
//   kitchen <name...>                         a name for logs
//   handover <x> <y> <yaw_deg>                a spot on the counter top (world x, y in m; the
//                                             item's x axis at yaw_deg from world x). Several
//                                             are allowed; a fetch uses the first free one.
//   item <name> <kind> <level> <spot> <turn> <label...>
//        name   MuJoCo body name and the name used in requests (letters, digits, '_')
//        kind   a GroceryKind name (groceryCatalogue()); its nominal size, its mid-range
//               mass and its colour are used
//        level  the shelf board, without the "shelf_board_" prefix (low, mid)
//        spot   0-based spot on that board (ShelfLevel::spots)
//        turn   quarter turns about the vertical in the level frame (0..3), as in shelfPose
//        label  plain words for the phone screen ("Rice", "Breakfast cereal")
// Items are validated against the cell when the scenario is built: the board must exist, the
// item must fit its spot (fitsShelf) and no two items may share a spot.

#include <istream>
#include <string>
#include <vector>

#include <amc/core/types.hpp>
#include <amc/sim/scenario.hpp>

namespace amc::sim {

struct KitchenItem {
  std::string name;
  std::string kind;
  std::string level;  ///< board suffix: "low" means geom "shelf_board_low"
  int spot = 0;
  int turn = 0;
  std::string label;
};

struct HandoverSpot {
  double x = 0;    ///< m, world
  double y = 0;    ///< m, world
  double yaw = 0;  ///< rad
};

struct Kitchen {
  std::string name;
  std::string source;  ///< file it was read from ("" if parsed from a stream)
  std::vector<KitchenItem> items;
  std::vector<HandoverSpot> handover;
};

/// models/kitchen/standard.kitchen in this source tree (compiled in).
[[nodiscard]] std::string standardKitchenPath();

/// Parse a kitchen file. Throws std::runtime_error with the line number on a bad line, an
/// unknown kind, a duplicate name, or a file without items or handover spots.
[[nodiscard]] Kitchen parseKitchen(std::istream& in, const std::string& source = "");
[[nodiscard]] Kitchen loadKitchen(const std::string& path);

/// The scenario of a kitchen in a cell: boxes in file order, each standing in its shelf spot
/// (bottom kStackGap above the board, so it settles in a few steps), supported by its board.
/// Throws std::runtime_error if a board is missing, an item does not fit its spot, or two items
/// share a spot.
[[nodiscard]] Scenario kitchenScenario(const Kitchen& kitchen, const CellGeometry& cell);

/// World pose of `item`'s centre standing at a handover spot, turned by yaw_quarters * 90 deg
/// from the spot's yaw, its bottom `clearance` above the counter top.
[[nodiscard]] Pose handoverPose(const CellGeometry& cell, const HandoverSpot& spot,
                                const BoxSpec& item, int yaw_quarters, double clearance = 0.0);

/// Index of the item called `name`, or -1.
[[nodiscard]] int findItem(const Kitchen& kitchen, const std::string& name);

}  // namespace amc::sim
