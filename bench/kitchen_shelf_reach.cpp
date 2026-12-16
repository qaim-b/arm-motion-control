// Kitchen scene: can the arm put an item on every shelf spot? (design scan for the shelf unit)
//
//   kitchen_shelf_reach [out_dir=docs/results/kitchen]
//
// For each shelf level of models/cell.xml, each spot, and a range of item heights (up to the
// tallest the level takes) and depths, this counts the place candidates the sequencer could use
// on an empty shelf: (item yaw, IK branch) pairs of the top-down release pose with a straight
// place descent from 10 cm above the release pose, or 5 cm (the sequencer's fallback), that is
// collision-free with the item on the tool (item-board contact allowed, as in kPlace) and whose
// top end, the pre-place pose, is at least 1 cm from everything. These are the tests
// planning/pick_place.cpp applies to a place candidate, except the retreat (the same line
// without the item) and the neighbouring items, which a full sequence adds (bench/m3_sequence).
//
// The scan is repeated with the whole shelf unit moved towards and away from the robot, to show
// why it stands where it does. Writes shelf_reach.txt to out_dir. Exit code 0 only if, as built,
//   * the level that takes every item (the most headroom) has a candidate at every spot for
//     every tested item, and
//   * on every level, every tested item the level takes has a candidate at one or more spots.
// A level can have spots out of reach for some items (deep ones on the low level): the
// sequencer then uses another free spot or the next level (level_fallbacks in m3_sequence).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <amc/collision/collision_checker.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/planning/cartesian_path.hpp>
#include <amc/planning/goal_set.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

namespace {

using namespace amc;

struct ModelDeleter {
  void operator()(mjModel* m) const noexcept { mj_deleteModel(m); }
};
struct SpecDeleter {
  void operator()(mjSpec* s) const noexcept { mj_deleteSpec(s); }
};
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;

// models/cell.xml with the shelf unit moved by dx along world x (+x is towards the robot).
ModelPtr cellWithShelfShift(double dx) {
  std::array<char, 1024> error{};
  std::unique_ptr<mjSpec, SpecDeleter> spec(mj_parseXML(
      sim::defaultCellXmlPath().c_str(), nullptr, error.data(), static_cast<int>(error.size())));
  if (!spec) throw std::runtime_error(std::string("cell.xml: ") + error.data());
  mjsBody* unit = mjs_findBody(spec.get(), "shelf_unit");
  if (unit == nullptr) throw std::runtime_error("cell.xml has no body shelf_unit");
  unit->pos[0] += dx;
  ModelPtr model(mj_compile(spec.get(), nullptr));
  if (!model) throw std::runtime_error("cell.xml variant does not compile");
  return model;
}

struct LevelSummary {
  int cases = 0;              // (spot, item) combinations, items the level takes
  int placeable = 0;          // with at least one candidate
  int shallow_cases = 0;      // the same for items at most 0.10 m deep
  int shallow_placeable = 0;  //
  int items = 0;              // (height, depth) items the level takes
  int items_with_a_spot = 0;  // with a candidate at one or more spots
  int with_10cm = 0;          // cases with a candidate whose descent starts 10 cm above
  int min_candidates = 1 << 20;
};

constexpr std::array<double, 8> kHeights{0.045, 0.08, 0.11, 0.14, 0.165, 0.19, 0.22, 0.265};
constexpr std::array<double, 3> kDepths{0.06, 0.10, 0.20};
constexpr double kAcross = 0.07;           // m, item width across the spot
constexpr double kPlaceClearance = 0.002;  // m, as PickPlaceOptions::place_clearance
constexpr double kMargin = 0.01;           // m, pre-place clearance (the planner's margin)

LevelSummary scanLevel(const collision::CollisionChecker& base, const UrAnalyticIk& ik,
                       const sim::ShelfLevel& level, std::string& detail) {
  LevelSummary s;
  planning::GoalSetOptions at_pose;
  at_pose.margin = -1.0;  // the descent checks collisions, as in the sequencer
  for (double h : kHeights) {
    if (h > level.maxItemHeight()) continue;
    for (double depth : kDepths) {
      char row[64];
      std::snprintf(row, sizeof(row), "    h %.3f d %.2f:", h, depth);
      detail += row;
      bool some_spot = false;
      for (std::size_t spot = 0; spot < level.spots.size(); ++spot) {
        sim::BoxSpec item;
        item.size = Vector3(kAcross, depth, h);
        int candidates = 0;
        bool ten = false;
        for (int quarter = 0; quarter < 4; ++quarter) {
          if (!sim::fitsShelf(level, item, quarter)) continue;
          item.pose = sim::shelfPose(level, static_cast<int>(spot), item, quarter, kPlaceClearance);
          const Pose tool = item.topDownGrasp();
          collision::CollisionChecker held = base;
          held.attachBox(tool.inverse() * item.pose, 0.5 * item.size);
          collision::CollisionChecker place = held;
          place.setAllowed(collision::RobotBody::kHeldBox, place.findObstacle(level.board), true);
          const std::array<Pose, 1> poses{tool};
          for (const planning::GoalCandidate& g :
               planning::goalSet(place, ik, poses, sim::homeConfiguration(), at_pose)) {
            for (double d : {0.10, 0.05}) {
              Pose up = tool;
              up.translation().z() += d;
              const planning::CartesianPath line = planning::planCartesianLine(place, ik, g.q, up);
              if (line.success() && held.isCollisionFree(line.waypoints.back(), kMargin)) {
                ++candidates;
                ten = ten || d > 0.075;
                break;
              }
            }
          }
        }
        ++s.cases;
        if (candidates > 0) ++s.placeable;
        if (depth <= 0.10) {
          ++s.shallow_cases;
          if (candidates > 0) ++s.shallow_placeable;
        }
        some_spot = some_spot || candidates > 0;
        if (ten) ++s.with_10cm;
        s.min_candidates = std::min(s.min_candidates, candidates);
        std::snprintf(row, sizeof(row), " %3d%s", candidates, candidates > 0 && !ten ? "*" : " ");
        detail += row;
      }
      detail += "\n";
      ++s.items;
      if (some_spot) ++s.items_with_a_spot;
    }
  }
  return s;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string out_dir = argc > 1 ? argv[1] : "docs/results/kitchen";

  std::string txt =
      "Kitchen shelf reach (bench/kitchen_shelf_reach): place candidates per shelf spot on an\n"
      "empty shelf, (item yaw, IK branch) pairs with a straight place descent from 10 cm (or 5 "
      "cm,\n"
      "marked *) and a pre-place pose 1 cm clear. Items 0.07 m across; heights h and depths d as\n"
      "listed, each up to what the level takes. Columns are the six spots, left to right.\n";
  bool every_spot = false;  // as built: the level that takes every item, at every spot
  bool every_item = false;  // as built: every item has a spot on every level that takes it
  std::string built_info;
  std::string table =
      "\nSummary by front-edge distance: (spot, item) cases with a candidate, and items with a "
      "candidate at one or more spots\n";
  // Front edge of the unit, as distance from the robot's axis: 0.52 m as built (dx = 0).
  for (double dx : {0.10, 0.05, 0.0, -0.05, -0.10}) {
    const bool as_built = std::abs(dx) < 1e-12;
    const ModelPtr model = cellWithShelfShift(dx);
    const sim::CellGeometry cell = sim::readCellGeometry(*model);
    const sim::CellCollisionModel cm = sim::makeCellCollisionModel(*model, sim::Scenario{});
    const UrAnalyticIk ik(cm.checker.robot());

    char line[320];
    std::snprintf(line, sizeof(line), "\nShelf unit front edge %.2f m from the robot's axis%s\n",
                  0.52 - dx, as_built ? " (as built)" : "");
    txt += line;
    std::snprintf(line, sizeof(line), "  %.2f m%s", 0.52 - dx, as_built ? " (as built):" : ":");
    table += line;
    bool spots_ok = true;
    bool items_ok = true;
    for (std::size_t l = 0; l < cell.shelves.size(); ++l) {
      const sim::ShelfLevel& level = cell.shelves[l];
      std::string detail;
      const LevelSummary s = scanLevel(cm.checker, ik, level, detail);
      std::snprintf(line, sizeof(line),
                    "  level %zu (%s, top z %.2f m, items up to %.2f m): %d of %d cases "
                    "placeable (items up to 0.10 m deep: %d of %d); items with a spot %d of %d; "
                    "%d cases with the 10 cm descent; fewest candidates %d\n",
                    l, level.board.c_str(), level.top.translation().z(), level.maxItemHeight(),
                    s.placeable, s.cases, s.shallow_placeable, s.shallow_cases, s.items_with_a_spot,
                    s.items, s.with_10cm, s.min_candidates);
      txt += line;
      txt += detail;
      std::snprintf(line, sizeof(line), "  level %zu %3d/%-3d items %2d/%-2d", l, s.placeable,
                    s.cases, s.items_with_a_spot, s.items);
      table += line;
      items_ok = items_ok && s.items_with_a_spot == s.items;
      if (level.maxItemHeight() >= kHeights.back()) spots_ok = spots_ok && s.placeable == s.cases;
      if (as_built && s.placeable < s.cases) {
        std::snprintf(line, sizeof(line),
                      "info  As built, level %zu reaches every spot for items up to 0.10 m deep "
                      "(%d of %d cases) but not every spot for 0.20 m deep items (%d of %d)\n",
                      l, s.shallow_placeable, s.shallow_cases, s.placeable - s.shallow_placeable,
                      s.cases - s.shallow_cases);
        built_info += line;
      }
    }
    table += "\n";
    if (as_built) {
      every_spot = spots_ok;
      every_item = items_ok;
    }
  }
  txt += table + "\n";
  txt += std::string(every_spot ? "PASS" : "FAIL") +
         "  As built, the level that takes every item has a place candidate at every spot for "
         "every tested item\n";
  txt += std::string(every_item ? "PASS" : "FAIL") +
         "  As built, every tested item has a place candidate at one or more spots of every "
         "level that takes it\n";
  txt += built_info;
  const bool built_ok = every_spot && every_item;

  std::fputs(txt.c_str(), stdout);
  std::ofstream(out_dir + "/shelf_reach.txt") << txt;
  return built_ok ? 0 : 1;
}
