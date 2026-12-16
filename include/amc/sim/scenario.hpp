#pragma once
// Seeded, deterministic kitchen scenario: which groceries stand where on the counter, and where
// on the shelves they can go.
//
// Items. Every grocery item is modelled as a box (the collision checker's oriented box). Each one
// is a kind from a fixed catalogue (groceryCatalogue(): cereal box, milk carton, tea box, ...),
// with the kind's nominal size scaled by +-6 % per edge, a mass from the kind's range, and the
// kind's muted colour with a small shade jitter. Items stand upright on the counter top.
//
// Placement on the counter. A candidate item gets a random position inside the "staging_area"
// site and a random yaw, and is accepted only if
//   1. its footprint lies inside the staging area;
//   2. it keeps item_gap to every item accepted before it (oriented rectangles, exact test);
//   3. its centre is min_distance..max_distance from the robot's axis (the band of the counter
//      the arm reaches comfortably with the tool pointing down), and the centre of its top face
//      (the suction grasp point) is within `reach` (UR5e rated reach, 0.85 m) of the shoulder;
//   4. all items so far still fit the shelves together (shelvesCanHold): tall items only fit
//      levels with enough headroom, and every level has a fixed number of spots;
//   5. the optional `accept` predicate agrees. Simulation::create passes topDownGraspAcceptor():
//      the top-down suction grasp, and the pose 5 cm above it, must each have an in-limit,
//      non-singular analytic IK solution.
// A rejected candidate is redrawn (kind, size, pose: everything) from the same random stream,
// so the result stays deterministic; Scenario::redraws counts how often that happened.
//
// Shelves. Every "shelf_board_*" box geom of the scene is one shelf level (readCellGeometry).
// Its spots are a row of positions kShelfSpotPitch apart along the board's width. An item fits a
// level if its height leaves kShelfArmHeadroom of free height under the board above (the wrist
// sits 0.22 m above a top-down suction cup; see the kitchen note) and, at some yaw, its width
// fits a spot and its depth the board. The sequencer (planning/pick_place.hpp) chooses the level
// and spot for each item.
//
// Determinism: the random stream is std::mt19937_64 (fully specified by the C++ standard) with
// our own mapping to [0, 1), and every draw is a separate statement (argument evaluation order
// is unspecified in C++, and gcc and clang differ), so the same seed gives the same items with
// gcc and clang.

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <span>
#include <string>
#include <vector>

#include <amc/core/types.hpp>

namespace amc::sim {

/// Absolute path of models/cell.xml in this source tree (compiled in).
[[nodiscard]] std::string defaultCellXmlPath();

/// One kind of grocery item.
struct GroceryKind {
  const char* name;          ///< used in MuJoCo body names: <name>_<index>, e.g. milk_carton_03
  Vector3 size;              ///< nominal edge lengths (m) as it stands; z is the height
  double min_mass;           ///< kg
  double max_mass;           ///< kg
  std::array<float, 3> rgb;  ///< muted base colour
};

/// The fixed catalogue the generator draws from (sizes and masses of common packaged goods).
[[nodiscard]] std::span<const GroceryKind> groceryCatalogue() noexcept;

inline constexpr double kShelfSpotPitch = 0.15;   ///< m, spot spacing along a shelf board
inline constexpr double kShelfSpotGap = 0.035;    ///< m, at least this between neighbouring items
inline constexpr double kShelfFrontInset = 0.03;  ///< m, item front face behind the board edge
inline constexpr double kShelfBackGap = 0.01;     ///< m, at least this behind an item
/// Free height an item needs above it on a shelf: place approach (0.05 m at the least), the
/// wrist above the suction cup (0.22 m to the joint axes + 0.065 m link radius), the planner's
/// 1 cm margin and some room for the forearm to come in under the board above.
inline constexpr double kShelfArmHeadroom = 0.40;

struct ScenarioConfig {
  std::uint64_t seed = 0;
  int n_boxes = 8;             ///< number of grocery items, 1..16
  double item_gap = 0.05;      ///< m, between items on the counter
  double min_distance = 0.28;  ///< m, item centre from the robot's axis (horizontal)
  double max_distance = 0.78;
  double reach = 0.85;  ///< m, from the shoulder centre to each item's grasp point
  std::string cell_xml = defaultCellXmlPath();
};

struct BoxSpec {
  std::string name;                ///< MuJoCo body name: <kind>_<index>, e.g. cereal_box_00
  std::string kind;                ///< GroceryKind::name
  Vector3 size = Vector3::Zero();  ///< full edge lengths in the box frame (m); z is the height
  double mass = 0;                 ///< kg
  Pose pose = Pose::Identity();    ///< initial pose of the box centre, world frame
  std::string support;             ///< obstacle it stands on initially (the counter top)
  std::array<float, 4> rgba{};

  /// Centre of the top face (suction grasp point), world frame.
  [[nodiscard]] Vector3 topCenter() const { return pose * Vector3(0, 0, 0.5 * size.z()); }

  /// Tool pose for a top-down suction grasp, `clearance` metres above the top face: tool z
  /// (suction direction) pointing straight down, tool x along the box's x axis.
  [[nodiscard]] Pose topDownGrasp(double clearance = 0.0) const {
    const Vector3 x = pose.linear().col(0);
    const Vector3 z(0, 0, -1);
    Pose grasp = Pose::Identity();
    grasp.linear().col(0) = x;
    grasp.linear().col(1) = z.cross(x);
    grasp.linear().col(2) = z;
    grasp.translation() = topCenter() + Vector3(0, 0, clearance);
    return grasp;
  }
};

/// One shelf board items are put away on.
struct ShelfLevel {
  std::string board;  ///< geom name; the obstacle a placed item rests on
  /// Centre of the board's top face. x runs along the board's width, y towards its open front
  /// (the side facing the robot), z up.
  Pose top = Pose::Identity();
  double half_width = 0;                                      ///< m, along x
  double half_depth = 0;                                      ///< m, along y
  double headroom = std::numeric_limits<double>::infinity();  ///< m, free height above the top
  std::vector<double> spots;  ///< spot centres along x (level frame), kShelfSpotPitch apart

  /// Tallest item that fits (headroom - kShelfArmHeadroom; infinite without a board above).
  [[nodiscard]] double maxItemHeight() const { return headroom - kShelfArmHeadroom; }
};

/// A shelf level with its spots: as many kShelfSpotPitch-wide spots as fit across the board,
/// centred on it.
[[nodiscard]] ShelfLevel makeShelfLevel(std::string board, const Pose& top, double half_width,
                                        double half_depth, double headroom);

/// True if `item`, turned by yaw_quarters * 90 deg about the vertical in the level frame, fits a
/// spot of `level`: height (headroom), width (spot pitch minus the gap) and depth (board).
[[nodiscard]] bool fitsShelf(const ShelfLevel& level, const BoxSpec& item, int yaw_quarters);
/// fitsShelf for some yaw.
[[nodiscard]] bool fitsShelf(const ShelfLevel& level, const BoxSpec& item);

/// World pose of an item standing in spot `spot` of `level`, turned by yaw_quarters * 90 deg,
/// with its front face kShelfFrontInset behind the board's front edge and its bottom
/// `clearance` above the board.
[[nodiscard]] Pose shelfPose(const ShelfLevel& level, int spot, const BoxSpec& item,
                             int yaw_quarters, double clearance = 0.0);

/// True if every item can be given its own spot on a level it fits (bipartite matching).
[[nodiscard]] bool shelvesCanHold(std::span<const ShelfLevel> levels,
                                  std::span<const BoxSpec> items);

/// Static scene geometry the generator and the sequencer need, read from the compiled model.
struct CellGeometry {
  Pose counter_top = Pose::Identity();  ///< centre of the counter's top face, z up (world)
  std::string counter;                  ///< its geom name (the items' support)
  Pose staging = Pose::Identity();      ///< "staging_area" site: centre on the counter, z up
  double staging_half_x = 0;            ///< half extents of the staging area (m)
  double staging_half_y = 0;
  Vector3 robot_axis = Vector3::Zero();       ///< a point on joint 1's axis (the base origin)
  Vector3 shoulder_center = Vector3::Zero();  ///< joint-1 axis at the height of joint 2 (world)
  std::vector<ShelfLevel> shelves;            ///< lowest first
};

struct Scenario {
  ScenarioConfig config;
  CellGeometry cell;
  std::vector<BoxSpec> boxes;  ///< the grocery items, in generation order
  int redraws = 0;             ///< candidate items redrawn (see "Placement on the counter")
};

/// Extra test for a candidate item (see rule 5 above); return false to redraw it.
using BoxAcceptor = std::function<bool(const BoxSpec&)>;

/// Generate the items for a scene. Throws std::invalid_argument on a bad config or a scene
/// without staging area or shelves, and std::runtime_error if an item cannot be placed after
/// kMaxRedraws (2000) redraws.
[[nodiscard]] Scenario generateScenario(const ScenarioConfig& config, const CellGeometry& cell,
                                        const BoxAcceptor& accept = {});

}  // namespace amc::sim
