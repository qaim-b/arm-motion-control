#pragma once
// Seeded, deterministic depalletising scenario: which boxes sit where on the pallet.
//
// Layout: boxes stack in a 2 x 2 grid of columns centred on the pallet's top face, filled one
// layer at a time (box i goes to column i % 4, layer i / 4). Every edge length is drawn from
// [min_box_size, max_box_size] and every mass from [min_box_mass, max_box_mass], with a small
// yaw (+-2 deg) and position (+-5 mm) jitter.
//
// Reach: a candidate box is accepted only if
//   1. the centre of its top face (the suction grasp point) is within `reach` (UR5e rated reach,
//      0.85 m) of the shoulder centre (joint-1 axis at the height of joint 2), and
//   2. the optional `accept` predicate agrees. Simulation::create passes
//      topDownGraspAcceptor(): the top-down suction grasp must have an in-limit, non-singular
//      analytic IK solution. Rule 1 alone is not enough: a high box in the far column can be
//      within 0.85 m and still be out of reach with the tool pointing down.
// A rejected box is redrawn from the same random stream, so the result stays deterministic;
// Scenario::redraws counts how often that happened.
//
// Determinism: the random stream is std::mt19937_64 (fully specified by the C++ standard) with
// our own mapping to [0, 1), and every draw is a separate statement (argument evaluation order
// is unspecified in C++, and gcc and clang differ), so the same seed gives the same boxes with
// gcc and clang.

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <amc/core/types.hpp>

namespace amc::sim {

/// Absolute path of models/cell.xml in this source tree (compiled in).
[[nodiscard]] std::string defaultCellXmlPath();

struct ScenarioConfig {
  std::uint64_t seed = 0;
  int n_boxes = 12;            ///< 1..16 (at most 4 layers of 4)
  double min_box_size = 0.20;  ///< m, per edge
  double max_box_size = 0.35;
  double min_box_mass = 0.5;  ///< kg
  double max_box_mass = 4.0;
  double reach = 0.85;  ///< m, from the shoulder centre to each box's grasp point
  std::string cell_xml = defaultCellXmlPath();
};

struct BoxSpec {
  std::string name;                ///< MuJoCo body name: box_00, box_01, ...
  Vector3 size = Vector3::Zero();  ///< full edge lengths in the box frame (m)
  double mass = 0;                 ///< kg
  Pose pose = Pose::Identity();    ///< initial pose of the box centre, world frame
  int column = 0;                  ///< 0..3
  int layer = 0;                   ///< 0 = on the pallet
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

/// Static cell geometry the generator needs, read from the compiled cell model.
struct CellGeometry {
  Pose pallet_top = Pose::Identity();  ///< centre of the pallet's top face, z up (world)
  double pallet_half_x = 0;            ///< half extents of the pallet top (m)
  double pallet_half_y = 0;
  Vector3 shoulder_center = Vector3::Zero();  ///< joint-1 axis at the height of joint 2 (world)
  /// Centre of the place table's top face (the conveyor belt, geom "table_belt"), z up (M3).
  Pose place_top = Pose::Identity();
  double place_half_x = 0;  ///< half extents of the belt top (m)
  double place_half_y = 0;
};

struct Scenario {
  ScenarioConfig config;
  CellGeometry cell;
  std::vector<BoxSpec> boxes;  ///< stacking order (bottom layer first); pick top layer first
  int redraws = 0;             ///< candidate boxes redrawn (out of reach or not accepted)
};

/// Extra test for a candidate box (see "Reach" above); return false to redraw it.
using BoxAcceptor = std::function<bool(const BoxSpec&)>;

/// Generate the boxes for a cell. Throws std::invalid_argument on a bad config and
/// std::runtime_error if a box cannot be placed after 1000 redraws.
[[nodiscard]] Scenario generateScenario(const ScenarioConfig& config, const CellGeometry& cell,
                                        const BoxAcceptor& accept = {});

}  // namespace amc::sim
