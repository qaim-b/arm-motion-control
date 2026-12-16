#pragma once
// Collision obstacles of the cell (M2), read from the compiled MuJoCo model and the scenario.
//
// Static obstacles are the geoms of every body that is fixed to the world and not part of the
// arm (counter, wall, shelf unit, basket, floor):
//   box, sphere, capsule  copied exactly;
//   cylinder              replaced by its bounding box (conservative);
//   plane (floor)         replaced by a 10 m x 10 m x 1 m slab just below it.
// Each scenario item becomes one box obstacle named like its MuJoCo body (cereal_box_00, ...).

#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <amc/collision/collision_checker.hpp>
#include <amc/collision/shapes.hpp>
#include <amc/model/robot_model.hpp>
#include <amc/sim/scenario.hpp>

namespace amc::sim {

struct NamedShape {
  std::string name;
  collision::Shape shape;
};

/// Static, non-robot obstacles of a compiled cell model. Throws std::runtime_error on a geom
/// type it cannot represent.
[[nodiscard]] std::vector<NamedShape> staticCellObstacles(const mjModel& model,
                                                          const RobotModel& robot);

/// The collision shape of a box at its scenario (initial) pose.
[[nodiscard]] collision::Shape boxShape(const BoxSpec& box);

/// The arm's operating joint range in the cell: one turn per joint, centred on `center`,
/// intersected with the hardware limits. Joints whose hardware range is at most one turn keep
/// it (the UR5e elbow, +-pi); the others (+-2 pi) get [center - pi, center + pi].
///
/// Why: with +-2 pi, every arm pose exists up to 2^5 times in joint space, and the copies are
/// not connected to each other: the shoulder cannot turn the upper arm down through the
/// counter it stands on, so q2 and q2 + 2 pi lie in different components of the free space. A
/// planner asked to go from one copy to the other must fail. One turn per joint keeps one copy of
/// every pose; where the turn is cut matters only for joints that cannot pass some angle anyway,
/// and operatingRangeCenter() puts the cut exactly there.
struct JointRange {
  JointVector lower;
  JointVector upper;
};
[[nodiscard]] JointRange operatingRange(const RobotModel& robot, const JointVector& center);

/// Centre of the cell's operating range: the home configuration, except wrist 2 (q5) centred
/// on 0. With it, two cuts fall where the arm cannot pass with the planner's 1 cm margin:
///   q2 = home + pi  upper arm straight down, into the counter the arm stands on;
///   q5 = +-pi       wrist folded so that the wrist 2 capsule faces the forearm: their
///                   distance is at most 9 mm for every q4 (see the M3 note), a wall in q5.
/// The other joints (q1, q4, q6) can turn through their cut; one turn still reaches every pose.
[[nodiscard]] JointVector operatingRangeCenter() noexcept;

/// Checker for the UR5e capsules (collision::ur5eCapsules) with the static obstacles and every
/// scenario box added (box i is obstacle `box_ids[i]`). The checker's robot has the operating
/// range operatingRange(robot, operatingRangeCenter()) as its joint limits, so planners, goal
/// sets and Cartesian moves built on it stay inside that range.
struct CellCollisionModel {
  collision::CollisionChecker checker;
  std::vector<int> box_ids;
};
[[nodiscard]] CellCollisionModel makeCellCollisionModel(const mjModel& model,
                                                        const Scenario& scenario);

}  // namespace amc::sim
