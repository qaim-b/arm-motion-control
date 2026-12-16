#pragma once
// Collision geometry of the arm (M2): capsules fitted to the UR5e meshes, in link frames.
//
// scripts/fit_link_capsules.py fits them to the Menagerie visual meshes (and the suction tool's
// cylinders) and writes models/ur5e_capsules.json plus src/collision/ur5e_capsules.inc; every
// mesh triangle lies inside one capsule of its body (re-checked by
// tests/collision/test_robot_geometry.cpp). The grasped box is not part of this list: it is added
// to the checker at run time (CollisionChecker::attachBox).

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <amc/core/types.hpp>

namespace amc::collision {

/// Robot bodies known to the collision checker. The allowed-collision matrix works at this
/// level; a body can have several capsules.
enum class RobotBody : std::uint8_t {
  kBase = 0,  ///< fixed base (never moves)
  kShoulder,  ///< link 0
  kUpperArm,  ///< link 1
  kForearm,   ///< link 2
  kWrist1,    ///< link 3
  kWrist2,    ///< link 4
  kWrist3,    ///< link 5
  kTool,      ///< suction tool, rigidly on link 5
  kHeldBox,   ///< grasped box, rigidly on link 5 while attached
};
inline constexpr int kNumRobotBodies = 9;

[[nodiscard]] std::string_view toString(RobotBody body) noexcept;
[[nodiscard]] constexpr int index(RobotBody body) noexcept {
  return static_cast<int>(body);
}

/// One capsule rigidly attached to a link.
struct LinkCapsule {
  std::string name;
  RobotBody body = RobotBody::kBase;
  int link = -1;  ///< frame it moves with: -1 = base (fixed in the world), 0..5 = joint link
  Vector3 a = Vector3::Zero();  ///< segment end points in that link's frame (FkResult::link)
  Vector3 b = Vector3::Zero();  ///<   or, for link -1, in the base frame (RobotModel::worldTBase)
  double radius = 0.0;
};

struct RobotGeometry {
  std::vector<LinkCapsule> capsules;
};

/// The fitted UR5e + suction tool capsules (models/ur5e_capsules.json).
[[nodiscard]] RobotGeometry ur5eCapsules();

}  // namespace amc::collision
