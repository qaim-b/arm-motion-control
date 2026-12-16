#include <array>
#include <stdexcept>
#include <string>

#include <amc/collision/robot_geometry.hpp>

namespace amc::collision {
namespace {

struct RawCapsule {
  const char* name;
  const char* body;
  int link;
  std::array<double, 3> a;
  std::array<double, 3> b;
  double radius;
};

constexpr RawCapsule kUr5eCapsules[] = {
#include "ur5e_capsules.inc"
};

RobotBody bodyFromLabel(std::string_view label) {
  for (int i = 0; i < kNumRobotBodies; ++i) {
    const auto body = static_cast<RobotBody>(i);
    if (toString(body) == label) return body;
  }
  throw std::invalid_argument("ur5eCapsules: unknown body '" + std::string(label) + "'");
}

}  // namespace

std::string_view toString(RobotBody body) noexcept {
  switch (body) {
    case RobotBody::kBase:
      return "base";
    case RobotBody::kShoulder:
      return "shoulder";
    case RobotBody::kUpperArm:
      return "upper_arm";
    case RobotBody::kForearm:
      return "forearm";
    case RobotBody::kWrist1:
      return "wrist_1";
    case RobotBody::kWrist2:
      return "wrist_2";
    case RobotBody::kWrist3:
      return "wrist_3";
    case RobotBody::kTool:
      return "tool";
    case RobotBody::kHeldBox:
      return "held_box";
  }
  return "?";
}

RobotGeometry ur5eCapsules() {
  RobotGeometry geometry;
  for (const RawCapsule& raw : kUr5eCapsules) {
    LinkCapsule c;
    c.name = raw.name;
    c.body = bodyFromLabel(raw.body);
    c.link = raw.link;
    c.a = Vector3(raw.a[0], raw.a[1], raw.a[2]);
    c.b = Vector3(raw.b[0], raw.b[1], raw.b[2]);
    c.radius = raw.radius;
    geometry.capsules.push_back(c);
  }
  return geometry;
}

}  // namespace amc::collision
