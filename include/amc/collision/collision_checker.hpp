#pragma once
// Robot collision checker (M2): the arm's capsules (+ grasped box) against themselves and a set
// of static obstacles, with an allowed-collision matrix (ACM) and an AABB broad phase.
//
// What is checked at a configuration q:
//   robot vs environment  every robot part against every enabled obstacle, unless the pair
//                         (robot body, obstacle) is allowed. The fixed base is static, so it
//                         is never checked against the environment.
//   self                  every pair of robot parts on different bodies, unless allowed.
//                         Allowed by default: bodies that are kinematic neighbours (base-shoulder,
//                         shoulder-upper arm, ..., wrist 3-tool, tool-held box); wrist 2-tool,
//                         whose distance is constant (the tool is symmetric about joint 6's
//                         axis); wrist 1-wrist 3 and wrist 1-tool, which provably never touch
//                         (they depend on q5, q6 only; see the M2 note and the tests).
//   grasped box           attachBox() adds the box as a robot part on link 5 (body kHeldBox). It
//                         is then checked against the environment, the remaining boxes and every
//                         robot link except the tool.
// "Collision" means signed distance <= margin (distance.hpp). Queries are noexcept,
// allocation-free and const (no mutable state), so one checker can be shared by threads.
//
// Broad phase: one AABB around the whole arm against each obstacle's AABB, then per-part AABBs,
// all grown by the margin; only overlapping pairs reach the narrow phase (distance.hpp).
//
// The checker also maintains the displacement bound used for edge checking (path_check.hpp):
//   any point of the robot (including the grasped box) moves at most
//   sum_i R_i |dq_i|  for a straight joint-space step dq.
// R_i is derived from link lengths when the geometry changes; see displacement_bound.cpp and
// docs/notes/M2-collision.md for the derivation.

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <amc/collision/robot_geometry.hpp>
#include <amc/collision/shapes.hpp>
#include <amc/core/types.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/model/robot_model.hpp>

namespace amc::collision {

/// Upper bound on how far any robot point moves for a straight joint-space step dq:
///   |dp| <= sum_i radius[i] * |dq_i|.
struct DisplacementBound {
  JointVector radius = JointVector::Zero();  ///< R_i in metres (see the M2 note)
  [[nodiscard]] double operator()(const JointVector& dq) const noexcept {
    return radius.dot(dq.cwiseAbs());
  }
};

/// Compute R_i for robot parts given in link frames (link >= 0; base parts are ignored since
/// they never move). For a part on link k and a joint i <= k:
///   k == i: max distance of the part from axis i, measured in link i's frame (exact);
///   k  > i: dist(o_{i+1}, axis_i) + sum_{j=i+1}^{k-1} |o_{j+1} - o_j| + max_{x in part} |x - o_k|
/// with o_j = anchor of joint j. Every term is a fixed length in one link frame, so the bound
/// holds for every configuration.
struct BoundPart {
  int link = 0;
  Shape shape;  ///< in the link frame
};
[[nodiscard]] DisplacementBound computeDisplacementBound(const RobotModel& robot,
                                                         const std::vector<BoundPart>& parts);

struct Obstacle {
  std::string name;
  Shape shape;
  Aabb aabb;
  bool enabled = true;
  std::uint16_t allowed_bodies = 0;  ///< bit index(body) set: that robot body may touch it
};

struct HeldBox {
  Pose tool_T_box = Pose::Identity();  ///< box centre in the tool (TCP) frame
  Vector3 half_extents = Vector3::Zero();
  int obstacle = -1;  ///< obstacle it was picked from (disabled while held), or -1
};

/// The closest checked pair at a configuration.
struct ClearanceReport {
  double distance = std::numeric_limits<double>::infinity();  ///< signed (distance.hpp)
  RobotBody body = RobotBody::kBase;
  bool self = false;  ///< true: other_body is the other side; false: obstacle is
  RobotBody other_body = RobotBody::kBase;
  int obstacle = -1;
};

class CollisionChecker {
 public:
  static constexpr int kMaxParts = 24;

  /// Throws std::invalid_argument if the geometry has more than kMaxParts - 1 capsules or a
  /// capsule's link is outside -1..5.
  CollisionChecker(const RobotModel& robot, const RobotGeometry& geometry);

  // ------------------------------------------------------------------ environment
  /// Adds an obstacle (enabled, nothing allowed) and returns its id. Names must be unique.
  int addObstacle(std::string name, const Shape& shape);
  [[nodiscard]] int findObstacle(std::string_view name) const noexcept;  ///< -1 if absent
  [[nodiscard]] int numObstacles() const noexcept { return static_cast<int>(obstacles_.size()); }
  [[nodiscard]] const Obstacle& obstacle(int id) const {
    return obstacles_.at(static_cast<std::size_t>(id));
  }
  void setObstacleEnabled(int id, bool enabled);
  void setObstacleShape(int id, const Shape& shape);

  // ------------------------------------------------------------------ allowed collisions
  void setAllowed(RobotBody a, RobotBody b, bool allowed);
  void setAllowed(RobotBody body, int obstacle, bool allowed);
  [[nodiscard]] bool isAllowed(RobotBody a, RobotBody b) const noexcept;
  [[nodiscard]] bool isAllowed(RobotBody body, int obstacle) const noexcept;

  // ------------------------------------------------------------------ grasped box
  /// Attach a box to the tool. If `obstacle` >= 0 that obstacle (the box where it stood) is
  /// disabled. Replaces any held box. Updates the displacement bound.
  void attachBox(const Pose& tool_T_box, const Vector3& half_extents, int obstacle = -1);
  /// Remove the held box from the robot. The obstacle it came from stays disabled: move and
  /// re-enable it with setObstacleShape / setObstacleEnabled if it should become an obstacle.
  void detachBox();
  [[nodiscard]] const std::optional<HeldBox>& heldBox() const noexcept { return held_; }

  // ------------------------------------------------------------------ queries
  /// True iff every checked pair has signed distance > margin.
  [[nodiscard]] bool isCollisionFree(const JointVector& q, double margin = 0.0) const noexcept;
  [[nodiscard]] bool isCollisionFree(const FkResult& fk, double margin = 0.0) const noexcept;
  /// Smallest signed distance over all checked pairs, and which pair it is.
  [[nodiscard]] ClearanceReport clearance(const JointVector& q) const noexcept;

  [[nodiscard]] const DisplacementBound& displacementBound() const noexcept { return bound_; }
  [[nodiscard]] const RobotModel& robot() const noexcept { return robot_; }

  /// Robot parts (capsules, then the held box if any), for tests and visualisation.
  [[nodiscard]] int numParts() const noexcept { return num_parts_; }
  [[nodiscard]] RobotBody partBody(int i) const noexcept {
    return parts_[static_cast<std::size_t>(i)].body;
  }
  [[nodiscard]] int partLink(int i) const noexcept {
    return parts_[static_cast<std::size_t>(i)].link;
  }
  [[nodiscard]] Shape partShape(const FkResult& fk, int i) const noexcept;

 private:
  struct Part {
    RobotBody body = RobotBody::kBase;
    int link = -1;
    Shape local;  // in the link frame (base: in the world, precomputed)
  };

  void rebuild();
  void placeParts(const FkResult& fk, std::array<Shape, kMaxParts>& world,
                  std::array<Aabb, kMaxParts>& boxes, Aabb& all) const noexcept;

  RobotModel robot_;
  std::vector<LinkCapsule> capsules_;
  std::array<Part, kMaxParts> parts_{};
  int num_parts_ = 0;
  std::vector<Obstacle> obstacles_;
  std::array<std::uint16_t, kNumRobotBodies> self_allowed_{};  // bit b: allowed with body b
  std::vector<std::array<std::uint8_t, 2>> self_pairs_;        // part pairs to check
  std::optional<HeldBox> held_;
  DisplacementBound bound_;
};

}  // namespace amc::collision
