#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <amc/collision/collision_checker.hpp>
#include <amc/collision/distance.hpp>

namespace amc::collision {
namespace {

constexpr std::uint16_t bit(RobotBody b) noexcept {
  return static_cast<std::uint16_t>(1U << static_cast<unsigned>(index(b)));
}

// Allowed by default (the evidence is in tests/collision/test_collision_checker.cpp and
// docs/results/m2_self_pairs.csv):
//  * kinematic neighbours (their capsules overlap at the joints);
//  * wrist 2 - tool: only joint 6 lies between them and the tool capsule is a body of revolution
//    about joint 6's axis, so their distance is the same at every configuration (the fitted
//    capsules' end caps overlap by 1.6 cm at all of them). A pair whose distance never changes
//    cannot move into contact, so checking it would only report the fitting artefact;
//  * wrist 1 - wrist 3 and wrist 1 - tool: never in contact. Their relative pose depends on
//    joints 5 and 6 only, and a grid sweep of (q5, q6) with a Lipschitz bound proves a positive
//    minimum distance (>= 0.9 mm and >= 3.1 cm; grid minima 2.1 mm and 3.3 cm). Checking them with
//    a planning margin would be harmful: wrist 1 - wrist 3 comes within 1 cm for a band of q5
//    values, which would cut the q5 axis, and with it the free space, into pieces the planner
//    cannot cross.
constexpr std::array<std::pair<RobotBody, RobotBody>, 11> kAdjacent{{
    {RobotBody::kBase, RobotBody::kShoulder},
    {RobotBody::kShoulder, RobotBody::kUpperArm},
    {RobotBody::kUpperArm, RobotBody::kForearm},
    {RobotBody::kForearm, RobotBody::kWrist1},
    {RobotBody::kWrist1, RobotBody::kWrist2},
    {RobotBody::kWrist2, RobotBody::kWrist3},
    {RobotBody::kWrist3, RobotBody::kTool},
    {RobotBody::kTool, RobotBody::kHeldBox},
    {RobotBody::kWrist2, RobotBody::kTool},
    {RobotBody::kWrist1, RobotBody::kWrist3},
    {RobotBody::kWrist1, RobotBody::kTool},
}};

// Lower bound on the distance between two AABBs (0 if they overlap).
double aabbGap(const Aabb& a, const Aabb& b) noexcept {
  const Vector3 gap = (a.lo - b.hi).cwiseMax(b.lo - a.hi).cwiseMax(0.0);
  return gap.norm();
}

}  // namespace

CollisionChecker::CollisionChecker(const RobotModel& robot, const RobotGeometry& geometry)
    : robot_(robot), capsules_(geometry.capsules) {
  if (static_cast<int>(capsules_.size()) > kMaxParts - 1) {
    throw std::invalid_argument("CollisionChecker: too many capsules");
  }
  for (const LinkCapsule& c : capsules_) {
    if (c.link < -1 || c.link >= kNumJoints) {
      throw std::invalid_argument("CollisionChecker: capsule '" + c.name + "' has a bad link");
    }
    if (c.body == RobotBody::kHeldBox) {
      throw std::invalid_argument("CollisionChecker: kHeldBox is reserved for attachBox()");
    }
  }
  for (const auto& [a, b] : kAdjacent) {
    self_allowed_[static_cast<std::size_t>(index(a))] |= bit(b);
    self_allowed_[static_cast<std::size_t>(index(b))] |= bit(a);
  }
  rebuild();
}

void CollisionChecker::rebuild() {
  num_parts_ = 0;
  std::vector<BoundPart> bound_parts;
  for (const LinkCapsule& c : capsules_) {
    Part& p = parts_[static_cast<std::size_t>(num_parts_++)];
    p.body = c.body;
    p.link = c.link;
    p.local = Shape::capsule(c.a, c.b, c.radius);
    if (c.link < 0) {
      p.local = transformed(robot_.worldTBase(), p.local);  // fixed: store in world
    } else {
      bound_parts.push_back({c.link, p.local});
    }
  }
  if (held_) {
    Part& p = parts_[static_cast<std::size_t>(num_parts_++)];
    p.body = RobotBody::kHeldBox;
    p.link = kNumJoints - 1;
    p.local = Shape::box(robot_.tipTTool() * held_->tool_T_box, held_->half_extents);
    bound_parts.push_back({p.link, p.local});
  }
  bound_ = computeDisplacementBound(robot_, bound_parts);

  self_pairs_.clear();
  for (int i = 0; i < num_parts_; ++i) {
    for (int j = i + 1; j < num_parts_; ++j) {
      const RobotBody a = parts_[static_cast<std::size_t>(i)].body;
      const RobotBody b = parts_[static_cast<std::size_t>(j)].body;
      if (a == b || isAllowed(a, b)) continue;
      // Two fixed parts never change their distance.
      if (parts_[static_cast<std::size_t>(i)].link < 0 &&
          parts_[static_cast<std::size_t>(j)].link < 0) {
        continue;
      }
      self_pairs_.push_back({static_cast<std::uint8_t>(i), static_cast<std::uint8_t>(j)});
    }
  }
}

int CollisionChecker::addObstacle(std::string name, const Shape& shape) {
  if (findObstacle(name) >= 0) {
    throw std::invalid_argument("CollisionChecker: duplicate obstacle '" + name + "'");
  }
  Obstacle o;
  o.name = std::move(name);
  o.shape = shape;
  o.aabb = aabbOf(shape);
  obstacles_.push_back(std::move(o));
  return numObstacles() - 1;
}

int CollisionChecker::findObstacle(std::string_view name) const noexcept {
  for (std::size_t i = 0; i < obstacles_.size(); ++i) {
    if (obstacles_[i].name == name) return static_cast<int>(i);
  }
  return -1;
}

void CollisionChecker::setObstacleEnabled(int id, bool enabled) {
  obstacles_.at(static_cast<std::size_t>(id)).enabled = enabled;
}

void CollisionChecker::setObstacleShape(int id, const Shape& shape) {
  Obstacle& o = obstacles_.at(static_cast<std::size_t>(id));
  o.shape = shape;
  o.aabb = aabbOf(shape);
}

void CollisionChecker::setAllowed(RobotBody a, RobotBody b, bool allowed) {
  auto& ra = self_allowed_[static_cast<std::size_t>(index(a))];
  auto& rb = self_allowed_[static_cast<std::size_t>(index(b))];
  if (allowed) {
    ra = static_cast<std::uint16_t>(ra | bit(b));
    rb = static_cast<std::uint16_t>(rb | bit(a));
  } else {
    ra = static_cast<std::uint16_t>(ra & ~bit(b));
    rb = static_cast<std::uint16_t>(rb & ~bit(a));
  }
  rebuild();
}

void CollisionChecker::setAllowed(RobotBody body, int obstacle, bool allowed) {
  Obstacle& o = obstacles_.at(static_cast<std::size_t>(obstacle));
  o.allowed_bodies = allowed ? static_cast<std::uint16_t>(o.allowed_bodies | bit(body))
                             : static_cast<std::uint16_t>(o.allowed_bodies & ~bit(body));
}

bool CollisionChecker::isAllowed(RobotBody a, RobotBody b) const noexcept {
  return (self_allowed_[static_cast<std::size_t>(index(a))] & bit(b)) != 0;
}

bool CollisionChecker::isAllowed(RobotBody body, int obstacle) const noexcept {
  return (obstacles_[static_cast<std::size_t>(obstacle)].allowed_bodies & bit(body)) != 0;
}

void CollisionChecker::attachBox(const Pose& tool_T_box, const Vector3& half_extents,
                                 int obstacle) {
  if (obstacle >= 0) setObstacleEnabled(obstacle, false);
  held_ = HeldBox{tool_T_box, half_extents, obstacle};
  rebuild();
}

void CollisionChecker::detachBox() {
  held_.reset();
  rebuild();
}

Shape CollisionChecker::partShape(const FkResult& fk, int i) const noexcept {
  const Part& p = parts_[static_cast<std::size_t>(i)];
  return p.link < 0 ? p.local : transformed(fk.link[static_cast<std::size_t>(p.link)], p.local);
}

void CollisionChecker::placeParts(const FkResult& fk, std::array<Shape, kMaxParts>& world,
                                  std::array<Aabb, kMaxParts>& boxes, Aabb& all) const noexcept {
  all.lo = Vector3::Constant(std::numeric_limits<double>::infinity());
  all.hi = -all.lo;
  for (int i = 0; i < num_parts_; ++i) {
    const auto u = static_cast<std::size_t>(i);
    world[u] = partShape(fk, i);
    boxes[u] = aabbOf(world[u]);
    if (parts_[u].link >= 0) {  // the base never meets the environment
      all.lo = all.lo.cwiseMin(boxes[u].lo);
      all.hi = all.hi.cwiseMax(boxes[u].hi);
    }
  }
}

bool CollisionChecker::isCollisionFree(const JointVector& q, double margin) const noexcept {
  FkResult fk;
  forwardKinematics(robot_, q, fk);
  return isCollisionFree(fk, margin);
}

bool CollisionChecker::isCollisionFree(const FkResult& fk, double margin) const noexcept {
  std::array<Shape, kMaxParts> world;
  std::array<Aabb, kMaxParts> boxes;
  Aabb all;
  placeParts(fk, world, boxes, all);

  for (const Obstacle& o : obstacles_) {
    if (!o.enabled || !all.overlaps(o.aabb, margin)) continue;
    for (int i = 0; i < num_parts_; ++i) {
      const auto u = static_cast<std::size_t>(i);
      if (parts_[u].link < 0 || (o.allowed_bodies & bit(parts_[u].body)) != 0) continue;
      if (!boxes[u].overlaps(o.aabb, margin)) continue;
      if (!separatedBy(world[u], o.shape, margin)) return false;
    }
  }
  for (const auto& pair : self_pairs_) {
    const std::size_t i = pair[0];
    const std::size_t j = pair[1];
    if (!boxes[i].overlaps(boxes[j], margin)) continue;
    if (!separatedBy(world[i], world[j], margin)) return false;
  }
  return true;
}

ClearanceReport CollisionChecker::clearance(const JointVector& q) const noexcept {
  FkResult fk;
  forwardKinematics(robot_, q, fk);
  std::array<Shape, kMaxParts> world;
  std::array<Aabb, kMaxParts> boxes;
  Aabb all;
  placeParts(fk, world, boxes, all);

  ClearanceReport report;
  for (int k = 0; k < numObstacles(); ++k) {
    const Obstacle& o = obstacles_[static_cast<std::size_t>(k)];
    if (!o.enabled) continue;
    for (int i = 0; i < num_parts_; ++i) {
      const auto u = static_cast<std::size_t>(i);
      if (parts_[u].link < 0 || (o.allowed_bodies & bit(parts_[u].body)) != 0) continue;
      if (aabbGap(boxes[u], o.aabb) >= report.distance) continue;
      const double d = distance(world[u], o.shape).distance;
      if (d < report.distance) {
        report.distance = d;
        report.body = parts_[u].body;
        report.self = false;
        report.obstacle = k;
      }
    }
  }
  for (const auto& pair : self_pairs_) {
    const std::size_t i = pair[0];
    const std::size_t j = pair[1];
    if (aabbGap(boxes[i], boxes[j]) >= report.distance) continue;
    const double d = distance(world[i], world[j]).distance;
    if (d < report.distance) {
      report.distance = d;
      report.body = parts_[i].body;
      report.self = true;
      report.other_body = parts_[j].body;
      report.obstacle = -1;
    }
  }
  return report;
}

}  // namespace amc::collision
