#include <algorithm>
#include <stdexcept>
#include <string>

#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

namespace amc::sim {
namespace {

Pose poseFromPosQuat(const mjtNum* pos, const mjtNum* quat) {
  Pose T = Pose::Identity();
  T.translation() = Vector3(pos[0], pos[1], pos[2]);
  T.linear() =
      Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized().toRotationMatrix();
  return T;
}

// World pose of a body if neither it nor any ancestor has a joint.
bool staticBodyPose(const mjModel& m, int body, Pose& out) {
  out = Pose::Identity();
  for (int b = body; b != 0; b = m.body_parentid[b]) {
    if (m.body_jntnum[b] != 0) return false;
    out = poseFromPosQuat(m.body_pos + 3 * b, m.body_quat + 4 * b) * out;
  }
  return true;
}

bool inSubtree(const mjModel& m, int body, int root) {
  for (int b = body; b != 0; b = m.body_parentid[b]) {
    if (b == root) return true;
  }
  return false;
}

std::string geomName(const mjModel& m, int g) {
  const char* name = mj_id2name(&m, mjOBJ_GEOM, g);
  return name != nullptr ? std::string(name) : "geom_" + std::to_string(g);
}

}  // namespace

std::vector<NamedShape> staticCellObstacles(const mjModel& m, const RobotModel& robot) {
  std::vector<NamedShape> out;
  const int robot_root = robot.mjBaseBodyId();
  for (int g = 0; g < static_cast<int>(m.ngeom); ++g) {
    const int body = m.geom_bodyid[g];
    if (robot_root >= 0 && inSubtree(m, body, robot_root)) continue;
    Pose world_T_body;
    if (!staticBodyPose(m, body, world_T_body)) continue;  // boxes and other moving bodies
    const Pose T = world_T_body * poseFromPosQuat(m.geom_pos + 3 * g, m.geom_quat + 4 * g);
    const mjtNum* size = m.geom_size + 3 * g;
    collision::Shape shape;
    switch (m.geom_type[g]) {
      case mjGEOM_BOX:
        shape = collision::Shape::box(T, Vector3(size[0], size[1], size[2]));
        break;
      case mjGEOM_CYLINDER:
        shape = collision::Shape::box(T, Vector3(size[0], size[0], size[1]));
        break;
      case mjGEOM_SPHERE:
        shape = collision::Shape::sphere(T.translation(), size[0]);
        break;
      case mjGEOM_CAPSULE:
        shape = collision::Shape::capsule(T * Vector3(0, 0, -size[1]), T * Vector3(0, 0, size[1]),
                                          size[0]);
        break;
      case mjGEOM_PLANE: {
        Pose slab = T;
        slab.translation() = T * Vector3(0, 0, -0.5);
        shape = collision::Shape::box(slab, Vector3(5.0, 5.0, 0.5));
        break;
      }
      default:
        throw std::runtime_error("staticCellObstacles: unsupported geom type for '" +
                                 geomName(m, g) + "'");
    }
    out.push_back({geomName(m, g), shape});
  }
  return out;
}

collision::Shape boxShape(const BoxSpec& box) {
  return collision::Shape::box(box.pose, 0.5 * box.size);
}

JointRange operatingRange(const RobotModel& robot, const JointVector& center) {
  JointRange r{robot.lowerLimits(), robot.upperLimits()};
  for (int j = 0; j < kNumJoints; ++j) {
    if (r.upper[j] - r.lower[j] <= kTwoPi + 1e-6) continue;
    r.lower[j] = std::max(r.lower[j], center[j] - kPi);
    r.upper[j] = std::min(r.upper[j], center[j] + kPi);
  }
  return r;
}

JointVector operatingRangeCenter() noexcept {
  JointVector c = homeConfiguration();
  c[4] = 0.0;
  return c;
}

CellCollisionModel makeCellCollisionModel(const mjModel& model, const Scenario& scenario) {
  RobotModel robot = RobotModel::fromMujoco(model);
  const JointRange range = operatingRange(robot, operatingRangeCenter());
  robot.setPositionLimits(range.lower, range.upper);
  CellCollisionModel cell{collision::CollisionChecker(robot, collision::ur5eCapsules()), {}};
  for (const NamedShape& o : staticCellObstacles(model, robot)) {
    cell.checker.addObstacle(o.name, o.shape);
  }
  for (const BoxSpec& box : scenario.boxes) {
    cell.box_ids.push_back(cell.checker.addObstacle(box.name, boxShape(box)));
  }
  return cell;
}

}  // namespace amc::sim
