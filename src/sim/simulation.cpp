#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/sim/simulation.hpp>

namespace amc::sim {
namespace {

constexpr const char* kToolBody = "suction_tool";
constexpr int kErrorSize = 1024;

struct SpecDeleter {
  void operator()(mjSpec* s) const noexcept { mj_deleteSpec(s); }
};
using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;

[[noreturn]] void fail(const std::string& what) {
  throw std::runtime_error("Simulation: " + what);
}

int requireId(const mjModel& m, mjtObj type, const char* name) {
  const int id = mj_name2id(&m, type, name);
  if (id < 0) fail(std::string("'") + name + "' not found in the model");
  return id;
}

Pose poseFromPosMat(const mjtNum* pos, const mjtNum* mat) {
  Pose T = Pose::Identity();
  T.translation() = Vector3(pos[0], pos[1], pos[2]);
  T.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(mat);
  return T;
}

Pose poseFromPosQuat(const mjtNum* pos, const mjtNum* quat) {
  Pose T = Pose::Identity();
  T.translation() = Vector3(pos[0], pos[1], pos[2]);
  T.linear() =
      Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized().toRotationMatrix();
  return T;
}

// Pose of a static body (no joints up to the world) in the world frame.
Pose staticBodyPose(const mjModel& m, int body) {
  Pose T = Pose::Identity();
  for (int b = body; b != 0; b = m.body_parentid[b]) {
    if (m.body_jntnum[b] != 0) fail("body is not static");
    T = poseFromPosQuat(m.body_pos + 3 * b, m.body_quat + 4 * b) * T;
  }
  return T;
}

// World pose of a geom on a static body.
Pose staticGeomPose(const mjModel& m, int g) {
  return staticBodyPose(m, m.geom_bodyid[g]) *
         poseFromPosQuat(m.geom_pos + 3 * g, m.geom_quat + 4 * g);
}

void addBoxes(mjSpec* spec, const Scenario& scenario) {
  mjsBody* world = mjs_findBody(spec, "world");
  if (world == nullptr) fail("spec has no world body");
  for (const BoxSpec& box : scenario.boxes) {
    mjsBody* body = mjs_addBody(world, nullptr);
    mjs_setName(body->element, box.name.c_str());
    const Eigen::Quaterniond q(box.pose.linear());
    for (int k = 0; k < 3; ++k)
      body->pos[k] = box.pose.translation()[k];
    body->quat[0] = q.w();
    body->quat[1] = q.x();
    body->quat[2] = q.y();
    body->quat[3] = q.z();

    mjsJoint* joint = mjs_addFreeJoint(body);
    mjs_setName(joint->element, (box.name + "_joint").c_str());

    mjsGeom* geom = mjs_addGeom(body, nullptr);
    mjs_setName(geom->element, (box.name + "_geom").c_str());
    geom->type = mjGEOM_BOX;
    for (int k = 0; k < 3; ++k)
      geom->size[k] = 0.5 * box.size[k];
    geom->mass = box.mass;
    geom->friction[0] = 0.8;
    for (std::size_t k = 0; k < 4; ++k)
      geom->rgba[k] = box.rgba[k];

    // Suction grasp: weld tool -> box, inactive until attachBox() fills in the relative pose.
    mjsEquality* eq = mjs_addEquality(spec, nullptr);
    mjs_setName(eq->element, ("grasp_" + box.name).c_str());
    eq->type = mjEQ_WELD;
    eq->objtype = mjOBJ_BODY;
    mjs_setString(eq->name1, kToolBody);
    mjs_setString(eq->name2, box.name.c_str());
    eq->active = 0;
    // Layout: anchor(3) relpose_pos(3) relpose_quat(4) torquescale(1). A zero quaternion means
    // "relative pose at qpos0"; it is overwritten when the grasp is switched on.
    for (int k = 0; k < 10; ++k)
      eq->data[k] = 0.0;
    eq->data[10] = 1.0;
  }
}

}  // namespace

JointVector homeConfiguration() noexcept {
  JointVector q;
  q << -kPi / 2, -kPi / 2, kPi / 2, -kPi / 2, -kPi / 2, 0.0;
  return q;
}

BoxAcceptor topDownGraspAcceptor(const RobotModel& robot, double min_margin, double pre_grasp) {
  // The solver keeps a pointer to its model, so both live together in one shared object.
  struct Checker {
    explicit Checker(const RobotModel& r) : model(r), ik(model) {}
    RobotModel model;
    UrAnalyticIk ik;
  };
  auto checker = std::make_shared<const Checker>(robot);
  const auto reachable = [checker, min_margin](const Pose& tool) {
    for (const IkSolution& s : checker->ik.solve(tool)) {
      if (!s.within_limits) continue;
      const UrSingularityMeasures m = checker->ik.singularity(s.q);
      if (std::min({m.wrist, m.elbow, m.shoulder}) > min_margin) return true;
    }
    return false;
  };
  return [reachable, pre_grasp](const BoxSpec& box) {
    return reachable(box.topDownGrasp()) && reachable(box.topDownGrasp(pre_grasp));
  };
}

CellGeometry readCellGeometry(const mjModel& m) {
  CellGeometry cell;
  const RobotModel robot = RobotModel::fromMujoco(m);
  FkResult fk;
  forwardKinematics(robot, JointVector::Zero(), fk);
  std::array<Vector3, kNumJoints> axes;
  std::array<Vector3, kNumJoints> anchors;
  jointAxesWorld(robot, fk, axes, anchors);
  cell.robot_axis = anchors[0];
  cell.shoulder_center = anchors[0] + (anchors[1] - anchors[0]).dot(axes[0]) * axes[0];

  // Counter top: the items' support.
  const int counter = requireId(m, mjOBJ_GEOM, "counter_top");
  if (m.geom_type[counter] != mjGEOM_BOX) fail("'counter_top' must be a box geom");
  cell.counter = "counter_top";
  cell.counter_top = staticGeomPose(m, counter);
  cell.counter_top.translation() = cell.counter_top * Vector3(0, 0, m.geom_size[3 * counter + 2]);

  // Staging area: a box site on the counter.
  const int staging = requireId(m, mjOBJ_SITE, "staging_area");
  if (m.site_type[staging] != mjGEOM_BOX) fail("'staging_area' must be a box site");
  cell.staging = staticBodyPose(m, m.site_bodyid[staging]) *
                 poseFromPosQuat(m.site_pos + 3 * staging, m.site_quat + 4 * staging);
  cell.staging_half_x = m.site_size[3 * staging];
  cell.staging_half_y = m.site_size[3 * staging + 1];

  // Static, non-robot box geoms with their world AABBs, for the shelves' headroom.
  struct StaticBox {
    int geom;
    Vector3 lo;
    Vector3 hi;
  };
  std::vector<StaticBox> boxes;
  const int robot_root = robot.mjBaseBodyId();
  for (int g = 0; g < static_cast<int>(m.ngeom); ++g) {
    if (m.geom_type[g] != mjGEOM_BOX) continue;
    const int body = m.geom_bodyid[g];
    bool in_robot = false;
    bool moving = false;
    for (int b = body; b != 0; b = m.body_parentid[b]) {
      in_robot = in_robot || b == robot_root;
      moving = moving || m.body_jntnum[b] != 0;
    }
    if (in_robot || moving) continue;
    const Pose T = staticGeomPose(m, g);
    const Vector3 half(m.geom_size[3 * g], m.geom_size[3 * g + 1], m.geom_size[3 * g + 2]);
    const Vector3 extent = T.linear().cwiseAbs() * half;
    boxes.push_back({g, T.translation() - extent, T.translation() + extent});
  }

  // Shelf levels: every box geom named shelf_board_*.
  const std::string prefix = "shelf_board_";
  for (const StaticBox& box : boxes) {
    const char* raw = mj_id2name(&m, mjOBJ_GEOM, box.geom);
    const std::string name = raw != nullptr ? raw : "";
    if (name.compare(0, prefix.size(), prefix) != 0) continue;
    const Pose T = staticGeomPose(m, box.geom);
    if (std::abs(T.linear()(2, 2)) < 1.0 - 1e-9) fail("shelf board '" + name + "' is not level");
    const mjtNum* size = m.geom_size + 3 * box.geom;
    // The open front is the board edge facing the robot: the horizontal box axis that points
    // most towards the robot's axis.
    const Vector3 to_robot = Vector3(cell.robot_axis.x() - T.translation().x(),
                                     cell.robot_axis.y() - T.translation().y(), 0.0);
    Vector3 front = Vector3::Zero();
    double front_half = 0;
    double width_half = 0;
    double best = -1e300;
    for (int axis = 0; axis < 2; ++axis) {
      for (const double sign : {1.0, -1.0}) {
        const Vector3 a = sign * T.linear().col(axis);
        if (a.dot(to_robot) > best) {
          best = a.dot(to_robot);
          front = a;
          front_half = size[axis];
          width_half = size[1 - axis];
        }
      }
    }
    Pose top = Pose::Identity();
    top.linear().col(1) = front;
    top.linear().col(2) = Vector3::UnitZ();
    top.linear().col(0) = front.cross(Vector3::UnitZ());
    top.translation() = Vector3(T.translation().x(), T.translation().y(), box.hi.z());
    // Headroom: the lowest static box above the top face whose footprint overlaps the board's.
    double headroom = std::numeric_limits<double>::infinity();
    for (const StaticBox& other : boxes) {
      if (other.geom == box.geom || other.lo.z() < box.hi.z() - 1e-9) continue;
      const bool overlaps = other.lo.x() < box.hi.x() - 1e-9 && other.hi.x() > box.lo.x() + 1e-9 &&
                            other.lo.y() < box.hi.y() - 1e-9 && other.hi.y() > box.lo.y() + 1e-9;
      if (overlaps) headroom = std::min(headroom, other.lo.z() - box.hi.z());
    }
    cell.shelves.push_back(makeShelfLevel(name, top, width_half, front_half, headroom));
  }
  std::stable_sort(cell.shelves.begin(), cell.shelves.end(),
                   [](const ShelfLevel& a, const ShelfLevel& b) {
                     return a.top.translation().z() < b.top.translation().z();
                   });
  return cell;
}

void Simulation::ModelDeleter::operator()(mjModel* m) const noexcept {
  mj_deleteModel(m);
}
void Simulation::DataDeleter::operator()(mjData* d) const noexcept {
  mj_deleteData(d);
}

Simulation::Simulation(mjModel* model, Scenario scenario)
    : model_(model),
      data_(mj_makeData(model)),
      robot_(RobotModel::fromMujoco(*model)),
      scenario_(std::move(scenario)) {
  if (!data_) fail("mj_makeData failed");
  for (int j = 0; j < kNumJoints; ++j) {
    const int joint = robot_.link(j).mj_joint_id;
    int found = -1;
    for (int a = 0; a < static_cast<int>(model_->nu); ++a) {
      if (model_->actuator_trntype[a] == mjTRN_JOINT && model_->actuator_trnid[2 * a] == joint) {
        found = a;
      }
    }
    if (found < 0) fail("no actuator for joint " + robot_.link(j).joint_name);
    actuator_ids_[static_cast<std::size_t>(j)] = found;
  }
  for (const BoxSpec& box : scenario_.boxes) {
    box_body_ids_.push_back(requireId(*model_, mjOBJ_BODY, box.name.c_str()));
    grasp_eq_ids_.push_back(requireId(*model_, mjOBJ_EQUALITY, ("grasp_" + box.name).c_str()));
  }
  if (!scenario_.boxes.empty()) tool_body_id_ = requireId(*model_, mjOBJ_BODY, kToolBody);
  reset();
}

Simulation::Simulation(Simulation&&) noexcept = default;
Simulation& Simulation::operator=(Simulation&&) noexcept = default;
Simulation::~Simulation() = default;

Simulation Simulation::create(const ScenarioConfig& config) {
  std::array<char, kErrorSize> error{};
  SpecPtr spec(mj_parseXML(config.cell_xml.c_str(), nullptr, error.data(), kErrorSize));
  if (!spec) fail("cannot parse '" + config.cell_xml + "': " + error.data());

  // Compile the bare cell once to read its geometry, then add the boxes and compile again.
  std::unique_ptr<mjModel, ModelDeleter> cell_model(mj_compile(spec.get(), nullptr));
  if (!cell_model) fail(std::string("cannot compile cell: ") + mjs_getError(spec.get()));
  Scenario scenario = generateScenario(config, readCellGeometry(*cell_model),
                                       topDownGraspAcceptor(RobotModel::fromMujoco(*cell_model)));
  cell_model.reset();

  addBoxes(spec.get(), scenario);
  mjModel* model = mj_compile(spec.get(), nullptr);
  if (model == nullptr) fail(std::string("cannot compile scene: ") + mjs_getError(spec.get()));
  return Simulation(model, std::move(scenario));
}

Simulation Simulation::create(const Kitchen& kitchen, const std::string& cell_xml) {
  std::array<char, kErrorSize> error{};
  SpecPtr spec(mj_parseXML(cell_xml.c_str(), nullptr, error.data(), kErrorSize));
  if (!spec) fail("cannot parse '" + cell_xml + "': " + error.data());
  std::unique_ptr<mjModel, ModelDeleter> cell_model(mj_compile(spec.get(), nullptr));
  if (!cell_model) fail(std::string("cannot compile cell: ") + mjs_getError(spec.get()));
  Scenario scenario = kitchenScenario(kitchen, readCellGeometry(*cell_model));
  scenario.config.cell_xml = cell_xml;
  cell_model.reset();

  addBoxes(spec.get(), scenario);
  mjModel* model = mj_compile(spec.get(), nullptr);
  if (model == nullptr) fail(std::string("cannot compile scene: ") + mjs_getError(spec.get()));
  return Simulation(model, std::move(scenario));
}

Simulation Simulation::fromXmlFile(const std::string& path) {
  std::array<char, kErrorSize> error{};
  mjModel* model = mj_loadXML(path.c_str(), nullptr, error.data(), kErrorSize);
  if (model == nullptr) fail("cannot load '" + path + "': " + error.data());
  Scenario empty;
  empty.config.cell_xml = path;
  empty.config.n_boxes = 0;
  return Simulation(model, std::move(empty));
}

void Simulation::reset() noexcept {
  mj_resetData(model_.get(), data_.get());  // boxes start at their spec poses (qpos0)
  for (int eq = 0; eq < static_cast<int>(model_->neq); ++eq)
    data_->eq_active[eq] = 0;
  attached_box_ = -1;
  setJointPositions(homeConfiguration());
}

void Simulation::setJointPositions(const JointVector& q) noexcept {
  for (int j = 0; j < kNumJoints; ++j) {
    const Link& link = robot_.link(j);
    data_->qpos[link.mj_qpos_adr] = q[j];
    data_->qvel[link.mj_dof_adr] = 0.0;
  }
  mj_forward(model_.get(), data_.get());
}

JointVector Simulation::jointPositions() const noexcept {
  JointVector q;
  for (int j = 0; j < kNumJoints; ++j)
    q[j] = data_->qpos[robot_.link(j).mj_qpos_adr];
  return q;
}

JointVector Simulation::jointVelocities() const noexcept {
  JointVector v;
  for (int j = 0; j < kNumJoints; ++j)
    v[j] = data_->qvel[robot_.link(j).mj_dof_adr];
  return v;
}

void Simulation::setJointTorques(const JointVector& tau) noexcept {
  for (int j = 0; j < kNumJoints; ++j)
    data_->ctrl[actuator_ids_[static_cast<std::size_t>(j)]] = tau[j];
}

JointVector Simulation::jointTorques() const noexcept {
  JointVector tau;
  for (int j = 0; j < kNumJoints; ++j)
    tau[j] = data_->ctrl[actuator_ids_[static_cast<std::size_t>(j)]];
  return tau;
}

void Simulation::step(int n) noexcept {
  for (int i = 0; i < n; ++i)
    mj_step(model_.get(), data_.get());
}

double Simulation::time() const noexcept {
  return data_->time;
}
double Simulation::timestep() const noexcept {
  return model_->opt.timestep;
}

Pose Simulation::boxPose(int i) const noexcept {
  const int b = box_body_ids_[static_cast<std::size_t>(i)];
  return poseFromPosMat(data_->xpos + 3 * b, data_->xmat + 9 * b);
}

Pose Simulation::toolPose() const noexcept {
  const int s = robot_.mjToolSiteId();
  return poseFromPosMat(data_->site_xpos + 3 * s, data_->site_xmat + 9 * s);
}

void Simulation::attachBox(int i) noexcept {
  detachBox();
  const int eq = grasp_eq_ids_[static_cast<std::size_t>(i)];
  const int b = box_body_ids_[static_cast<std::size_t>(i)];
  const int t = tool_body_id_;
  // relpose = box frame in the tool frame (anchor at the box origin).
  const Pose tool = poseFromPosMat(data_->xpos + 3 * t, data_->xmat + 9 * t);
  const Pose box = poseFromPosMat(data_->xpos + 3 * b, data_->xmat + 9 * b);
  const Pose rel = tool.inverse() * box;
  const Eigen::Quaterniond q(rel.linear());
  mjtNum* d = model_->eq_data + static_cast<std::ptrdiff_t>(mjNEQDATA) * eq;
  d[0] = d[1] = d[2] = 0.0;
  d[3] = rel.translation().x();
  d[4] = rel.translation().y();
  d[5] = rel.translation().z();
  d[6] = q.w();
  d[7] = q.x();
  d[8] = q.y();
  d[9] = q.z();
  data_->eq_active[eq] = 1;
  attached_box_ = i;
}

void Simulation::detachBox() noexcept {
  if (attached_box_ >= 0) {
    data_->eq_active[grasp_eq_ids_[static_cast<std::size_t>(attached_box_)]] = 0;
  }
  attached_box_ = -1;
}

void Simulation::saveModelBinary(const std::string& path) const {
  std::array<char, kErrorSize> error{};
  std::unique_ptr<mjModel, ModelDeleter> embedded(
      mj_embedAssets(model_.get(), error.data(), kErrorSize));
  if (!embedded) fail(std::string("mj_embedAssets failed: ") + error.data());
  mj_saveModel(embedded.get(), path.c_str(), nullptr, 0);
}

}  // namespace amc::sim
