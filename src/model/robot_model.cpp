#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <amc/model/robot_model.hpp>

namespace amc {
namespace {

[[noreturn]] void fail(const std::string& what) {
  throw std::runtime_error("RobotModel: " + what);
}

Pose posQuatToPose(const mjtNum* pos, const mjtNum* quat) {
  Pose T = Pose::Identity();
  T.translation() = Vector3(pos[0], pos[1], pos[2]);
  // MuJoCo stores quaternions as (w, x, y, z), which is also Eigen's constructor order.
  T.linear() =
      Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized().toRotationMatrix();
  return T;
}

Pose bodyLocalPose(const mjModel& m, int body) {
  return posQuatToPose(m.body_pos + 3 * body, m.body_quat + 4 * body);
}

int requireId(const mjModel& m, mjtObj type, const std::string& name, const char* what) {
  const int id = mj_name2id(&m, type, name.c_str());
  if (id < 0) fail(std::string(what) + " '" + name + "' not found");
  return id;
}

std::string nameOf(const mjModel& m, mjtObj type, int id) {
  const char* name = mj_id2name(&m, type, id);
  return name != nullptr ? std::string(name) : std::string();
}

// Pose of `body` in the frame of `ancestor`, where no body on the way (excluding `ancestor`)
// carries a joint, i.e. `body` is rigidly attached to `ancestor`.
Pose rigidPoseInAncestor(const mjModel& m, int body, int ancestor) {
  Pose T = Pose::Identity();
  for (int b = body; b != ancestor; b = m.body_parentid[b]) {
    if (b == 0)
      fail("body '" + nameOf(m, mjOBJ_BODY, body) + "' is not below '" +
           nameOf(m, mjOBJ_BODY, ancestor) + "'");
    if (m.body_jntnum[b] != 0)
      fail("a joint lies between '" + nameOf(m, mjOBJ_BODY, body) + "' and '" +
           nameOf(m, mjOBJ_BODY, ancestor) + "'");
    T = bodyLocalPose(m, b) * T;
  }
  return T;
}

// Mass properties of `link_body` merged with every joint-less body welded to it, in its frame.
LinkInertia mergedInertia(const mjModel& m, int link_body) {
  struct Part {
    double mass;
    Vector3 com;
    Matrix3 inertia;  // about own COM, link axes
  };
  std::vector<Part> parts;
  const int nbody = static_cast<int>(m.nbody);
  for (int b = 0; b < nbody; ++b) {
    if (m.body_weldid[b] != link_body) continue;
    const double mass = m.body_mass[b];
    if (mass <= 0.0) continue;
    const Pose link_T_body = rigidPoseInAncestor(m, b, link_body);
    const Pose body_T_inertial = posQuatToPose(m.body_ipos + 3 * b, m.body_iquat + 4 * b);
    const Pose link_T_inertial = link_T_body * body_T_inertial;
    const Vector3 diag(m.body_inertia[3 * b], m.body_inertia[3 * b + 1], m.body_inertia[3 * b + 2]);
    const Matrix3& R = link_T_inertial.linear();
    parts.push_back({mass, link_T_inertial.translation(), R * diag.asDiagonal() * R.transpose()});
  }
  LinkInertia out;
  for (const Part& p : parts) {
    out.mass += p.mass;
    out.com += p.mass * p.com;
  }
  if (out.mass <= 0.0) return out;
  out.com /= out.mass;
  for (const Part& p : parts) {
    const Vector3 d = p.com - out.com;  // parallel-axis theorem
    out.inertia_com +=
        p.inertia + p.mass * (d.squaredNorm() * Matrix3::Identity() - d * d.transpose());
  }
  return out;
}

double motorTorqueLimit(const mjModel& m, int joint_id) {
  double limit = std::numeric_limits<double>::infinity();
  const int nu = static_cast<int>(m.nu);
  for (int a = 0; a < nu; ++a) {
    if (m.actuator_trntype[a] != mjTRN_JOINT || m.actuator_trnid[2 * a] != joint_id) continue;
    const double gear = std::abs(m.actuator_gear[6 * m.actuator_outadr[a]]);
    if (m.actuator_ctrllimited[a]) {
      const double c = std::max(std::abs(m.actuator_ctrlrange[2 * a]),
                                std::abs(m.actuator_ctrlrange[2 * a + 1]));
      limit = std::min(limit, gear * c);
    }
    if (m.actuator_forcelimited[a]) {
      const double f = std::max(std::abs(m.actuator_forcerange[2 * a]),
                                std::abs(m.actuator_forcerange[2 * a + 1]));
      limit = std::min(limit, f);
    }
  }
  return limit;
}

}  // namespace

RobotModel RobotModel::fromMujoco(const mjModel_& model, const RobotModelOptions& options) {
  const mjModel& m = model;
  RobotModel robot;

  const int base = requireId(m, mjOBJ_BODY, options.base_body, "base body");
  const int tip = requireId(m, mjOBJ_BODY, options.tip_body, "tip body");
  robot.mj_base_body_id_ = base;

  // world_T_base: every body from the world down to the base must be fixed.
  robot.world_T_base_ = rigidPoseInAncestor(m, base, 0);

  // Bodies from base (exclusive) to tip (inclusive), base to tip order.
  std::vector<int> chain;
  for (int b = tip; b != base; b = m.body_parentid[b]) {
    if (b == 0)
      fail("tip body '" + options.tip_body + "' is not below '" + options.base_body + "'");
    chain.push_back(b);
  }
  std::reverse(chain.begin(), chain.end());

  Pose pending = Pose::Identity();  // fixed offsets of joint-less bodies since the last link
  int n = 0;
  for (const int b : chain) {
    const Pose local = bodyLocalPose(m, b);
    const int njnt = m.body_jntnum[b];
    if (njnt == 0) {
      pending = pending * local;
      continue;
    }
    const int j = m.body_jntadr[b];
    if (njnt != 1 || m.jnt_type[j] != mjJNT_HINGE) {
      fail("body '" + nameOf(m, mjOBJ_BODY, b) + "' must carry exactly one hinge joint");
    }
    if (n >= kNumJoints) fail("more than 6 hinge joints between base and tip");

    Link& link = robot.links_[static_cast<std::size_t>(n++)];
    link.body_name = nameOf(m, mjOBJ_BODY, b);
    link.joint_name = nameOf(m, mjOBJ_JOINT, j);
    link.mj_body_id = b;
    link.mj_joint_id = j;
    link.mj_qpos_adr = m.jnt_qposadr[j];
    link.mj_dof_adr = m.jnt_dofadr[j];
    link.parent_T_link0 = pending * local;
    pending = Pose::Identity();
    link.axis =
        Vector3(m.jnt_axis[3 * j], m.jnt_axis[3 * j + 1], m.jnt_axis[3 * j + 2]).normalized();
    link.anchor = Vector3(m.jnt_pos[3 * j], m.jnt_pos[3 * j + 1], m.jnt_pos[3 * j + 2]);
    link.q_ref = m.qpos0[link.mj_qpos_adr];
    if (m.jnt_limited[j]) {
      link.lower = m.jnt_range[2 * j];
      link.upper = m.jnt_range[2 * j + 1];
    }
    link.inertia = mergedInertia(m, b);
    link.armature = m.dof_armature[link.mj_dof_adr];
    link.damping = m.dof_damping[link.mj_dof_adr];
    link.frictionloss = m.dof_frictionloss[link.mj_dof_adr];
    link.torque_limit = motorTorqueLimit(m, j);
  }
  if (n != kNumJoints) {
    fail("expected 6 hinge joints between base and tip, found " + std::to_string(n));
  }
  if (!pending.isApprox(Pose::Identity())) fail("tip body must be the body carrying joint 6");

  const auto sitePoseInTip = [&](const std::string& site_name, int& id_out) {
    const int s = requireId(m, mjOBJ_SITE, site_name, "site");
    id_out = s;
    return rigidPoseInAncestor(m, m.site_bodyid[s], tip) *
           posQuatToPose(m.site_pos + 3 * s, m.site_quat + 4 * s);
  };
  robot.tip_T_flange_ = sitePoseInTip(options.flange_site, robot.mj_flange_site_id_);
  if (options.tool_site.empty()) {
    robot.tip_T_tool_ = robot.tip_T_flange_;
  } else {
    robot.tip_T_tool_ = sitePoseInTip(options.tool_site, robot.mj_tool_site_id_);
  }

  robot.gravity_ = Vector3(m.opt.gravity[0], m.opt.gravity[1], m.opt.gravity[2]);
  return robot;
}

RobotModel RobotModel::fromXmlFile(const std::string& path, const RobotModelOptions& options) {
  std::array<char, 1024> error{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
      mj_loadXML(path.c_str(), nullptr, error.data(), static_cast<int>(error.size())),
      &mj_deleteModel);
  if (!m) fail("cannot load '" + path + "': " + error.data());
  return fromMujoco(*m, options);
}

JointVector RobotModel::lowerLimits() const noexcept {
  JointVector v;
  for (int i = 0; i < kNumJoints; ++i)
    v[i] = link(i).lower;
  return v;
}

JointVector RobotModel::upperLimits() const noexcept {
  JointVector v;
  for (int i = 0; i < kNumJoints; ++i)
    v[i] = link(i).upper;
  return v;
}

JointVector RobotModel::torqueLimits() const noexcept {
  JointVector v;
  for (int i = 0; i < kNumJoints; ++i)
    v[i] = link(i).torque_limit;
  return v;
}

bool RobotModel::withinLimits(const JointVector& q, double tolerance) const noexcept {
  for (int i = 0; i < kNumJoints; ++i) {
    if (q[i] < link(i).lower - tolerance || q[i] > link(i).upper + tolerance) return false;
  }
  return true;
}

void RobotModel::setPositionLimits(const JointVector& lower, const JointVector& upper) {
  for (int i = 0; i < kNumJoints; ++i) {
    const Link& l = link(i);
    if (!(lower[i] <= upper[i]) || lower[i] < l.lower || upper[i] > l.upper) {
      throw std::invalid_argument("RobotModel::setPositionLimits: joint " + std::to_string(i) +
                                  " range is empty or outside the current limits");
    }
  }
  for (int i = 0; i < kNumJoints; ++i) {
    links_[static_cast<std::size_t>(i)].lower = lower[i];
    links_[static_cast<std::size_t>(i)].upper = upper[i];
  }
}

}  // namespace amc
