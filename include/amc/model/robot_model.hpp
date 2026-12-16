#pragma once
// RobotModel: the 6-joint serial chain, extracted once from a compiled MuJoCo model.
//
// MuJoCo parses the MJCF file; this class copies what our own algorithms need (frame offsets,
// joint axes, limits, inertias, joint friction/armature) into plain Eigen structs, so kinematics,
// collision, planning and dynamics never touch mjModel again.
//
// Frames (all right-handed, metres and radians):
//   world   MuJoCo world frame. Every pose returned by FK / taken by IK is world_T_<frame>.
//   base    frame of the chain's root body (Menagerie body "base"); fixed in the world.
//   link i  MuJoCo body frame of the body that carries joint i (i = 0..5, base to tip).
//   flange  site "attachment_site" on link 5 (UR tool flange, z out of the flange).
//   tool    site "tcp" at the suction-cup face (z out of the tool). Change with setTipTTool().
//
// Joint model: link i's pose in its parent's frame is
//   parent_T_link(q_i) = parent_T_link0 * Trans(anchor) * Rot(axis, q_i - q_ref) * Trans(-anchor)
// which is exactly how MuJoCo places a body with one hinge joint (mj_kinematics).

#include <array>
#include <limits>
#include <string>

#include <amc/core/types.hpp>

// MuJoCo's model struct (mjModel is a typedef of it). Forward-declared so that headers that only
// need the chain (kinematics, planning) do not pull in MuJoCo.
struct mjModel_;

namespace amc {

/// Mass properties of one link, including every joint-less body welded to it (e.g. the tool).
struct LinkInertia {
  double mass = 0.0;
  Vector3 com = Vector3::Zero();          ///< centre of mass, link frame
  Matrix3 inertia_com = Matrix3::Zero();  ///< rotational inertia about the COM, link-frame axes
};

/// One revolute joint and the link it moves.
struct Link {
  std::string body_name;   ///< MuJoCo body carrying the joint
  std::string joint_name;  ///< MuJoCo hinge joint
  int mj_body_id = -1;
  int mj_joint_id = -1;
  int mj_qpos_adr = -1;  ///< index into mjData::qpos
  int mj_dof_adr = -1;   ///< index into mjData::qvel / qfrc_*

  Pose parent_T_link0 = Pose::Identity();  ///< link frame in parent frame at q_i = q_ref
  Vector3 axis = Vector3::UnitZ();         ///< unit joint axis, link frame
  Vector3 anchor = Vector3::Zero();        ///< a point on the joint axis, link frame
  double q_ref = 0.0;                      ///< joint value at which the body is at its XML pose

  double lower = -std::numeric_limits<double>::infinity();  ///< position limit (rad)
  double upper = std::numeric_limits<double>::infinity();   ///< position limit (rad)

  LinkInertia inertia;        ///< link + welded joint-less descendants
  double armature = 0.0;      ///< rotor inertia added to M(q) diagonal (kg m^2)
  double damping = 0.0;       ///< viscous joint damping (N m s/rad)
  double frictionloss = 0.0;  ///< dry joint friction (N m)
  double torque_limit = std::numeric_limits<double>::infinity();  ///< from the motor ctrlrange
};

/// Which MuJoCo names make up the arm.
struct RobotModelOptions {
  std::string base_body = "base";
  std::string tip_body = "wrist_3_link";
  std::string flange_site = "attachment_site";
  std::string tool_site = "tcp";  ///< empty: the tool frame is the flange frame
};

class RobotModel {
 public:
  /// Build from a compiled MuJoCo model. Throws std::runtime_error if the bodies from base_body
  /// to tip_body are not a chain of exactly six single-hinge bodies (joint-less bodies in
  /// between are allowed and merged), or if a named body/site does not exist.
  static RobotModel fromMujoco(const mjModel_& m, const RobotModelOptions& options = {});

  /// Convenience: load an MJCF file with MuJoCo, then fromMujoco(). Throws on load errors.
  static RobotModel fromXmlFile(const std::string& path, const RobotModelOptions& options = {});

  [[nodiscard]] const Pose& worldTBase() const noexcept { return world_T_base_; }
  [[nodiscard]] const std::array<Link, kNumJoints>& links() const noexcept { return links_; }
  [[nodiscard]] const Link& link(int i) const noexcept {
    return links_[static_cast<std::size_t>(i)];
  }

  /// Flange and tool frames, expressed in the frame of link 5.
  [[nodiscard]] const Pose& tipTFlange() const noexcept { return tip_T_flange_; }
  [[nodiscard]] const Pose& tipTTool() const noexcept { return tip_T_tool_; }
  /// Replace the tool frame (e.g. a different end effector). The IK solvers read it on solve().
  void setTipTTool(const Pose& tip_T_tool) noexcept { tip_T_tool_ = tip_T_tool; }

  [[nodiscard]] JointVector lowerLimits() const noexcept;
  [[nodiscard]] JointVector upperLimits() const noexcept;
  [[nodiscard]] JointVector torqueLimits() const noexcept;
  /// True if every joint is within [lower - tolerance, upper + tolerance].
  [[nodiscard]] bool withinLimits(const JointVector& q, double tolerance = 0.0) const noexcept;
  /// Narrow the position limits, e.g. to a cell's operating range. Every new interval must be
  /// non-empty and inside the current one; throws std::invalid_argument otherwise.
  void setPositionLimits(const JointVector& lower, const JointVector& upper);

  /// Gravity vector in the world frame (m/s^2), from mjModel::opt.gravity.
  [[nodiscard]] const Vector3& gravity() const noexcept { return gravity_; }

  /// MuJoCo ids for cross-checking against mjData (sites may be -1 if not present).
  [[nodiscard]] int mjBaseBodyId() const noexcept { return mj_base_body_id_; }
  [[nodiscard]] int mjFlangeSiteId() const noexcept { return mj_flange_site_id_; }
  [[nodiscard]] int mjToolSiteId() const noexcept { return mj_tool_site_id_; }

 private:
  RobotModel() = default;

  Pose world_T_base_ = Pose::Identity();
  std::array<Link, kNumJoints> links_{};
  Pose tip_T_flange_ = Pose::Identity();
  Pose tip_T_tool_ = Pose::Identity();
  Vector3 gravity_{0.0, 0.0, -9.81};
  int mj_base_body_id_ = -1;
  int mj_flange_site_id_ = -1;
  int mj_tool_site_id_ = -1;
};

}  // namespace amc
