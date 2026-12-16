#include <amc/kinematics/forward_kinematics.hpp>

namespace amc {

Pose linkLocalPose(const Link& link, double q_i) noexcept {
  // parent_T_link0 * Trans(anchor) * Rot(axis, q - q_ref) * Trans(-anchor)
  const Matrix3 R = Eigen::AngleAxisd(q_i - link.q_ref, link.axis).toRotationMatrix();
  Pose joint;
  joint.linear() = R;
  joint.translation() = link.anchor - R * link.anchor;
  joint.makeAffine();
  return link.parent_T_link0 * joint;
}

void forwardKinematics(const RobotModel& model, const JointVector& q, FkResult& out) noexcept {
  Pose T = model.worldTBase();
  for (int i = 0; i < kNumJoints; ++i) {
    T = T * linkLocalPose(model.link(i), q[i]);
    out.link[static_cast<std::size_t>(i)] = T;
  }
  out.flange = T * model.tipTFlange();
  out.tool = T * model.tipTTool();
}

Pose toolPose(const RobotModel& model, const JointVector& q) noexcept {
  Pose T = model.worldTBase();
  for (int i = 0; i < kNumJoints; ++i)
    T = T * linkLocalPose(model.link(i), q[i]);
  return T * model.tipTTool();
}

Pose flangePose(const RobotModel& model, const JointVector& q) noexcept {
  Pose T = model.worldTBase();
  for (int i = 0; i < kNumJoints; ++i)
    T = T * linkLocalPose(model.link(i), q[i]);
  return T * model.tipTFlange();
}

void jointAxesWorld(const RobotModel& model, const FkResult& fk,
                    std::array<Vector3, kNumJoints>& axes,
                    std::array<Vector3, kNumJoints>& anchors) noexcept {
  for (std::size_t i = 0; i < static_cast<std::size_t>(kNumJoints); ++i) {
    const Link& link = model.link(static_cast<int>(i));
    axes[i] = fk.link[i].linear() * link.axis;
    anchors[i] = fk.link[i] * link.anchor;
  }
}

}  // namespace amc
