#include <Eigen/Cholesky>

#include <amc/dynamics/dynamics_model.hpp>

namespace amc::dynamics {

Payload Payload::solidBox(double mass, const Vector3& size, const Pose& tool_T_box) noexcept {
  // Cuboid about its centre, box axes: m/12 (b^2 + c^2, a^2 + c^2, a^2 + b^2).
  const Vector3 s2 = size.cwiseProduct(size);
  const Vector3 diag = (mass / 12.0) * Vector3(s2.y() + s2.z(), s2.x() + s2.z(), s2.x() + s2.y());
  const Matrix3& R = tool_T_box.linear();
  Payload p;
  p.mass = mass;
  p.com = tool_T_box.translation();
  p.inertia_com = R * diag.asDiagonal() * R.transpose();
  return p;
}

DynamicsModel::DynamicsModel(const RobotModel& robot, const DynamicsOptions& options)
    : robot_(robot), options_(options), tip_T_tool_(robot.tipTTool()) {
  for (int i = 0; i < kNumJoints; ++i) {
    const auto k = static_cast<std::size_t>(i);
    const Link& link = robot.link(i);
    link_inertia_[k] = link.inertia;
    inertia_[k] = SpatialInertia::fromMassComInertia(link.inertia.mass, link.inertia.com,
                                                     link.inertia.inertia_com);
    // Rotation about `axis` through `anchor`: w = axis, and the velocity of the body point at the
    // link origin is w x (0 - anchor) = anchor x axis.
    S_[k].head<3>() = link.axis;
    S_[k].tail<3>() = link.anchor.cross(link.axis);
    armature_[i] = options.include_armature ? link.armature : 0.0;
    damping_[i] = options.include_damping ? link.damping : 0.0;
  }
  gravity_base_ = robot.worldTBase().linear().transpose() * robot.gravity();
}

void DynamicsModel::setLinkInertia(int i, const LinkInertia& inertia) noexcept {
  const auto k = static_cast<std::size_t>(i);
  link_inertia_[k] = inertia;
  inertia_[k] = SpatialInertia::fromMassComInertia(inertia.mass, inertia.com, inertia.inertia_com);
  if (i == kNumJoints - 1) updateLastLinkInertia();
}

void DynamicsModel::setPayload(const Payload& payload) noexcept {
  payload_ = payload;
  updateLastLinkInertia();
}

void DynamicsModel::clearPayload() noexcept {
  payload_ = Payload{};
  updateLastLinkInertia();
}

void DynamicsModel::updateLastLinkInertia() noexcept {
  constexpr auto kLast = static_cast<std::size_t>(kNumJoints - 1);
  const LinkInertia& own = link_inertia_[kLast];
  SpatialInertia total = SpatialInertia::fromMassComInertia(own.mass, own.com, own.inertia_com);
  if (payload_.mass > 0.0) {
    // Payload is given in the tool frame; express it in the last link's frame and add.
    const Matrix3& R = tip_T_tool_.linear();
    total += SpatialInertia::fromMassComInertia(payload_.mass, tip_T_tool_ * payload_.com,
                                                R * payload_.inertia_com * R.transpose());
  }
  inertia_[kLast] = total;
}

JointVector DynamicsModel::inverseDynamics(const JointVector& q, const JointVector& qd,
                                           const JointVector& qdd) const noexcept {
  return rnea(q, qd, qdd, 1.0) + damping_.cwiseProduct(qd);
}

JointVector DynamicsModel::gravity(const JointVector& q) const noexcept {
  return rnea(q, JointVector::Zero(), JointVector::Zero(), 1.0);
}

JointVector DynamicsModel::coriolis(const JointVector& q, const JointVector& qd) const noexcept {
  return rnea(q, qd, JointVector::Zero(), 0.0);
}

JointVector DynamicsModel::bias(const JointVector& q, const JointVector& qd) const noexcept {
  return rnea(q, qd, JointVector::Zero(), 1.0) + damping_.cwiseProduct(qd);
}

JointVector DynamicsModel::forwardDynamics(const JointVector& q, const JointVector& qd,
                                           const JointVector& tau) const noexcept {
  // Fixed-size Eigen::LLT keeps its storage inline: no allocation.
  const Eigen::LLT<Matrix6> llt(massMatrix(q));
  return llt.solve(tau - bias(q, qd));
}

}  // namespace amc::dynamics
