#include <amc/kinematics/jacobian.hpp>

namespace amc {

void pointJacobian(const RobotModel& model, const FkResult& fk, int link_index,
                   const Vector3& point_world, Jacobian& J) noexcept {
  for (int i = 0; i < kNumJoints; ++i) {
    if (i > link_index) {
      J.col(i).setZero();
      continue;
    }
    const auto ui = static_cast<std::size_t>(i);
    const Link& link = model.link(i);
    const Vector3 z = fk.link[ui].linear() * link.axis;
    const Vector3 p = fk.link[ui] * link.anchor;
    J.col(i).head<3>() = z.cross(point_world - p);
    J.col(i).tail<3>() = z;
  }
}

void toolJacobian(const RobotModel& model, const FkResult& fk, Jacobian& J) noexcept {
  pointJacobian(model, fk, kNumJoints - 1, fk.tool.translation(), J);
}

void toolJacobian(const RobotModel& model, const JointVector& q, Jacobian& J) noexcept {
  FkResult fk;
  forwardKinematics(model, q, fk);
  toolJacobian(model, fk, J);
}

}  // namespace amc
