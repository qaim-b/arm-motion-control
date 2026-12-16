#pragma once
// Geometric Jacobian.
//
// Convention (same as MuJoCo mj_jacSite / mj_jac, Pinocchio's LOCAL_WORLD_ALIGNED):
//   [v; w] = J(q) * qdot
//   v (rows 0-2): linear velocity of the reference POINT, in world axes (m/s)
//   w (rows 3-5): angular velocity of the frame, in world axes (rad/s)
// Column i for a revolute joint with world axis z_i through world point p_i, and reference
// point p: [z_i x (p - p_i); z_i]. Columns of joints that do not move the point are zero.
//
// Note this is NOT the body Jacobian (body axes) nor the spatial Jacobian (velocity of the point
// at the world origin); convert with the usual adjoint maps if needed.

#include <amc/core/types.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/model/robot_model.hpp>

namespace amc {

/// Jacobian of the tool (TCP) frame, reference point = tool origin. Runs FK internally.
void toolJacobian(const RobotModel& model, const JointVector& q, Jacobian& J) noexcept;

/// Same, reusing an FkResult computed for the same q.
void toolJacobian(const RobotModel& model, const FkResult& fk, Jacobian& J) noexcept;

/// Jacobian of a point rigidly attached to link `link_index` (0..5), given in world coordinates
/// at the configuration of `fk`. Columns link_index+1..5 are zero.
void pointJacobian(const RobotModel& model, const FkResult& fk, int link_index,
                   const Vector3& point_world, Jacobian& J) noexcept;

}  // namespace amc
