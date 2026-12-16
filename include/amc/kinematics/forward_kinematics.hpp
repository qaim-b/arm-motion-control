#pragma once
// Forward kinematics of the 6-joint chain described by RobotModel.
//
// All poses are world_T_frame (frame expressed in the MuJoCo world frame), matching MuJoCo's
// mjData::xpos/xmat for bodies and site_xpos/site_xmat for sites. Noexcept and allocation-free.

#include <array>

#include <amc/core/types.hpp>
#include <amc/model/robot_model.hpp>

namespace amc {

/// Every frame of the arm at one configuration.
struct FkResult {
  std::array<Pose, kNumJoints> link;  ///< world_T_link_i (MuJoCo body frames)
  Pose flange;                        ///< world_T_flange
  Pose tool;                          ///< world_T_tool (TCP)
};

/// Pose of link i relative to its parent at joint value q_i (the "joint transform").
[[nodiscard]] Pose linkLocalPose(const Link& link, double q_i) noexcept;

/// Full FK: all link frames, flange and tool.
void forwardKinematics(const RobotModel& model, const JointVector& q, FkResult& out) noexcept;

/// Only the tool (TCP) pose. Same cost as forwardKinematics minus the stores.
[[nodiscard]] Pose toolPose(const RobotModel& model, const JointVector& q) noexcept;

/// Only the flange pose.
[[nodiscard]] Pose flangePose(const RobotModel& model, const JointVector& q) noexcept;

/// World-frame joint axes (unit) and anchor points (a point on each axis) at a configuration,
/// taken from an FkResult. Used by the Jacobian, and later by collision bounds and dynamics.
void jointAxesWorld(const RobotModel& model, const FkResult& fk,
                    std::array<Vector3, kNumJoints>& axes,
                    std::array<Vector3, kNumJoints>& anchors) noexcept;

}  // namespace amc
