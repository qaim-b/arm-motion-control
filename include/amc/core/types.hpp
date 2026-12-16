#pragma once
// Fixed-size types shared by every module.
//
// The project targets one 6-joint arm (UR5e), so the joint count is a compile-time constant. All
// per-cycle code uses these fixed-size Eigen types and never allocates.

#include <numbers>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace amc {

inline constexpr int kNumJoints = 6;

using Vector3 = Eigen::Vector3d;
using Matrix3 = Eigen::Matrix3d;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Pose = Eigen::Isometry3d;

/// Joint-space vector (positions, velocities, torques, ...), ordered base to tip.
using JointVector = Eigen::Matrix<double, kNumJoints, 1>;

/// 6 x n Jacobian. Rows 0-2: linear velocity, rows 3-5: angular velocity (see jacobian.hpp).
using Jacobian = Eigen::Matrix<double, 6, kNumJoints>;

inline constexpr double kPi = std::numbers::pi;
inline constexpr double kTwoPi = 2.0 * std::numbers::pi;

}  // namespace amc
