#include "mujoco_reference.hpp"

#include <array>
#include <stdexcept>
#include <vector>

#ifndef AMC_MODELS_DIR
#error "AMC_MODELS_DIR must be defined by the build"
#endif
#ifndef AMC_RESULTS_DIR
#error "AMC_RESULTS_DIR must be defined by the build"
#endif

namespace amc::testing {

std::string modelsDir() {
  return AMC_MODELS_DIR;
}
std::string resultsDir() {
  return AMC_RESULTS_DIR;
}
std::string cellXmlPath() {
  return modelsDir() + "/cell.xml";
}

MujocoReference::MujocoReference(const std::string& xml_path) {
  std::array<char, 1024> error{};
  model_.reset(mj_loadXML(xml_path.c_str(), nullptr, error.data(), static_cast<int>(error.size())));
  if (!model_) throw std::runtime_error("MujocoReference: " + std::string(error.data()));
  data_.reset(mj_makeData(model_.get()));
}

MujocoReference::MujocoReference(mjModel* model) : model_(model) {
  if (!model_) throw std::runtime_error("MujocoReference: null model");
  data_.reset(mj_makeData(model_.get()));
}

void MujocoReference::setArm(const RobotModel& robot, const JointVector& q) noexcept {
  for (int j = 0; j < kNumJoints; ++j)
    data_->qpos[robot.link(j).mj_qpos_adr] = q[j];
  mj_kinematics(model_.get(), data_.get());
}

Pose MujocoReference::bodyPose(int b) const noexcept {
  Pose T = Pose::Identity();
  T.translation() = Eigen::Map<const Vector3>(data_->xpos + 3 * b);
  T.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(data_->xmat + 9 * b);
  return T;
}

Pose MujocoReference::sitePose(int s) const noexcept {
  Pose T = Pose::Identity();
  T.translation() = Eigen::Map<const Vector3>(data_->site_xpos + 3 * s);
  T.linear() =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(data_->site_xmat + 9 * s);
  return T;
}

Jacobian MujocoReference::siteJacobian(const RobotModel& robot, int site_id) noexcept {
  mj_comPos(model_.get(), data_.get());
  const auto nv = static_cast<std::size_t>(model_->nv);
  std::vector<mjtNum> jacp(3 * nv);
  std::vector<mjtNum> jacr(3 * nv);
  mj_jacSite(model_.get(), data_.get(), jacp.data(), jacr.data(), site_id);
  Jacobian J;
  for (int j = 0; j < kNumJoints; ++j) {
    const auto col = static_cast<std::size_t>(robot.link(j).mj_dof_adr);
    for (std::size_t r = 0; r < 3; ++r) {
      J(static_cast<int>(r), j) = jacp[r * nv + col];
      J(static_cast<int>(r) + 3, j) = jacr[r * nv + col];
    }
  }
  return J;
}

}  // namespace amc::testing
