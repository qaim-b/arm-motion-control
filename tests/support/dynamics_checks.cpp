#include "dynamics_checks.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

namespace amc::testing {
namespace {

struct SpecDeleter {
  void operator()(mjSpec* s) const noexcept { mj_deleteSpec(s); }
};

std::string num(double v) {
  std::ostringstream s;
  s << std::setprecision(6) << v;
  return s.str();
}

const char* boolean(bool b) {
  return b ? "true" : "false";
}

}  // namespace

mjModel* compileWithPayload(const std::string& xml_path, const RobotModel& robot,
                            const dynamics::Payload& payload) {
  std::array<char, 1024> error{};
  std::unique_ptr<mjSpec, SpecDeleter> spec(
      mj_parseXML(xml_path.c_str(), nullptr, error.data(), static_cast<int>(error.size())));
  if (!spec) throw std::runtime_error("compileWithPayload: " + std::string(error.data()));
  const std::string tip_name = robot.link(kNumJoints - 1).body_name;
  mjsBody* tip = mjs_findBody(spec.get(), tip_name.c_str());
  if (tip == nullptr) throw std::runtime_error("compileWithPayload: no body " + tip_name);

  mjsBody* body = mjs_addBody(tip, nullptr);
  mjs_setName(body->element, "test_payload");
  const Pose& tip_T_tool = robot.tipTTool();
  const Eigen::Quaterniond quat(tip_T_tool.linear());
  for (int k = 0; k < 3; ++k)
    body->pos[k] = tip_T_tool.translation()[k];
  body->quat[0] = quat.w();
  body->quat[1] = quat.x();
  body->quat[2] = quat.y();
  body->quat[3] = quat.z();
  body->mass = payload.mass;
  for (int k = 0; k < 3; ++k)
    body->ipos[k] = payload.com[k];
  const Matrix3& I = payload.inertia_com;
  // MuJoCo order: Ixx Iyy Izz Ixy Ixz Iyz (it diagonalises this and sets iquat itself).
  body->fullinertia[0] = I(0, 0);
  body->fullinertia[1] = I(1, 1);
  body->fullinertia[2] = I(2, 2);
  body->fullinertia[3] = I(0, 1);
  body->fullinertia[4] = I(0, 2);
  body->fullinertia[5] = I(1, 2);
  body->explicitinertial = 1;

  mjModel* model = mj_compile(spec.get(), nullptr);
  if (model == nullptr) {
    throw std::runtime_error("compileWithPayload: " + std::string(mjs_getError(spec.get())));
  }
  return model;
}

dynamics::Payload testPayload(double mass) {
  Pose tool_T_box = Pose::Identity();
  tool_T_box.linear() = Eigen::AngleAxisd(0.3, Vector3::UnitZ()).toRotationMatrix();
  tool_T_box.translation() = Vector3(0.03, -0.02, 0.10);
  return dynamics::Payload::solidBox(mass, Vector3(0.35, 0.25, 0.20), tool_T_box);
}

MujocoDynamics::MujocoDynamics(mjModel* model, const RobotModel& robot) : model_(model) {
  if (!model_) throw std::runtime_error("MujocoDynamics: null model");
  model_->opt.disableflags |= mjDSBL_CONSTRAINT;
  data_.reset(mj_makeData(model_.get()));
  for (int j = 0; j < kNumJoints; ++j) {
    qpos_adr_[static_cast<std::size_t>(j)] = robot.link(j).mj_qpos_adr;
    dof_adr_[static_cast<std::size_t>(j)] = robot.link(j).mj_dof_adr;
  }
}

void MujocoDynamics::set(const JointVector& q, const JointVector& qd) noexcept {
  for (int j = 0; j < kNumJoints; ++j) {
    const auto k = static_cast<std::size_t>(j);
    data_->qpos[qpos_adr_[k]] = q[j];
    data_->qvel[dof_adr_[k]] = qd[j];
  }
}

JointVector MujocoDynamics::inverse(const JointVector& q, const JointVector& qd,
                                    const JointVector& qdd) noexcept {
  set(q, qd);
  for (int j = 0; j < kNumJoints; ++j)
    data_->qacc[dof_adr_[static_cast<std::size_t>(j)]] = qdd[j];
  mj_inverse(model_.get(), data_.get());
  JointVector tau;
  for (int j = 0; j < kNumJoints; ++j)
    tau[j] = data_->qfrc_inverse[dof_adr_[static_cast<std::size_t>(j)]];
  return tau;
}

Matrix6 MujocoDynamics::massMatrix(const JointVector& q) noexcept {
  set(q, JointVector::Zero());
  mj_forward(model_.get(), data_.get());
  const auto nv = static_cast<std::size_t>(model_->nv);
  std::vector<mjtNum> full(nv * nv);
  mj_fullM(model_.get(), data_.get(), full.data());
  Matrix6 M;
  for (int r = 0; r < kNumJoints; ++r) {
    for (int c = 0; c < kNumJoints; ++c) {
      const auto ra = static_cast<std::size_t>(dof_adr_[static_cast<std::size_t>(r)]);
      const auto ca = static_cast<std::size_t>(dof_adr_[static_cast<std::size_t>(c)]);
      M(r, c) = full[ra * nv + ca];
    }
  }
  return M;
}

JointVector MujocoDynamics::bias(const JointVector& q, const JointVector& qd) noexcept {
  set(q, qd);
  mj_forward(model_.get(), data_.get());
  JointVector h;
  for (int j = 0; j < kNumJoints; ++j)
    h[j] = data_->qfrc_bias[dof_adr_[static_cast<std::size_t>(j)]];
  return h;
}

JointVector MujocoDynamics::forward(const JointVector& q, const JointVector& qd,
                                    const JointVector& tau) noexcept {
  set(q, qd);
  for (int j = 0; j < kNumJoints; ++j)
    data_->qfrc_applied[dof_adr_[static_cast<std::size_t>(j)]] = tau[j];
  mj_forward(model_.get(), data_.get());
  JointVector qdd;
  for (int j = 0; j < kNumJoints; ++j) {
    qdd[j] = data_->qacc[dof_adr_[static_cast<std::size_t>(j)]];
    data_->qfrc_applied[dof_adr_[static_cast<std::size_t>(j)]] = 0.0;
  }
  return qdd;
}

StateSampler::StateSampler(const RobotModel& robot, std::uint64_t seed, double qd_max,
                           double qdd_max)
    : engine_(seed),
      lower_(robot.lowerLimits()),
      upper_(robot.upperLimits()),
      qd_max_(qd_max),
      qdd_max_(qdd_max) {}

double StateSampler::unit() {
  return static_cast<double>(engine_() >> 11U) * 0x1.0p-53;
}

JointVector StateSampler::q() {
  JointVector v;
  for (int j = 0; j < kNumJoints; ++j)
    v[j] = lower_[j] + (upper_[j] - lower_[j]) * unit();
  return v;
}

JointVector StateSampler::symmetric(double bound) {
  JointVector v;
  for (int j = 0; j < kNumJoints; ++j)
    v[j] = bound * (2.0 * unit() - 1.0);
  return v;
}

JointVector StateSampler::qd() {
  return symmetric(qd_max_);
}

JointVector StateSampler::qdd() {
  return symmetric(qdd_max_);
}

RneaCheck checkRnea(const dynamics::DynamicsModel& model, MujocoDynamics& reference, int samples,
                    std::uint64_t seed, const std::string& label) {
  RneaCheck check;
  check.label = label;
  check.samples = samples;
  check.payload_mass = model.payload().mass;
  StateSampler sampler(model.robot(), seed);
  check.qd_max = kPi;
  check.qdd_max = 20.0;
  for (int n = 0; n < samples; ++n) {
    // One statement per draw: the evaluation order of function arguments is unspecified.
    const JointVector q = sampler.q();
    const JointVector qd = sampler.qd();
    const JointVector qdd = sampler.qdd();
    const JointVector ours = model.inverseDynamics(q, qd, qdd);
    const JointVector theirs = reference.inverse(q, qd, qdd);
    for (int j = 0; j < kNumJoints; ++j) {
      const double e = std::abs(ours[j] - theirs[j]);
      check.max_abs_error = std::max(check.max_abs_error, e);
      check.max_relative_error =
          std::max(check.max_relative_error, e / std::max(1.0, std::abs(theirs[j])));
      check.max_abs_torque = std::max(check.max_abs_torque, std::abs(theirs[j]));
    }
  }
  return check;
}

MassMatrixCheck checkMassMatrix(const dynamics::DynamicsModel& model, MujocoDynamics& reference,
                                int samples, std::uint64_t seed, const std::string& label) {
  MassMatrixCheck check;
  check.label = label;
  check.samples = samples;
  check.min_eigenvalue = std::numeric_limits<double>::infinity();
  StateSampler sampler(model.robot(), seed);
  for (int n = 0; n < samples; ++n) {
    const JointVector q = sampler.q();
    const Matrix6 M = model.massMatrix(q);
    const Matrix6 M_ref = reference.massMatrix(q);
    check.max_abs_error = std::max(check.max_abs_error, (M - M_ref).cwiseAbs().maxCoeff());
    check.max_asymmetry = std::max(check.max_asymmetry, (M - M.transpose()).cwiseAbs().maxCoeff());
    const Eigen::SelfAdjointEigenSolver<Matrix6> eig(M, Eigen::EigenvaluesOnly);
    check.min_eigenvalue = std::min(check.min_eigenvalue, eig.eigenvalues().minCoeff());
    check.max_eigenvalue = std::max(check.max_eigenvalue, eig.eigenvalues().maxCoeff());
    const Eigen::LLT<Matrix6> llt(M);
    if (llt.info() != Eigen::Success) ++check.cholesky_failures;
    for (int j = 0; j < kNumJoints; ++j) {
      const JointVector col = model.rnea(q, JointVector::Zero(), JointVector::Unit(j), 0.0);
      check.max_rnea_column_error =
          std::max(check.max_rnea_column_error, (col - M.col(j)).cwiseAbs().maxCoeff());
    }
  }
  return check;
}

std::string toJson(const RneaCheck& c) {
  std::ostringstream s;
  s << "{\"label\": \"" << c.label << "\", \"samples\": " << c.samples
    << ", \"payload_mass_kg\": " << num(c.payload_mass) << ", \"qd_max_rad_s\": " << num(c.qd_max)
    << ", \"qdd_max_rad_s2\": " << num(c.qdd_max)
    << ", \"max_abs_error_Nm\": " << num(c.max_abs_error)
    << ", \"max_relative_error\": " << num(c.max_relative_error)
    << ", \"max_abs_torque_Nm\": " << num(c.max_abs_torque)
    << ", \"tolerance_Nm\": " << num(c.tolerance) << ", \"pass\": " << boolean(c.pass()) << "}";
  return s.str();
}

std::string toJson(const MassMatrixCheck& c) {
  std::ostringstream s;
  s << "{\"label\": \"" << c.label << "\", \"samples\": " << c.samples
    << ", \"max_abs_error\": " << num(c.max_abs_error)
    << ", \"max_asymmetry\": " << num(c.max_asymmetry)
    << ", \"min_eigenvalue\": " << num(c.min_eigenvalue)
    << ", \"max_eigenvalue\": " << num(c.max_eigenvalue)
    << ", \"cholesky_failures\": " << c.cholesky_failures
    << ", \"max_rnea_column_error\": " << num(c.max_rnea_column_error)
    << ", \"tolerance\": " << num(c.tolerance) << ", \"pass\": " << boolean(c.pass()) << "}";
  return s.str();
}

}  // namespace amc::testing
