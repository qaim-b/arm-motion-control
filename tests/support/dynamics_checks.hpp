#pragma once
// M4 acceptance checks (PLAN.md, M4) and the MuJoCo dynamics reference, shared by the GoogleTest
// suite (tests/dynamics) and bench/m4_acceptance, so the saved numbers come from the code ctest
// runs. MuJoCo's own dynamics (mj_inverse, mj_fullM, mj_forward) are used here as references
// only (PLAN.md, Rules 1).

#include <array>
#include <cstdint>
#include <memory>
#include <random>
#include <string>

#include <mujoco/mujoco.h>

#include <amc/core/types.hpp>
#include <amc/dynamics/dynamics_model.hpp>
#include <amc/model/robot_model.hpp>

namespace amc::testing {

/// Compile `xml_path` with `payload` added as a rigid, geom-less body under the robot's tip body,
/// at the tool frame (robot.tipTTool()). Returns an owning pointer (mj_deleteModel). Throws on
/// errors.
[[nodiscard]] mjModel* compileWithPayload(const std::string& xml_path, const RobotModel& robot,
                                          const dynamics::Payload& payload);

/// The 4 kg test payload used by the M4/M5 checks: a 0.35 x 0.25 x 0.20 m solid box hanging
/// below the suction cup, its centre 0.10 m along tool z with a (0.03, -0.02) m offset and a
/// 0.3 rad yaw, so the inertia is not diagonal and the COM is off the tool axis.
[[nodiscard]] dynamics::Payload testPayload(double mass = 4.0);

/// MuJoCo dynamics for the arm's 6 dofs (other dofs held at zero). Constraints (contacts, joint
/// limits, friction loss) are disabled, so mj_inverse returns the smooth dynamics only:
/// qfrc_inverse = M qacc + qfrc_bias - qfrc_passive.
class MujocoDynamics {
 public:
  /// Takes ownership of `model`.
  MujocoDynamics(mjModel* model, const RobotModel& robot);

  [[nodiscard]] mjModel& model() noexcept { return *model_; }
  [[nodiscard]] JointVector inverse(const JointVector& q, const JointVector& qd,
                                    const JointVector& qdd) noexcept;  ///< mj_inverse
  [[nodiscard]] Matrix6 massMatrix(const JointVector& q) noexcept;     ///< mj_fullM
  [[nodiscard]] JointVector bias(const JointVector& q, const JointVector& qd) noexcept;  ///< rne
  [[nodiscard]] JointVector forward(const JointVector& q, const JointVector& qd,
                                    const JointVector& tau) noexcept;  ///< mj_forward qacc

 private:
  void set(const JointVector& q, const JointVector& qd) noexcept;

  struct ModelDeleter {
    void operator()(mjModel* m) const noexcept { mj_deleteModel(m); }
  };
  struct DataDeleter {
    void operator()(mjData* d) const noexcept { mj_deleteData(d); }
  };
  std::unique_ptr<mjModel, ModelDeleter> model_;
  std::unique_ptr<mjData, DataDeleter> data_;
  std::array<int, kNumJoints> qpos_adr_{};
  std::array<int, kNumJoints> dof_adr_{};
};

/// Random (q, qd, qdd): q uniform in the joint limits, |qd_i| <= qd_max, |qdd_i| <= qdd_max.
class StateSampler {
 public:
  StateSampler(const RobotModel& robot, std::uint64_t seed, double qd_max = kPi,
               double qdd_max = 20.0);
  [[nodiscard]] double unit();  ///< [0, 1)
  [[nodiscard]] JointVector q();
  [[nodiscard]] JointVector qd();
  [[nodiscard]] JointVector qdd();

 private:
  [[nodiscard]] JointVector symmetric(double bound);
  std::mt19937_64 engine_;
  JointVector lower_;
  JointVector upper_;
  double qd_max_;
  double qdd_max_;
};

// ---------------------------------------------------------------- RNEA vs mj_inverse
struct RneaCheck {
  std::string label;
  int samples = 0;
  double payload_mass = 0;
  double qd_max = 0;
  double qdd_max = 0;
  double max_abs_error = 0;       ///< N m, max over samples and joints
  double max_relative_error = 0;  ///< |error| / max(1, |tau_mujoco|)
  double max_abs_torque = 0;      ///< N m, largest |tau| seen (scale of the test)
  double tolerance = 1e-6;
  [[nodiscard]] bool pass() const { return samples > 0 && max_abs_error <= tolerance; }
};
[[nodiscard]] RneaCheck checkRnea(const dynamics::DynamicsModel& model, MujocoDynamics& reference,
                                  int samples, std::uint64_t seed, const std::string& label);

// ---------------------------------------------------------------- CRBA vs mj_fullM
struct MassMatrixCheck {
  std::string label;
  int samples = 0;
  double max_abs_error = 0;   ///< max |M - M_mujoco| over all entries
  double max_asymmetry = 0;   ///< max |M - M^T| (exactly 0 by construction)
  double min_eigenvalue = 0;  ///< smallest eigenvalue seen (SPD: > 0)
  double max_eigenvalue = 0;
  int cholesky_failures = 0;         ///< LLT failures (SPD: 0)
  double max_rnea_column_error = 0;  ///< max |M e_j - (RNEA(q,0,e_j) - g(q))|, internal check
  double tolerance = 1e-9;
  [[nodiscard]] bool pass() const {
    return samples > 0 && max_abs_error <= tolerance && max_asymmetry == 0.0 &&
           min_eigenvalue > 0.0 && cholesky_failures == 0;
  }
};
[[nodiscard]] MassMatrixCheck checkMassMatrix(const dynamics::DynamicsModel& model,
                                              MujocoDynamics& reference, int samples,
                                              std::uint64_t seed, const std::string& label);

[[nodiscard]] std::string toJson(const RneaCheck& c);
[[nodiscard]] std::string toJson(const MassMatrixCheck& c);

}  // namespace amc::testing
