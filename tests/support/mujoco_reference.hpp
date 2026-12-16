#pragma once
// MuJoCo as a reference implementation. Tests and benchmarks only (PLAN.md, Rules 1): core code
// never calls mj_kinematics / mj_jac*.

#include <memory>
#include <string>

#include <mujoco/mujoco.h>

#include <amc/core/types.hpp>
#include <amc/model/robot_model.hpp>

namespace amc::testing {

/// Path helpers (compiled in by CMake).
[[nodiscard]] std::string modelsDir();
[[nodiscard]] std::string resultsDir();
[[nodiscard]] std::string cellXmlPath();

/// Owns an mjModel/mjData pair and evaluates MuJoCo's own kinematics for the arm.
class MujocoReference {
 public:
  /// Load from an MJCF file. Throws std::runtime_error on failure.
  explicit MujocoReference(const std::string& xml_path);
  /// Take ownership of an already compiled model.
  explicit MujocoReference(mjModel* model);

  [[nodiscard]] const mjModel& model() const noexcept { return *model_; }
  [[nodiscard]] const mjData& data() const noexcept { return *data_; }

  /// Set the arm joints of `robot` to q (other qpos untouched) and run mj_kinematics.
  void setArm(const RobotModel& robot, const JointVector& q) noexcept;

  [[nodiscard]] Pose bodyPose(int body_id) const noexcept;
  [[nodiscard]] Pose sitePose(int site_id) const noexcept;

  /// MuJoCo's site Jacobian (mj_jacSite) restricted to the arm's dofs, rows [jacp; jacr].
  /// Requires setArm() first (calls mj_comPos internally).
  [[nodiscard]] Jacobian siteJacobian(const RobotModel& robot, int site_id) noexcept;

 private:
  struct ModelDeleter {
    void operator()(mjModel* m) const noexcept { mj_deleteModel(m); }
  };
  struct DataDeleter {
    void operator()(mjData* d) const noexcept { mj_deleteData(d); }
  };
  std::unique_ptr<mjModel, ModelDeleter> model_;
  std::unique_ptr<mjData, DataDeleter> data_;
};

}  // namespace amc::testing
