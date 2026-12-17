#pragma once
// MuJoCo plant wrapper: loads the scene, adds the seeded grocery items (box bodies), steps
// physics, and switches the suction grasp. This is the only module (with apps/tests) that includes
// MuJoCo headers.
//
// Robot I/O is in joint order 0..5 (RobotModel order). Torques go to the six <motor> actuators
// (ctrl in N m; MuJoCo clamps to ctrlrange = the UR5e torque limits).
//
// Grasp: each box has an inactive weld equality "grasp_<box>" between body "suction_tool" and the
// box. attachBox() stores the current tool-to-box pose in the weld and activates it, so the box
// keeps its pose relative to the tool; detachBox() deactivates it.

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <amc/core/types.hpp>
#include <amc/model/robot_model.hpp>
#include <amc/sim/kitchen.hpp>
#include <amc/sim/scenario.hpp>

namespace amc::sim {

/// UR "home" pose from the Menagerie keyframe: upper arm vertical, tool pointing down.
[[nodiscard]] JointVector homeConfiguration() noexcept;

/// Static geometry of a compiled scene (counter top, staging area, shelf levels with their
/// headroom, robot axis, shoulder centre). Throws if "counter_top" or "staging_area" is missing.
[[nodiscard]] CellGeometry readCellGeometry(const mjModel& model);

/// BoxAcceptor used by Simulation::create: the box's top-down grasp (BoxSpec::topDownGrasp), and
/// the same grasp `pre_grasp` metres higher (the sequencer's shortest approach), each have an
/// analytic IK solution inside the joint limits whose three singularity measures
/// (UrAnalyticIk::singularity) all exceed `min_margin`. Far from the robot this is what limits
/// tall items: their grasp is high, and the wrist rides 0.22 m above it. Keeps its own copy of
/// the robot model.
[[nodiscard]] BoxAcceptor topDownGraspAcceptor(const RobotModel& robot, double min_margin = 0.05,
                                               double pre_grasp = 0.05);

class Simulation {
 public:
  /// Cell from config.cell_xml plus the boxes of generateScenario(config). Throws on errors.
  static Simulation create(const ScenarioConfig& config);
  /// The cell with a fixed kitchen's items on their shelf spots (kitchenScenario). The
  /// scenario's config.cell_xml is `cell_xml`, its seed 0. Throws on errors.
  static Simulation create(const Kitchen& kitchen,
                           const std::string& cell_xml = defaultCellXmlPath());
  /// Any MJCF file that contains the arm (no boxes). Throws on errors.
  static Simulation fromXmlFile(const std::string& path);

  Simulation(Simulation&&) noexcept;
  Simulation& operator=(Simulation&&) noexcept;
  Simulation(const Simulation&) = delete;
  Simulation& operator=(const Simulation&) = delete;
  ~Simulation();

  [[nodiscard]] const mjModel& model() const noexcept { return *model_; }
  /// For plant variations set before stepping (joint friction, damping, contact flags; see
  /// sim/plant.hpp). robot() is not updated: it keeps the values the file was loaded with.
  [[nodiscard]] mjModel& mutableModel() noexcept { return *model_; }
  [[nodiscard]] mjData& data() noexcept { return *data_; }
  [[nodiscard]] const mjData& data() const noexcept { return *data_; }
  [[nodiscard]] const RobotModel& robot() const noexcept { return robot_; }
  [[nodiscard]] const Scenario& scenario() const noexcept { return scenario_; }

  /// mj_resetData, arm at homeConfiguration(), boxes at their initial poses, grasp off.
  void reset() noexcept;

  /// Set arm joint positions (velocities zeroed) and recompute derived quantities (mj_forward).
  void setJointPositions(const JointVector& q) noexcept;
  [[nodiscard]] JointVector jointPositions() const noexcept;
  [[nodiscard]] JointVector jointVelocities() const noexcept;
  /// Motor torques (N m) applied from the next step on.
  void setJointTorques(const JointVector& tau) noexcept;
  [[nodiscard]] JointVector jointTorques() const noexcept;

  void step(int n = 1) noexcept;
  [[nodiscard]] double time() const noexcept;
  [[nodiscard]] double timestep() const noexcept;

  [[nodiscard]] int numBoxes() const noexcept { return static_cast<int>(box_body_ids_.size()); }
  /// Current box pose (world), from the simulator state.
  [[nodiscard]] Pose boxPose(int i) const noexcept;
  /// Current TCP pose (world), from the simulator's site_xpos/site_xmat.
  [[nodiscard]] Pose toolPose() const noexcept;

  /// Weld box i to the tool at their current relative pose. Releases any previous grasp.
  void attachBox(int i) noexcept;
  void detachBox() noexcept;
  /// Index of the attached box, or -1.
  [[nodiscard]] int attachedBox() const noexcept { return attached_box_; }

  /// Hermetic binary model (MJB, meshes embedded) for offline rendering (scripts/render_video.py).
  void saveModelBinary(const std::string& path) const;

 private:
  struct ModelDeleter {
    void operator()(mjModel* m) const noexcept;
  };
  struct DataDeleter {
    void operator()(mjData* d) const noexcept;
  };

  Simulation(mjModel* model, Scenario scenario);

  std::unique_ptr<mjModel, ModelDeleter> model_;
  std::unique_ptr<mjData, DataDeleter> data_;
  RobotModel robot_;
  Scenario scenario_;
  std::vector<int> box_body_ids_;
  std::vector<int> grasp_eq_ids_;
  int tool_body_id_ = -1;
  int attached_box_ = -1;
  std::array<int, kNumJoints> actuator_ids_{};
};

}  // namespace amc::sim
