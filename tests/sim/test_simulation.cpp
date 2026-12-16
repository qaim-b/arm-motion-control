// M0 smoke tests: the kitchen scene loads with torque actuators and seeded grocery items,
// physics steps stably, the items stay put on the counter, and the suction weld holds and
// releases an item.

#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>

#include <gtest/gtest.h>

#include <amc/sim/simulation.hpp>
#include <amc/sim/trajectory_log.hpp>

namespace amc::sim {
namespace {

// Joint-space PD around a fixed target, enough to hold the arm for a smoke test (M6 replaces it).
JointVector holdTorque(const Simulation& sim, const JointVector& target) {
  JointVector kp;
  JointVector kd;
  kp << 3000, 3000, 2000, 300, 300, 100;
  kd << 150, 150, 100, 15, 15, 5;
  return kp.cwiseProduct(target - sim.jointPositions()) - kd.cwiseProduct(sim.jointVelocities());
}

bool allFinite(const mjModel& m, const mjData& d) {
  for (int i = 0; i < static_cast<int>(m.nq); ++i) {
    if (!std::isfinite(d.qpos[i])) return false;
  }
  for (int i = 0; i < static_cast<int>(m.nv); ++i) {
    if (!std::isfinite(d.qvel[i])) return false;
  }
  return true;
}

class SimulationTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    ScenarioConfig config;
    config.seed = 7;
    sim_ = std::make_unique<Simulation>(Simulation::create(config));
  }
  static void TearDownTestSuite() { sim_.reset(); }
  void SetUp() override { sim_->reset(); }
  // Loading the cell takes ~1 s, so the suite shares one instance and resets it per test.
  static std::unique_ptr<Simulation> sim_;
};
std::unique_ptr<Simulation> SimulationTest::sim_;

TEST_F(SimulationTest, CellHasArmItemsTorqueMotorsAndWelds) {
  const mjModel& m = sim_->model();
  EXPECT_EQ(sim_->numBoxes(), 8);
  EXPECT_EQ(m.nq, 6 + 7 * 8);
  EXPECT_EQ(m.nu, 6);
  EXPECT_EQ(m.neq, 8);
  EXPECT_DOUBLE_EQ(m.opt.timestep, 0.001);
  const double expected_limit[6] = {150, 150, 150, 28, 28, 28};
  for (int a = 0; a < 6; ++a) {
    EXPECT_EQ(m.actuator_gaintype[a], mjGAIN_FIXED);
    EXPECT_EQ(m.actuator_biastype[a], mjBIAS_NONE);  // pure torque, no servo bias
    EXPECT_DOUBLE_EQ(m.actuator_gainprm[mjNGAIN * a], 1.0);
    EXPECT_DOUBLE_EQ(m.actuator_ctrlrange[2 * a], -expected_limit[a]);
    EXPECT_DOUBLE_EQ(m.actuator_ctrlrange[2 * a + 1], expected_limit[a]);
  }
  for (int eq = 0; eq < 8; ++eq) {
    EXPECT_EQ(m.eq_type[eq], mjEQ_WELD);
    EXPECT_FALSE(m.eq_active0[eq]);
  }
}

TEST_F(SimulationTest, CellGeometryMatchesTheXml) {
  const CellGeometry& cell = sim_->scenario().cell;
  EXPECT_EQ(cell.counter, "counter_top");
  EXPECT_LT((cell.counter_top.translation() - Vector3(0.55, 0.17, 0.0)).norm(), 1e-12);
  EXPECT_LT((cell.staging.translation() - Vector3(0.47, 0.165, 0.0)).norm(), 1e-12);
  EXPECT_DOUBLE_EQ(cell.staging_half_x, 0.35);
  EXPECT_DOUBLE_EQ(cell.staging_half_y, 0.415);
  EXPECT_LT(cell.robot_axis.head<2>().norm(), 1e-12);
  EXPECT_LT((cell.shoulder_center - Vector3(0.0, 0.0, 0.163)).norm(), 1e-12);

  // Two shelf levels, lowest first, open towards the robot (+x), 0.90 m wide with six spots.
  ASSERT_EQ(cell.shelves.size(), 2U);
  const ShelfLevel& low = cell.shelves[0];
  const ShelfLevel& mid = cell.shelves[1];
  EXPECT_EQ(low.board, "shelf_board_low");
  EXPECT_EQ(mid.board, "shelf_board_mid");
  EXPECT_LT((low.top.translation() - Vector3(-0.68, 0.0, -0.47)).norm(), 1e-12);
  EXPECT_LT((mid.top.translation() - Vector3(-0.68, 0.0, 0.12)).norm(), 1e-12);
  for (const ShelfLevel* level : {&low, &mid}) {
    EXPECT_LT((level->top.linear().col(1) - Vector3::UnitX()).norm(), 1e-12);  // front: +x
    EXPECT_LT((level->top.linear().col(2) - Vector3::UnitZ()).norm(), 1e-12);
    EXPECT_NEAR(level->half_width, 0.45, 1e-12);
    EXPECT_NEAR(level->half_depth, 0.16, 1e-12);
    EXPECT_EQ(level->spots.size(), 6U);
  }
  // Headroom: to the underside of the board above, and of the unit's top.
  EXPECT_NEAR(low.headroom, 0.57, 1e-12);
  EXPECT_NEAR(mid.headroom, 0.67, 1e-12);
}

TEST_F(SimulationTest, ResetPutsArmHomeAndItemsOnTheCounter) {
  EXPECT_TRUE(sim_->jointPositions().isApprox(homeConfiguration(), 1e-15));
  for (int i = 0; i < sim_->numBoxes(); ++i) {
    EXPECT_TRUE(
        sim_->boxPose(i).isApprox(sim_->scenario().boxes[static_cast<std::size_t>(i)].pose, 1e-9));
  }
}

TEST_F(SimulationTest, StepsStablyAndItemsStayPut) {
  for (int k = 0; k < 1500; ++k) {
    sim_->setJointTorques(holdTorque(*sim_, homeConfiguration()));
    sim_->step();
  }
  ASSERT_TRUE(allFinite(sim_->model(), sim_->data()));
  EXPECT_NEAR(sim_->time(), 1.5, 1e-9);
  EXPECT_LT((sim_->jointPositions() - homeConfiguration()).cwiseAbs().maxCoeff(), 0.05);
  for (int i = 0; i < sim_->numBoxes(); ++i) {
    const Pose& start = sim_->scenario().boxes[static_cast<std::size_t>(i)].pose;
    const Pose now = sim_->boxPose(i);
    EXPECT_LT((now.translation() - start.translation()).norm(), 0.01) << "item " << i;
  }
}

TEST_F(SimulationTest, ZeroTorqueArmFallsUnderGravity) {
  const JointVector q0 = sim_->jointPositions();
  sim_->setJointTorques(JointVector::Zero());
  sim_->step(200);
  EXPECT_GT((sim_->jointPositions() - q0).norm(), 0.01);  // motors, not position servos
}

TEST_F(SimulationTest, WeldHoldsBoxRelativeToToolThenReleases) {
  // Put an item in the air just under the suction cup (arm at home), then switch the grasp on.
  const int item = sim_->numBoxes() - 1;
  const BoxSpec& spec = sim_->scenario().boxes[static_cast<std::size_t>(item)];
  const int joint = mj_name2id(&sim_->model(), mjOBJ_JOINT, (spec.name + "_joint").c_str());
  ASSERT_GE(joint, 0);
  const Pose under_cup = sim_->toolPose() * Pose(Eigen::Translation3d(0, 0, 0.5 * spec.size.z()));
  mjtNum* qpos = sim_->data().qpos + sim_->model().jnt_qposadr[joint];
  const Eigen::Quaterniond quat(under_cup.linear());
  for (int k = 0; k < 3; ++k)
    qpos[k] = under_cup.translation()[k];
  qpos[3] = quat.w();
  qpos[4] = quat.x();
  qpos[5] = quat.y();
  qpos[6] = quat.z();
  sim_->setJointPositions(homeConfiguration());  // mj_forward
  sim_->attachBox(item);
  EXPECT_EQ(sim_->attachedBox(), item);
  const Pose rel0 = sim_->toolPose().inverse() * sim_->boxPose(item);
  // Swing the arm over the gap between the counter and the shelf unit while holding the item.
  JointVector target = homeConfiguration();
  target[0] += 0.3;
  for (int k = 0; k < 1500; ++k) {
    sim_->setJointTorques(holdTorque(*sim_, target));
    sim_->step();
  }
  ASSERT_TRUE(allFinite(sim_->model(), sim_->data()));
  const Pose rel1 = sim_->toolPose().inverse() * sim_->boxPose(item);
  EXPECT_LT((rel1.translation() - rel0.translation()).norm(), 0.01);
  const double z_held = sim_->boxPose(item).translation().z();

  sim_->detachBox();
  EXPECT_EQ(sim_->attachedBox(), -1);
  for (int k = 0; k < 300; ++k) {
    sim_->setJointTorques(holdTorque(*sim_, target));
    sim_->step();
  }
  EXPECT_LT(sim_->boxPose(item).translation().z(), z_held - 0.1);  // falls once released
}

TEST_F(SimulationTest, TrajectoryCsvHasHeaderAndRows) {
  const std::string path = ::testing::TempDir() + "amc_traj_test.csv";
  {
    TrajectoryCsvWriter writer(path, sim_->model());
    for (int k = 0; k < 3; ++k) {
      sim_->step();
      writer.write(sim_->data());
    }
    EXPECT_EQ(writer.rows(), 3);
  }
  std::ifstream in(path);
  std::string header;
  std::getline(in, header);
  EXPECT_EQ(header.rfind("time,qpos_0,", 0), 0U);
  int columns = 1;
  for (const char c : header)
    columns += (c == ',') ? 1 : 0;
  EXPECT_EQ(columns, 1 + static_cast<int>(sim_->model().nq));
  int rows = 0;
  for (std::string line; std::getline(in, line);)
    ++rows;
  EXPECT_EQ(rows, 3);
  std::remove(path.c_str());
}

TEST(SimulationFromFile, LoadsCellWithoutBoxes) {
  Simulation sim = Simulation::fromXmlFile(defaultCellXmlPath());
  EXPECT_EQ(sim.numBoxes(), 0);
  EXPECT_EQ(sim.model().nq, 6);
  sim.step(10);
  EXPECT_TRUE(allFinite(sim.model(), sim.data()));
}

TEST(SimulationFromFile, MissingFileThrows) {
  EXPECT_THROW((void)Simulation::fromXmlFile("/nonexistent/cell.xml"), std::runtime_error);
}

}  // namespace
}  // namespace amc::sim
