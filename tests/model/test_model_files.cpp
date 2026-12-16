// models/ur5e_torque.xml is a hand-derived copy of Menagerie's ur5e.xml. This test loads both
// and checks that everything except the documented changes (actuators, tool, keyframe) is equal.

#include <array>
#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#ifndef AMC_MENAGERIE_UR5E_DIR
#error "AMC_MENAGERIE_UR5E_DIR must be defined by the build"
#endif
#ifndef AMC_MODELS_DIR
#error "AMC_MODELS_DIR must be defined by the build"
#endif

namespace {

using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;

ModelPtr load(const std::string& path) {
  std::array<char, 1024> error{};
  ModelPtr m(mj_loadXML(path.c_str(), nullptr, error.data(), static_cast<int>(error.size())),
             &mj_deleteModel);
  EXPECT_TRUE(m) << path << ": " << error.data();
  return m;
}

int body(const mjModel& m, const char* name) {
  return mj_name2id(&m, mjOBJ_BODY, name);
}
int joint(const mjModel& m, const char* name) {
  return mj_name2id(&m, mjOBJ_JOINT, name);
}

TEST(ModelFiles, DerivedUr5eMatchesMenagerieExceptDocumentedChanges) {
  const ModelPtr original = load(std::string(AMC_MENAGERIE_UR5E_DIR) + "/ur5e.xml");
  const ModelPtr ours = load(std::string(AMC_MODELS_DIR) + "/ur5e_torque.xml");
  ASSERT_TRUE(original && ours);
  const mjModel& a = *original;
  const mjModel& b = *ours;

  for (const char* name : {"base", "shoulder_link", "upper_arm_link", "forearm_link",
                           "wrist_1_link", "wrist_2_link", "wrist_3_link"}) {
    const int ia = body(a, name);
    const int ib = body(b, name);
    ASSERT_GE(ia, 0) << name;
    ASSERT_GE(ib, 0) << name;
    for (int k = 0; k < 3; ++k) {
      EXPECT_EQ(a.body_pos[3 * ia + k], b.body_pos[3 * ib + k]) << name;
      EXPECT_EQ(a.body_ipos[3 * ia + k], b.body_ipos[3 * ib + k]) << name;
      EXPECT_EQ(a.body_inertia[3 * ia + k], b.body_inertia[3 * ib + k]) << name;
    }
    for (int k = 0; k < 4; ++k) {
      EXPECT_EQ(a.body_quat[4 * ia + k], b.body_quat[4 * ib + k]) << name;
      EXPECT_EQ(a.body_iquat[4 * ia + k], b.body_iquat[4 * ib + k]) << name;
    }
    EXPECT_EQ(a.body_mass[ia], b.body_mass[ib]) << name;
  }

  const std::array<const char*, 6> joints = {"shoulder_pan_joint", "shoulder_lift_joint",
                                             "elbow_joint",        "wrist_1_joint",
                                             "wrist_2_joint",      "wrist_3_joint"};
  const std::array<const char*, 6> actuators = {"shoulder_pan", "shoulder_lift", "elbow",
                                                "wrist_1",      "wrist_2",       "wrist_3"};
  for (std::size_t i = 0; i < joints.size(); ++i) {
    const int ja = joint(a, joints[i]);
    const int jb = joint(b, joints[i]);
    ASSERT_GE(ja, 0);
    ASSERT_GE(jb, 0);
    for (int k = 0; k < 3; ++k) {
      EXPECT_EQ(a.jnt_axis[3 * ja + k], b.jnt_axis[3 * jb + k]) << joints[i];
      EXPECT_EQ(a.jnt_pos[3 * ja + k], b.jnt_pos[3 * jb + k]) << joints[i];
    }
    EXPECT_EQ(a.jnt_range[2 * ja], b.jnt_range[2 * jb]) << joints[i];
    EXPECT_EQ(a.jnt_range[2 * ja + 1], b.jnt_range[2 * jb + 1]) << joints[i];
    EXPECT_EQ(a.dof_armature[a.jnt_dofadr[ja]], b.dof_armature[b.jnt_dofadr[jb]]) << joints[i];
    EXPECT_EQ(a.dof_damping[a.jnt_dofadr[ja]], b.dof_damping[b.jnt_dofadr[jb]]) << joints[i];

    // Documented change: position servo (forcerange F) -> torque motor (ctrlrange F).
    const int aa = mj_name2id(&a, mjOBJ_ACTUATOR, actuators[i]);
    const int ab = mj_name2id(&b, mjOBJ_ACTUATOR, actuators[i]);
    ASSERT_GE(aa, 0);
    ASSERT_GE(ab, 0);
    EXPECT_EQ(a.actuator_biastype[aa], mjBIAS_AFFINE);  // Menagerie: servo
    EXPECT_EQ(b.actuator_biastype[ab], mjBIAS_NONE);    // ours: torque
    EXPECT_EQ(a.actuator_forcerange[2 * aa], b.actuator_ctrlrange[2 * ab]) << actuators[i];
    EXPECT_EQ(a.actuator_forcerange[2 * aa + 1], b.actuator_ctrlrange[2 * ab + 1]) << actuators[i];
  }

  // Collision geometry of the arm is unchanged (same count of capsule/cylinder geoms per body).
  for (const char* name : {"shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link",
                           "wrist_2_link", "wrist_3_link"}) {
    EXPECT_EQ(a.body_geomnum[body(a, name)], b.body_geomnum[body(b, name)]) << name;
  }
  // Documented addition: the tool body with the TCP site.
  EXPECT_LT(body(a, "suction_tool"), 0);
  EXPECT_GE(body(b, "suction_tool"), 0);
  EXPECT_GE(mj_name2id(&b, mjOBJ_SITE, "tcp"), 0);
}

}  // namespace
