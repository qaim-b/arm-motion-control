// The fitted capsules (scripts/fit_link_capsules.py) really enclose the UR5e meshes.

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>

#include <gtest/gtest.h>

#include <amc/collision/robot_geometry.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/model/robot_model.hpp>

#include "mujoco_reference.hpp"

namespace amc::collision {
namespace {

Pose poseFromPosQuat(const mjtNum* pos, const mjtNum* quat) {
  Pose T = Pose::Identity();
  T.translation() = Vector3(pos[0], pos[1], pos[2]);
  T.linear() =
      Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized().toRotationMatrix();
  return T;
}

double distanceOutside(const LinkCapsule& c, const Vector3& p) {
  const Vector3 ab = c.b - c.a;
  const double l2 = ab.squaredNorm();
  const double t = l2 > 0 ? std::clamp((p - c.a).dot(ab) / l2, 0.0, 1.0) : 0.0;
  return (p - (c.a + t * ab)).norm() - c.radius;
}

TEST(RobotGeometry, Ur5eCapsulesCoverEveryBody) {
  const RobotGeometry g = ur5eCapsules();
  EXPECT_EQ(g.capsules.size(), 12U);
  std::map<RobotBody, int> count;
  for (const LinkCapsule& c : g.capsules) {
    ++count[c.body];
    EXPECT_GT(c.radius, 0.02) << c.name;
    EXPECT_LT(c.radius, 0.1) << c.name;
  }
  for (int b = 0; b < kNumRobotBodies; ++b) {
    if (static_cast<RobotBody>(b) == RobotBody::kHeldBox) continue;
    EXPECT_GE(count[static_cast<RobotBody>(b)], 1) << toString(static_cast<RobotBody>(b));
  }
}

// Every triangle of every visual mesh lies inside one capsule of its body (so the whole
// triangle is covered, capsules being convex). The tool's cylinders are checked on their rims.
TEST(RobotGeometry, EveryMeshTriangleIsInsideOneCapsuleOfItsBody) {
  const testing::MujocoReference cell(testing::cellXmlPath());
  const mjModel& m = cell.model();
  const RobotModel robot = RobotModel::fromMujoco(m);
  const RobotGeometry g = ur5eCapsules();

  const std::map<std::string, RobotBody> body_of{{"base", RobotBody::kBase},
                                                 {"shoulder_link", RobotBody::kShoulder},
                                                 {"upper_arm_link", RobotBody::kUpperArm},
                                                 {"forearm_link", RobotBody::kForearm},
                                                 {"wrist_1_link", RobotBody::kWrist1},
                                                 {"wrist_2_link", RobotBody::kWrist2},
                                                 {"wrist_3_link", RobotBody::kWrist3},
                                                 {"suction_tool", RobotBody::kTool}};

  long triangles = 0;
  double worst = -1.0;  // max over triangles of (min over capsules of max vertex excess)
  for (const auto& [name, body] : body_of) {
    const int b = mj_name2id(&m, mjOBJ_BODY, name.c_str());
    ASSERT_GE(b, 0) << name;
    std::vector<const LinkCapsule*> caps;
    for (const LinkCapsule& c : g.capsules)
      if (c.body == body) caps.push_back(&c);
    ASSERT_FALSE(caps.empty());
    // The tool is expressed in its parent's (wrist_3_link) frame.
    const Pose frame_T_body = body == RobotBody::kTool
                                  ? poseFromPosQuat(m.body_pos + 3 * b, m.body_quat + 4 * b)
                                  : Pose::Identity();
    for (int geom = 0; geom < static_cast<int>(m.ngeom); ++geom) {
      if (m.geom_bodyid[geom] != b) continue;
      const Pose T = frame_T_body * poseFromPosQuat(m.geom_pos + 3 * geom, m.geom_quat + 4 * geom);
      std::vector<std::array<Vector3, 3>> tris;
      if (m.geom_type[geom] == mjGEOM_MESH) {
        const int mesh = m.geom_dataid[geom];
        const int vadr = m.mesh_vertadr[mesh];
        for (int f = 0; f < m.mesh_facenum[mesh]; ++f) {
          std::array<Vector3, 3> tri;
          for (int k = 0; k < 3; ++k) {
            const int v = vadr + m.mesh_face[3 * (m.mesh_faceadr[mesh] + f) + k];
            // mesh_vert is float in MuJoCo; widen explicitly.
            const float* p = m.mesh_vert + 3 * v;
            tri[static_cast<std::size_t>(k)] =
                T * Vector3(static_cast<double>(p[0]), static_cast<double>(p[1]),
                            static_cast<double>(p[2]));
          }
          tris.push_back(tri);
        }
      } else if (m.geom_type[geom] == mjGEOM_CYLINDER && body == RobotBody::kTool) {
        const double r = m.geom_size[3 * geom];
        const double h = m.geom_size[3 * geom + 1];
        for (int i = 0; i < 360; ++i) {
          const double a = kTwoPi * i / 360.0;
          const Vector3 rim(r * std::cos(a), r * std::sin(a), 0);
          tris.push_back(
              {T * (rim + Vector3(0, 0, h)), T * (rim - Vector3(0, 0, h)), T * Vector3(0, 0, h)});
        }
      } else {
        continue;  // Menagerie's own collision capsules (group 3) are not used
      }
      for (const auto& tri : tris) {
        double best = 1e9;
        for (const LinkCapsule* c : caps) {
          double excess = -1e9;
          for (const Vector3& p : tri)
            excess = std::max(excess, distanceOutside(*c, p));
          best = std::min(best, excess);
        }
        worst = std::max(worst, best);
        ++triangles;
      }
    }
  }
  std::cout << triangles << " triangles, worst excess " << worst * 1e3 << " mm\n";
  EXPECT_GT(triangles, 100000);
  EXPECT_LE(worst, 0.0);
}

}  // namespace
}  // namespace amc::collision
