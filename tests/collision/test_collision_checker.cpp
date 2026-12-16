// Robot collision checker in the seed-0 cell: broad phase, ACM, grasped box, displacement bound.

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>

#include <gtest/gtest.h>

#include <amc/collision/collision_checker.hpp>
#include <amc/collision/distance.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

#include "kinematics_checks.hpp"

namespace amc::collision {
namespace {

class CellCheckerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    sim::ScenarioConfig config;
    config.seed = 0;
    sim_ = std::make_unique<sim::Simulation>(sim::Simulation::create(config));
  }
  static void TearDownTestSuite() { sim_.reset(); }
  static sim::CellCollisionModel cell() {
    return sim::makeCellCollisionModel(sim_->model(), sim_->scenario());
  }
  static std::unique_ptr<sim::Simulation> sim_;
};
std::unique_ptr<sim::Simulation> CellCheckerTest::sim_;

TEST_F(CellCheckerTest, CellHasStaticObstaclesAndEveryItem) {
  const auto c = cell();
  const auto& items = sim_->scenario().boxes;
  EXPECT_EQ(c.box_ids.size(), 8U);
  for (const char* name : {"floor", "counter_top", "wall_back", "shelf_board_low",
                           "shelf_board_mid", "shelf_top", "shelf_side_0", "shelf_back"}) {
    EXPECT_GE(c.checker.findObstacle(name), 0) << name;
  }
  for (std::size_t i = 0; i < items.size(); ++i) {
    EXPECT_EQ(c.checker.findObstacle(items[i].name), c.box_ids[i]) << items[i].name;
  }
  EXPECT_EQ(c.checker.numParts(), 12);
}

// The cell's checker works in the operating range: one turn per joint around home, except
// wrist 2 (around 0); the elbow keeps its +-pi hardware range. Limits can only be narrowed.
TEST_F(CellCheckerTest, CheckerUsesTheOneTurnOperatingRange) {
  const auto c = cell();
  const RobotModel& robot = c.checker.robot();
  const JointVector home = sim::homeConfiguration();
  for (int j = 0; j < kNumJoints; ++j) {
    EXPECT_NEAR(robot.upperLimits()[j] - robot.lowerLimits()[j], kTwoPi, 1e-3) << j;
    if (j != 2 && j != 4) {
      EXPECT_NEAR(robot.lowerLimits()[j], home[j] - kPi, 1e-12) << j;
    }
  }
  EXPECT_NEAR(robot.lowerLimits()[2], -kPi, 1e-3);
  EXPECT_NEAR(robot.lowerLimits()[4], -kPi, 1e-12);
  EXPECT_TRUE(robot.withinLimits(home));
  RobotModel copy = robot;
  EXPECT_THROW(
      copy.setPositionLimits(robot.lowerLimits() - JointVector::Constant(0.1), robot.upperLimits()),
      std::invalid_argument);
  EXPECT_THROW(copy.setPositionLimits(robot.upperLimits(), robot.lowerLimits()),
               std::invalid_argument);
}

// Home must be free with at least the planner's 1 cm margin (its tightest pair is the two wrist
// links, about 1.5 cm apart).
TEST_F(CellCheckerTest, HomeIsCollisionFreeWithClearance) {
  const auto c = cell();
  const ClearanceReport r = c.checker.clearance(sim::homeConfiguration());
  std::cout << "home clearance " << r.distance << " m (" << toString(r.body) << " vs "
            << (r.self ? std::string(toString(r.other_body)) : c.checker.obstacle(r.obstacle).name)
            << ")\n";
  EXPECT_GT(r.distance, 0.01);
  EXPECT_TRUE(c.checker.isCollisionFree(sim::homeConfiguration(), 0.01));
}

// The boolean query (AABB broad phase + early-exit narrow phase) must agree with the full
// distance computation.
TEST_F(CellCheckerTest, BooleanQueryAgreesWithFullClearance) {
  const auto c = cell();
  testing::ConfigSampler sampler(c.checker.robot(), 31);
  int free = 0;
  int colliding = 0;
  for (int n = 0; n < 3000; ++n) {
    const JointVector q = sampler.sample();
    const double d = c.checker.clearance(q).distance;
    for (double margin : {0.0, 0.01}) {
      if (std::abs(d - margin) < 1e-9) continue;
      ASSERT_EQ(c.checker.isCollisionFree(q, margin), d > margin) << "q " << q.transpose();
    }
    (d > 0 ? free : colliding)++;
  }
  std::cout << free << " free, " << colliding << " colliding\n";
  EXPECT_GT(free, 300);
  EXPECT_GT(colliding, 300);
}

TEST_F(CellCheckerTest, ToolPushedIntoTheTopBoxCollidesUnlessAllowed) {
  auto c = cell();
  const auto& boxes = sim_->scenario().boxes;
  std::size_t top = 0;
  for (std::size_t i = 0; i < boxes.size(); ++i)
    if (boxes[i].topCenter().z() > boxes[top].topCenter().z()) top = i;
  const UrAnalyticIk ik(c.checker.robot());
  const IkSolutions sols = ik.solve(boxes[top].topDownGrasp(-0.05));
  bool tested = false;
  for (const IkSolution& s : sols) {
    if (!s.within_limits) continue;
    const ClearanceReport r = c.checker.clearance(s.q);
    if (r.self || r.obstacle != c.box_ids[top]) continue;  // another branch hits something else
    EXPECT_FALSE(c.checker.isCollisionFree(s.q));
    EXPECT_EQ(r.body, RobotBody::kTool);
    c.checker.setAllowed(RobotBody::kTool, c.box_ids[top], true);
    EXPECT_TRUE(c.checker.isCollisionFree(s.q, 0.005)) << "branch " << toString(s.branch);
    c.checker.setAllowed(RobotBody::kTool, c.box_ids[top], false);
    tested = true;
    break;
  }
  EXPECT_TRUE(tested);
}

TEST_F(CellCheckerTest, SelfCollisionIsDetectedAndCanBeAllowed) {
  auto c = cell();
  testing::ConfigSampler sampler(c.checker.robot(), 32);
  for (int n = 0; n < 20000; ++n) {
    const JointVector q = sampler.sample();
    const ClearanceReport r = c.checker.clearance(q);
    if (!r.self || r.distance > -0.01) continue;
    EXPECT_FALSE(c.checker.isCollisionFree(q));
    c.checker.setAllowed(r.body, r.other_body, true);
    const ClearanceReport after = c.checker.clearance(q);
    EXPECT_FALSE(after.self && ((after.body == r.body && after.other_body == r.other_body) ||
                                (after.body == r.other_body && after.other_body == r.body)));
    return;
  }
  FAIL() << "no self-colliding configuration found";
}

// ACM justification (M2 note), part 1: the pairs allowed for being "never in contact".
// Wrist 1 is fixed in the frame of link 3; wrist 3 and the tool move relative to it through
// joints 5 and 6 only, so their distance is a 2*pi-periodic function of (q5, q6). Sample it on a
// grid of step h. Every (q5, q6) lies within h/2 of a grid point in each coordinate, and moving
// q5 (q6) by t moves no point of these parts more than R_4 t (R_5 t) (displacement bound), so
//   min over all (q5, q6) >= min over the grid - (R_4 + R_5) h / 2.
TEST_F(CellCheckerTest, WristOneNeverTouchesWristThreeOrTheTool) {
  const auto c = cell();
  const DisplacementBound& bound = c.checker.displacementBound();
  constexpr int kGrid = 720;  // h = 0.5 deg
  const double h = kTwoPi / kGrid;
  const double slack = (bound.radius[4] + bound.radius[5]) * h / 2.0;
  constexpr std::array<RobotBody, 2> kOthers{RobotBody::kWrist3, RobotBody::kTool};
  std::array<double, 2> grid_min{1e9, 1e9};
  FkResult fk;
  JointVector q = sim::homeConfiguration();
  for (int i = 0; i < kGrid; ++i) {
    for (int k = 0; k < kGrid; ++k) {
      q[4] = -kPi + i * h;
      q[5] = -kPi + k * h;
      forwardKinematics(c.checker.robot(), q, fk);
      for (int a = 0; a < c.checker.numParts(); ++a) {
        if (c.checker.partBody(a) != RobotBody::kWrist1) continue;
        for (int b = 0; b < c.checker.numParts(); ++b) {
          for (std::size_t o = 0; o < kOthers.size(); ++o) {
            if (c.checker.partBody(b) != kOthers[o]) continue;
            grid_min[o] =
                std::min(grid_min[o],
                         distance(c.checker.partShape(fk, a), c.checker.partShape(fk, b)).distance);
          }
        }
      }
    }
  }
  for (std::size_t o = 0; o < kOthers.size(); ++o) {
    EXPECT_TRUE(c.checker.isAllowed(RobotBody::kWrist1, kOthers[o]));
    std::cout << "wrist_1 - " << toString(kOthers[o]) << ": grid minimum " << grid_min[o]
              << " m, proven minimum >= " << grid_min[o] - slack << " m\n";
    EXPECT_GT(grid_min[o] - slack, 0.0);
  }
}

// ACM justification, part 2: wrist 2 - tool is allowed because its distance never changes.
TEST_F(CellCheckerTest, WristTwoToToolDistanceIsConstant) {
  const auto c = cell();
  EXPECT_TRUE(c.checker.isAllowed(RobotBody::kWrist2, RobotBody::kTool));
  testing::ConfigSampler sampler(c.checker.robot(), 35);
  double lo = 1e9;
  double hi = -1e9;
  FkResult fk;
  for (int n = 0; n < 2000; ++n) {
    forwardKinematics(c.checker.robot(), sampler.sample(), fk);
    for (int a = 0; a < c.checker.numParts(); ++a) {
      if (c.checker.partBody(a) != RobotBody::kWrist2) continue;
      for (int b = 0; b < c.checker.numParts(); ++b) {
        if (c.checker.partBody(b) != RobotBody::kTool) continue;
        const double d = distance(c.checker.partShape(fk, a), c.checker.partShape(fk, b)).distance;
        lo = std::min(lo, d);
        hi = std::max(hi, d);
      }
    }
  }
  EXPECT_LT(hi - lo, 1e-9);
}

// ACM justification, part 3: no other pair of bodies is in contact most of the time (so no
// other pair is a fitting artefact that would need allowing).
TEST_F(CellCheckerTest, NoNonAdjacentBodyPairIsAlmostAlwaysInContact) {
  const auto c = cell();
  testing::ConfigSampler sampler(c.checker.robot(), 33);
  constexpr int kSamples = 5000;
  std::array<std::array<int, kNumRobotBodies>, kNumRobotBodies> hits{};
  FkResult fk;
  for (int n = 0; n < kSamples; ++n) {
    forwardKinematics(c.checker.robot(), sampler.sample(), fk);
    std::array<std::array<bool, kNumRobotBodies>, kNumRobotBodies> hit{};
    for (int i = 0; i < c.checker.numParts(); ++i) {
      for (int j = i + 1; j < c.checker.numParts(); ++j) {
        const RobotBody a = c.checker.partBody(i);
        const RobotBody b = c.checker.partBody(j);
        if (a == b || c.checker.isAllowed(a, b)) continue;
        if (distance(c.checker.partShape(fk, i), c.checker.partShape(fk, j)).distance <= 0) {
          hit[static_cast<std::size_t>(index(a))][static_cast<std::size_t>(index(b))] = true;
        }
      }
    }
    for (std::size_t a = 0; a < hit.size(); ++a)
      for (std::size_t b = 0; b < hit.size(); ++b)
        if (hit[a][b]) ++hits[a][b];
  }
  for (std::size_t a = 0; a < hits.size(); ++a) {
    for (std::size_t b = 0; b < hits.size(); ++b) {
      if (hits[a][b] == 0) continue;
      const double rate = static_cast<double>(hits[a][b]) / kSamples;
      std::cout << toString(static_cast<RobotBody>(a)) << " - "
                << toString(static_cast<RobotBody>(b)) << ": " << rate * 100 << "%\n";
      EXPECT_LT(rate, 0.5);
    }
  }
}

// |p(q + dq) - p(q)| <= sum_i R_i |dq_i| for points on every part, with and without a held box.
TEST_F(CellCheckerTest, DisplacementBoundHoldsForSampledPoints) {
  auto c = cell();
  for (int with_box = 0; with_box < 2; ++with_box) {
    if (with_box == 1) {
      Pose tool_T_box = Pose::Identity();
      tool_T_box.translation() = Vector3(0, 0, 0.175);
      c.checker.attachBox(tool_T_box, Vector3(0.175, 0.175, 0.175));
    }
    const DisplacementBound& bound = c.checker.displacementBound();
    std::cout << "R = " << bound.radius.transpose() << (with_box ? " (with box)\n" : "\n");
    testing::ConfigSampler sampler(c.checker.robot(), 34 + static_cast<std::uint64_t>(with_box));
    double worst_ratio = 0.0;
    FkResult fa;
    FkResult fb;
    for (int n = 0; n < 2000; ++n) {
      const JointVector q = sampler.sample();
      const double scale = std::array<double, 3>{0.01, 0.1, 0.5}[static_cast<std::size_t>(n % 3)];
      JointVector dq;
      for (int j = 0; j < kNumJoints; ++j)
        dq[j] = scale * (2.0 * sampler.unit() - 1.0);
      forwardKinematics(c.checker.robot(), q, fa);
      forwardKinematics(c.checker.robot(), JointVector(q + dq), fb);
      double moved = 0.0;
      for (int i = 0; i < c.checker.numParts(); ++i) {
        const Shape sa = c.checker.partShape(fa, i);
        const Shape sb = c.checker.partShape(fb, i);
        // Core vertices and points on the surface around them.
        std::vector<std::pair<Vector3, Vector3>> pts;
        if (sa.type == ShapeType::kBox) {
          for (int k = 0; k < 8; ++k) {
            const Vector3 s((k & 1) ? 1 : -1, (k & 2) ? 1 : -1, (k & 4) ? 1 : -1);
            pts.push_back(
                {sa.p0 + sa.R * s.cwiseProduct(sa.half), sb.p0 + sb.R * s.cwiseProduct(sb.half)});
          }
        } else {
          const int link = c.checker.partLink(i);
          if (link < 0) continue;
          const Matrix3 Ra = fa.link[static_cast<std::size_t>(link)].linear();
          const Matrix3 Rb = fb.link[static_cast<std::size_t>(link)].linear();
          const std::array<Vector3, 6> dirs{Vector3(1, 0, 0),  Vector3(0, 1, 0),
                                            Vector3(0, 0, 1),  Vector3(-1, 0, 0),
                                            Vector3(0, -1, 0), Vector3(0, 0, -1)};
          for (const Vector3& u : dirs) {
            pts.push_back({sa.p0 + sa.radius * Ra * u, sb.p0 + sb.radius * Rb * u});
            pts.push_back({sa.p1 + sa.radius * Ra * u, sb.p1 + sb.radius * Rb * u});
          }
        }
        for (const auto& [pa, pb] : pts)
          moved = std::max(moved, (pb - pa).norm());
      }
      const double b = bound(dq);
      ASSERT_LE(moved, b + 1e-12) << "q " << q.transpose() << " dq " << dq.transpose();
      worst_ratio = std::max(worst_ratio, moved / b);
    }
    std::cout << "largest moved / bound = " << worst_ratio << "\n";
  }
}

TEST_F(CellCheckerTest, HeldBoxIsCheckedAgainstObstaclesAndLinksButNotTheTool) {
  auto c = cell();
  const int parts = c.checker.numParts();
  const double r5 = c.checker.displacementBound().radius[5];
  Pose tool_T_box = Pose::Identity();
  tool_T_box.translation() = Vector3(0, 0, 0.1);
  c.checker.attachBox(tool_T_box, Vector3(0.1, 0.1, 0.1), c.box_ids[0]);
  EXPECT_EQ(c.checker.numParts(), parts + 1);
  EXPECT_FALSE(c.checker.obstacle(c.box_ids[0]).enabled);
  EXPECT_GT(c.checker.displacementBound().radius[5], r5);
  EXPECT_TRUE(c.checker.isAllowed(RobotBody::kTool, RobotBody::kHeldBox));
  EXPECT_FALSE(c.checker.isAllowed(RobotBody::kUpperArm, RobotBody::kHeldBox));
  EXPECT_FALSE(c.checker.isAllowed(RobotBody::kWrist3, RobotBody::kHeldBox));

  // An obstacle placed where the held box is at home: reported as held box vs that obstacle.
  const JointVector home = sim::homeConfiguration();
  ASSERT_TRUE(c.checker.isCollisionFree(home));
  const Pose box_world = toolPose(c.checker.robot(), home) * tool_T_box;
  const int probe =
      c.checker.addObstacle("probe", Shape::sphere(box_world * Vector3(0.12, 0, 0), 0.03));
  const ClearanceReport r = c.checker.clearance(home);
  EXPECT_FALSE(c.checker.isCollisionFree(home));
  EXPECT_EQ(r.obstacle, probe);
  EXPECT_EQ(r.body, RobotBody::kHeldBox);

  c.checker.detachBox();
  EXPECT_EQ(c.checker.numParts(), parts);
  EXPECT_TRUE(c.checker.isCollisionFree(home));
  EXPECT_DOUBLE_EQ(c.checker.displacementBound().radius[5], r5);
}

}  // namespace
}  // namespace amc::collision
