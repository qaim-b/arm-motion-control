// RRT-Connect and shortcutting in the seed-0 kitchen scene.

#include <iostream>
#include <memory>

#include <gtest/gtest.h>

#include <amc/collision/path_check.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>
#include <amc/planning/goal_set.hpp>
#include <amc/planning/rrt_connect.hpp>
#include <amc/planning/shortcut.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/simulation.hpp>

#include "kinematics_checks.hpp"

namespace amc::planning {
namespace {

class PlannerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    sim::ScenarioConfig config;
    sim_ = std::make_unique<sim::Simulation>(sim::Simulation::create(config));
    cell_ = std::make_unique<sim::CellCollisionModel>(
        sim::makeCellCollisionModel(sim_->model(), sim_->scenario()));
  }
  static void TearDownTestSuite() {
    cell_.reset();
    sim_.reset();
  }
  static const collision::CollisionChecker& checker() { return cell_->checker; }

  // A configuration over the middle of the upper shelf, tool down (a place-like goal).
  static JointVector overTheShelf() {
    const UrAnalyticIk ik(checker().robot());
    Pose target = sim_->scenario().cell.shelves.back().top;
    target.translation().z() += 0.30;
    target.linear() = Eigen::AngleAxisd(kPi, Vector3::UnitX()).toRotationMatrix();
    const std::array<Pose, 1> poses{target};
    const auto goals = goalSet(checker(), ik, poses, sim::homeConfiguration());
    EXPECT_FALSE(goals.empty());
    return goals.front().q;
  }

  // Generous time limit: unit tests run in Debug and under sanitizers. The result does not
  // depend on the time limit unless it is hit.
  static RrtConnectOptions options(std::uint64_t seed) {
    RrtConnectOptions o;
    o.seed = seed;
    o.time_limit = 120.0;
    return o;
  }

  static void expectDenseFree(const collision::CollisionChecker& c,
                              const std::vector<JointVector>& path) {
    const collision::PathCheckResult r = collision::checkPath(c, path);
    EXPECT_TRUE(r.collision_free) << "first collision at s = " << r.first_collision_s;
  }

  static std::unique_ptr<sim::Simulation> sim_;
  static std::unique_ptr<sim::CellCollisionModel> cell_;
};
std::unique_ptr<sim::Simulation> PlannerTest::sim_;
std::unique_ptr<sim::CellCollisionModel> PlannerTest::cell_;

TEST_F(PlannerTest, RejectsInvalidStartAndGoals) {
  JointVector into_counter = sim::homeConfiguration();
  into_counter[1] = 0.6;  // upper arm swung down into the counter
  ASSERT_FALSE(checker().isCollisionFree(into_counter));
  const std::array<JointVector, 1> home{sim::homeConfiguration()};
  EXPECT_EQ(planRrtConnect(checker(), into_counter, home, options(1)).status,
            PlanStatus::kInvalidStart);
  const std::array<JointVector, 1> bad{into_counter};
  EXPECT_EQ(planRrtConnect(checker(), sim::homeConfiguration(), bad, options(1)).status,
            PlanStatus::kNoValidGoal);
}

TEST_F(PlannerTest, TreesFindAPathWhoseEveryEdgeIsCollisionFree) {
  RrtConnectOptions o = options(3);
  o.try_direct_first = false;  // force tree growth
  const std::array<JointVector, 1> goal{overTheShelf()};
  const PlanResult r = planRrtConnect(checker(), sim::homeConfiguration(), goal, o);
  ASSERT_TRUE(r.success()) << toString(r.status);
  EXPECT_FALSE(r.direct);
  EXPECT_EQ(r.goal_index, 0);
  EXPECT_EQ(r.path.front(), sim::homeConfiguration());
  EXPECT_EQ(r.path.back(), goal[0]);
  for (std::size_t i = 1; i < r.path.size(); ++i) {
    EXPECT_LE((r.path[i] - r.path[i - 1]).norm(), o.step + 1e-12);
    EXPECT_TRUE(collision::isEdgeCollisionFree(checker(), r.path[i - 1], r.path[i], o.margin));
  }
  expectDenseFree(checker(), r.path);
  std::cout << r.path.size() << " waypoints, " << r.tree_nodes << " nodes, " << r.iterations
            << " iterations, " << r.planning_time * 1e3 << " ms\n";
  EXPECT_TRUE(r.tree.empty());  // not asked for

  // record_tree: the same run (same seed), with every tree edge (one per non-root node).
  o.record_tree = true;
  const PlanResult traced = planRrtConnect(checker(), sim::homeConfiguration(), goal, o);
  ASSERT_TRUE(traced.success());
  EXPECT_EQ(traced.path, r.path);
  EXPECT_EQ(static_cast<int>(traced.tree.size()), traced.tree_nodes - 2);  // two roots
  bool start_tree = false;
  bool goal_tree = false;
  for (const TreeEdge& e : traced.tree) {
    start_tree = start_tree || e.tree == 0;
    goal_tree = goal_tree || e.tree == 1;
    EXPECT_LE((e.child - e.parent).norm(), o.step + 1e-12);
  }
  EXPECT_TRUE(start_tree && goal_tree);
}

TEST_F(PlannerTest, SameSeedSamePathDifferentSeedDifferentPath) {
  RrtConnectOptions o = options(5);
  o.try_direct_first = false;
  const std::array<JointVector, 1> goal{overTheShelf()};
  const PlanResult a = planRrtConnect(checker(), sim::homeConfiguration(), goal, o);
  const PlanResult b = planRrtConnect(checker(), sim::homeConfiguration(), goal, o);
  o.seed = 6;
  const PlanResult c = planRrtConnect(checker(), sim::homeConfiguration(), goal, o);
  ASSERT_TRUE(a.success() && b.success() && c.success());
  ASSERT_EQ(a.path.size(), b.path.size());
  for (std::size_t i = 0; i < a.path.size(); ++i)
    EXPECT_EQ(a.path[i], b.path[i]);
  EXPECT_EQ(a.iterations, b.iterations);
  bool differs = a.path.size() != c.path.size();
  for (std::size_t i = 0; !differs && i < a.path.size(); ++i)
    differs = a.path[i] != c.path[i];
  EXPECT_TRUE(differs);
}

TEST_F(PlannerTest, PlansToTheNearestDirectlyReachableGoalOfASet) {
  const JointVector home = sim::homeConfiguration();
  JointVector near = home;
  near[0] += 0.2;
  JointVector far = home;
  far[0] += 0.8;
  JointVector blocked = home;
  blocked[1] = 0.6;  // invalid: ignored
  const std::array<JointVector, 3> goals{far, blocked, near};
  const PlanResult r = planRrtConnect(checker(), home, goals, options(7));
  ASSERT_TRUE(r.success());
  EXPECT_TRUE(r.direct);
  EXPECT_EQ(r.goal_index, 2);
}

TEST_F(PlannerTest, ShortcuttingShortensAndKeepsThePathFree) {
  RrtConnectOptions o = options(9);
  o.try_direct_first = false;
  o.step = 0.2;  // a long, jagged path
  const std::array<JointVector, 1> goal{overTheShelf()};
  const PlanResult r = planRrtConnect(checker(), sim::homeConfiguration(), goal, o);
  ASSERT_TRUE(r.success());
  ShortcutOptions s;
  s.seed = 1;
  ShortcutStats stats;
  const std::vector<JointVector> smooth = shortcutPath(checker(), r.path, s, &stats);
  EXPECT_EQ(smooth.front(), r.path.front());
  EXPECT_EQ(smooth.back(), r.path.back());
  EXPECT_LE(stats.length_after, stats.length_before);
  EXPECT_NEAR(stats.length_after, pathLength(smooth), 1e-9);
  EXPECT_GT(stats.accepted_full + stats.accepted_partial, 0);
  expectDenseFree(checker(), smooth);
  std::cout << "length " << stats.length_before << " -> " << stats.length_after << " rad, "
            << r.path.size() << " -> " << smooth.size() << " waypoints, " << stats.accepted_full
            << " full + " << stats.accepted_partial << " partial\n";
  // Deterministic for a seed.
  const std::vector<JointVector> again = shortcutPath(checker(), r.path, s);
  ASSERT_EQ(again.size(), smooth.size());
  for (std::size_t i = 0; i < again.size(); ++i)
    EXPECT_EQ(again[i], smooth[i]);
}

}  // namespace
}  // namespace amc::planning
