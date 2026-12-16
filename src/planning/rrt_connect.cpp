#include <algorithm>
#include <chrono>
#include <limits>
#include <numeric>
#include <utility>

#include <amc/collision/path_check.hpp>
#include <amc/planning/random.hpp>
#include <amc/planning/rrt_connect.hpp>

namespace amc::planning {
namespace {

using Clock = std::chrono::steady_clock;

struct Tree {
  std::vector<JointVector> q;
  std::vector<int> parent;  // -1 for roots
  std::vector<int> root;    // goal index of the node's root (start tree: -1)

  int add(const JointVector& node, int parent_index, int root_index) {
    q.push_back(node);
    parent.push_back(parent_index);
    root.push_back(root_index);
    return static_cast<int>(q.size()) - 1;
  }
  [[nodiscard]] int nearest(const JointVector& target) const {
    int best = 0;
    double best_d = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < q.size(); ++i) {
      const double d = (q[i] - target).squaredNorm();
      if (d < best_d) {
        best_d = d;
        best = static_cast<int>(i);
      }
    }
    return best;
  }
};

enum class Extend : std::uint8_t { kTrapped, kAdvanced, kReached };

struct Planner {
  const collision::CollisionChecker& checker;
  const RrtConnectOptions& options;

  // One step from the nearest node towards target. Returns the new node's index in `index`.
  Extend extend(Tree& tree, const JointVector& target, int& index) const {
    const int near = tree.nearest(target);
    const JointVector& from = tree.q[static_cast<std::size_t>(near)];
    const JointVector d = target - from;
    const double len = d.norm();
    const bool reaches = len <= options.step;
    const JointVector to = reaches ? target : JointVector(from + (options.step / len) * d);
    if (len == 0.0) {
      index = near;
      return Extend::kReached;
    }
    if (!collision::isEdgeCollisionFree(checker, from, to, options.margin, false)) {
      return Extend::kTrapped;
    }
    index = tree.add(to, near, tree.root[static_cast<std::size_t>(near)]);
    return reaches ? Extend::kReached : Extend::kAdvanced;
  }

  Extend connect(Tree& tree, const JointVector& target, int& index) const {
    Extend status = Extend::kAdvanced;
    while (status == Extend::kAdvanced)
      status = extend(tree, target, index);
    return status;
  }
};

void recordTree(const Tree& tree, int id, std::vector<TreeEdge>& out) {
  for (std::size_t i = 0; i < tree.q.size(); ++i) {
    const int parent = tree.parent[i];
    if (parent >= 0) out.push_back({id, tree.q[static_cast<std::size_t>(parent)], tree.q[i]});
  }
}

std::vector<JointVector> branch(const Tree& tree, int node) {
  std::vector<JointVector> out;
  for (int i = node; i >= 0; i = tree.parent[static_cast<std::size_t>(i)])
    out.push_back(tree.q[static_cast<std::size_t>(i)]);
  return out;  // node ... root
}

}  // namespace

const char* toString(PlanStatus status) noexcept {
  switch (status) {
    case PlanStatus::kSuccess:
      return "success";
    case PlanStatus::kInvalidStart:
      return "invalid start";
    case PlanStatus::kNoValidGoal:
      return "no valid goal";
    case PlanStatus::kTimeout:
      return "timeout";
    case PlanStatus::kIterationLimit:
      return "iteration limit";
  }
  return "?";
}

double pathLength(std::span<const JointVector> path) noexcept {
  double length = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i)
    length += (path[i] - path[i - 1]).norm();
  return length;
}

PlanResult planRrtConnect(const collision::CollisionChecker& checker, const JointVector& start,
                          std::span<const JointVector> goals, const RrtConnectOptions& options) {
  const auto t0 = Clock::now();
  const auto elapsed = [&] { return std::chrono::duration<double>(Clock::now() - t0).count(); };
  PlanResult result;
  const RobotModel& robot = checker.robot();
  const JointVector lo = robot.lowerLimits();
  const JointVector hi = robot.upperLimits();
  const auto finish = [&](PlanStatus status) {
    result.status = status;
    result.planning_time = elapsed();
    return result;
  };

  if (!robot.withinLimits(start) || !checker.isCollisionFree(start, options.margin)) {
    return finish(PlanStatus::kInvalidStart);
  }
  std::vector<int> valid;
  for (std::size_t g = 0; g < goals.size(); ++g) {
    if (robot.withinLimits(goals[g]) && checker.isCollisionFree(goals[g], options.margin)) {
      valid.push_back(static_cast<int>(g));
    }
  }
  if (valid.empty()) return finish(PlanStatus::kNoValidGoal);
  std::stable_sort(valid.begin(), valid.end(), [&](int a, int b) {
    return (goals[static_cast<std::size_t>(a)] - start).squaredNorm() <
           (goals[static_cast<std::size_t>(b)] - start).squaredNorm();
  });

  if (options.try_direct_first) {
    for (int g : valid) {
      const JointVector& goal = goals[static_cast<std::size_t>(g)];
      if (collision::isEdgeCollisionFree(checker, start, goal, options.margin, false)) {
        result.path = {start, goal};
        result.goal_index = g;
        result.direct = true;
        result.tree_nodes = 2;
        return finish(PlanStatus::kSuccess);
      }
      if (elapsed() > options.time_limit) return finish(PlanStatus::kTimeout);
    }
  }

  Tree start_tree;
  Tree goal_tree;
  start_tree.add(start, -1, -1);
  for (int g : valid)
    goal_tree.add(goals[static_cast<std::size_t>(g)], -1, g);

  Random rng(options.seed);
  const Planner planner{checker, options};
  Tree* a = &start_tree;
  Tree* b = &goal_tree;
  const auto finish_trees = [&](PlanStatus status) {
    result.tree_nodes = static_cast<int>(start_tree.q.size() + goal_tree.q.size());
    if (options.record_tree) {
      recordTree(start_tree, 0, result.tree);
      recordTree(goal_tree, 1, result.tree);
    }
    return finish(status);
  };
  for (int iter = 0; iter < options.max_iterations; ++iter) {
    result.iterations = iter + 1;
    if (elapsed() > options.time_limit) return finish_trees(PlanStatus::kTimeout);
    const JointVector q_rand = rng.uniform(lo, hi);
    int new_a = -1;
    if (planner.extend(*a, q_rand, new_a) != Extend::kTrapped) {
      int new_b = -1;
      if (planner.connect(*b, a->q[static_cast<std::size_t>(new_a)], new_b) == Extend::kReached) {
        const int s_node = a == &start_tree ? new_a : new_b;
        const int g_node = a == &start_tree ? new_b : new_a;
        std::vector<JointVector> head = branch(start_tree, s_node);
        std::reverse(head.begin(), head.end());
        const std::vector<JointVector> tail = branch(goal_tree, g_node);
        // The connection node appears in both trees (same configuration): skip the copy.
        head.insert(head.end(), tail.begin() + 1, tail.end());
        result.path = std::move(head);
        result.goal_index = goal_tree.root[static_cast<std::size_t>(g_node)];
        return finish_trees(PlanStatus::kSuccess);
      }
    }
    std::swap(a, b);
  }
  return finish_trees(PlanStatus::kIterationLimit);
}

}  // namespace amc::planning
