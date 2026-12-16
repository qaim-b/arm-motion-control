#include <algorithm>
#include <chrono>

#include <amc/collision/path_check.hpp>
#include <amc/planning/random.hpp>
#include <amc/planning/rrt_connect.hpp>
#include <amc/planning/shortcut.hpp>

namespace amc::planning {
namespace {

struct ArcPoint {
  std::size_t edge = 0;  // point lies on path[edge] -> path[edge + 1]
  JointVector q;
};

class ArcLength {
 public:
  explicit ArcLength(const std::vector<JointVector>& path) : path_(path) {
    cumulative_.push_back(0.0);
    for (std::size_t i = 1; i < path.size(); ++i)
      cumulative_.push_back(cumulative_.back() + (path[i] - path[i - 1]).norm());
  }
  [[nodiscard]] double total() const { return cumulative_.back(); }
  [[nodiscard]] double at(std::size_t i) const { return cumulative_[i]; }
  [[nodiscard]] ArcPoint locate(double t) const {
    const auto it = std::upper_bound(cumulative_.begin(), cumulative_.end(), t);
    std::size_t edge =
        it == cumulative_.begin() ? 0 : static_cast<std::size_t>(it - cumulative_.begin()) - 1;
    edge = std::min(edge, path_.size() - 2);
    const double len = cumulative_[edge + 1] - cumulative_[edge];
    const double f = len > 0.0 ? std::clamp((t - cumulative_[edge]) / len, 0.0, 1.0) : 0.0;
    return {edge, JointVector(path_[edge] + f * (path_[edge + 1] - path_[edge]))};
  }

 private:
  const std::vector<JointVector>& path_;
  std::vector<double> cumulative_;
};

// path[0..u.edge], section..., path[v.edge + 1 ..]
std::vector<JointVector> splice(const std::vector<JointVector>& path, const ArcPoint& u,
                                const ArcPoint& v, const std::vector<JointVector>& section) {
  std::vector<JointVector> out(path.begin(),
                               path.begin() + static_cast<std::ptrdiff_t>(u.edge) + 1);
  out.insert(out.end(), section.begin(), section.end());
  out.insert(out.end(), path.begin() + static_cast<std::ptrdiff_t>(v.edge) + 1, path.end());
  // Drop repeated waypoints (a shortcut point can coincide with an existing waypoint).
  std::vector<JointVector> clean;
  for (const JointVector& q : out) {
    if (clean.empty() || (q - clean.back()).norm() > 1e-12) clean.push_back(q);
  }
  return clean;
}

}  // namespace

std::vector<JointVector> shortcutPath(const collision::CollisionChecker& checker,
                                      std::vector<JointVector> path, const ShortcutOptions& options,
                                      ShortcutStats* stats) {
  using Clock = std::chrono::steady_clock;
  const auto t0 = Clock::now();
  ShortcutStats local;
  local.length_before = pathLength(path);
  Random rng(options.seed);
  for (int attempt = 0; attempt < options.iterations && path.size() >= 3; ++attempt) {
    if (std::chrono::duration<double>(Clock::now() - t0).count() > options.time_limit) break;
    ++local.attempts;
    const ArcLength arc(path);
    double tu = rng.uniform(0.0, arc.total());
    double tv = rng.uniform(0.0, arc.total());
    const bool partial = rng.unit() < options.partial_probability;
    const int joint = rng.index(kNumJoints);
    if (tu > tv) std::swap(tu, tv);
    const ArcPoint u = arc.locate(tu);
    const ArcPoint v = arc.locate(tv);
    if (u.edge == v.edge) continue;  // already a straight edge
    const double old_length = tv - tu;

    if (!partial) {
      if ((v.q - u.q).norm() >= old_length - 1e-9) continue;
      if (!collision::isEdgeCollisionFree(checker, u.q, v.q, options.margin, true)) continue;
      path = splice(path, u, v, {u.q, v.q});
      ++local.accepted_full;
      continue;
    }

    // Partial shortcut on one joint: interpolate it linearly in arc length over the section.
    std::vector<JointVector> section{u.q};
    for (std::size_t k = u.edge + 1; k <= v.edge; ++k)
      section.push_back(path[k]);
    section.push_back(v.q);
    std::vector<double> s{0.0};
    for (std::size_t k = 1; k < section.size(); ++k)
      s.push_back(s.back() + (section[k] - section[k - 1]).norm());
    const double total = s.back();
    if (total <= 0.0) continue;
    for (std::size_t k = 1; k + 1 < section.size(); ++k) {
      section[k][joint] = u.q[joint] + (s[k] / total) * (v.q[joint] - u.q[joint]);
    }
    if (pathLength(section) >= old_length - 1e-9) continue;
    bool ok = true;
    for (std::size_t k = 0; k + 1 < section.size() && ok; ++k) {
      ok = collision::isEdgeCollisionFree(checker, section[k], section[k + 1], options.margin,
                                          k == 0);
    }
    if (!ok) continue;
    path = splice(path, u, v, section);
    ++local.accepted_partial;
  }
  local.length_after = pathLength(path);
  local.time = std::chrono::duration<double>(Clock::now() - t0).count();
  if (stats != nullptr) *stats = local;
  return path;
}

}  // namespace amc::planning
