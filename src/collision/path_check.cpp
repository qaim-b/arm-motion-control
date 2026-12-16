#include <algorithm>
#include <cmath>

#include <amc/collision/path_check.hpp>

namespace amc::collision {
namespace {

constexpr double kMaxSteps = 1e7;

// One sample of a path check; returns false if the sample is in collision.
bool checkSample(const CollisionChecker& checker, const JointVector& q, double s,
                 const PathCheckOptions& options, PathCheckResult& result) {
  ++result.samples;
  bool ok = true;
  if (options.compute_clearance) {
    const double d = checker.clearance(q).distance;
    result.min_clearance = std::min(result.min_clearance, d);
    ok = d > options.margin;
  } else {
    ok = checker.isCollisionFree(q, options.margin);
  }
  if (!ok && result.collision_free) {
    result.collision_free = false;
    result.first_collision_s = s;
  }
  return ok;
}

bool done(const PathCheckResult& result, const PathCheckOptions& options) {
  return (!result.collision_free && !options.compute_clearance) ||
         result.samples >= options.max_samples;
}

}  // namespace

int edgeStepCount(const CollisionChecker& checker, const JointVector& a, const JointVector& b,
                  double margin) noexcept {
  const double travel = checker.displacementBound()(b - a);
  if (!(margin > 0.0)) return static_cast<int>(kMaxSteps);
  const double n = std::ceil(travel / (2.0 * margin));
  return static_cast<int>(std::clamp(n, 1.0, kMaxSteps));
}

bool isEdgeCollisionFree(const CollisionChecker& checker, const JointVector& a,
                         const JointVector& b, double margin, bool check_start) noexcept {
  if (!(margin > 0.0)) return false;  // no guarantee without a margin
  if (!checker.isCollisionFree(b, margin)) return false;
  if (check_start && !checker.isCollisionFree(a, margin)) return false;
  const int n = edgeStepCount(checker, a, b, margin);
  if (n < 2) return true;
  const JointVector d = b - a;
  const double inv_n = 1.0 / static_cast<double>(n);
  // Interior samples 1..n-1, coarse to fine: odd multiples of the largest power of two first.
  int top = 1;
  while (2 * top <= n - 1)
    top *= 2;
  for (int stride = top; stride >= 1; stride /= 2) {
    for (int k = stride; k < n; k += 2 * stride) {
      if (!checker.isCollisionFree(JointVector(a + (static_cast<double>(k) * inv_n) * d), margin)) {
        return false;
      }
    }
  }
  return true;
}

PathCheckResult checkPath(const CollisionChecker& checker, std::span<const JointVector> waypoints,
                          const PathCheckOptions& options) {
  PathCheckResult result;
  if (waypoints.empty()) return result;
  const DisplacementBound& bound = checker.displacementBound();
  for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
    const JointVector d = waypoints[i + 1] - waypoints[i];
    const double travel = bound(d);
    const double steps = std::clamp(std::ceil(travel / options.resolution), 1.0, kMaxSteps);
    const int m = static_cast<int>(steps);
    for (int k = 0; k < m; ++k) {
      const double f = static_cast<double>(k) / static_cast<double>(m);
      checkSample(checker, JointVector(waypoints[i] + f * d), static_cast<double>(i) + f, options,
                  result);
      if (done(result, options)) return result;
    }
  }
  checkSample(checker, waypoints.back(), static_cast<double>(waypoints.size() - 1), options,
              result);
  return result;
}

PathCheckResult checkPath(const CollisionChecker& checker,
                          const std::function<JointVector(double)>& q_of_s, double s0, double s1,
                          const PathCheckOptions& options) {
  PathCheckResult result;
  const DisplacementBound& bound = checker.displacementBound();
  double s = s0;
  JointVector q = q_of_s(s);
  checkSample(checker, q, s, options, result);
  if (done(result, options) || !(s1 > s0)) return result;
  const double min_ds = (s1 - s0) * 1e-12;
  double ds = (s1 - s0) / 64.0;
  while (s < s1) {
    const double s_next = std::min(s + ds, s1);
    const JointVector q_next = q_of_s(s_next);
    const double travel = bound(q_next - q);
    if (travel > options.resolution && ds > min_ds) {
      ds *= 0.5;
      continue;
    }
    if (travel > options.resolution) {
      // q(s) jumps: no sampling can certify it.
      result.collision_free = false;
      if (std::isnan(result.first_collision_s)) result.first_collision_s = s;
      return result;
    }
    checkSample(checker, q_next, s_next, options, result);
    if (done(result, options)) return result;
    s = s_next;
    q = q_next;
    if (travel < 0.5 * options.resolution) ds *= 1.5;
  }
  return result;
}

}  // namespace amc::collision
