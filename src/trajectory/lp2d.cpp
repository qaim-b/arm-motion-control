#include <algorithm>
#include <cmath>
#include <limits>

#include <amc/trajectory/lp2d.hpp>

namespace amc::trajectory {
namespace {

constexpr double kDegenerateNorm = 1e-14;  // |a| below this: the row does not constrain y
constexpr double kParallel = 1e-12;        // |sin(angle)| below this: lines are parallel

// Row i of the combined list: 0..3 are the box, the rest are the caller's constraints.
// Returns false for a degenerate row (a ~ 0), whose feasibility is checked separately.
bool row(std::span<const HalfPlane> constraints, const Eigen::Vector2d& lo,
         const Eigen::Vector2d& hi, std::size_t i, Eigen::Vector2d& a, double& b) noexcept {
  switch (i) {
    case 0:
      a = {-1.0, 0.0};
      b = -lo.x();
      return true;
    case 1:
      a = {1.0, 0.0};
      b = hi.x();
      return true;
    case 2:
      a = {0.0, -1.0};
      b = -lo.y();
      return true;
    case 3:
      a = {0.0, 1.0};
      b = hi.y();
      return true;
    default:
      break;
  }
  const HalfPlane& h = constraints[i - 4];
  const double n = h.a.norm();
  if (n < kDegenerateNorm) return false;
  a = h.a / n;
  b = h.b / n;
  return true;
}

}  // namespace

Lp2dResult solveLp2d(const Eigen::Vector2d& c, std::span<const HalfPlane> constraints,
                     const Eigen::Vector2d& lo, const Eigen::Vector2d& hi,
                     double feasibility_tolerance) noexcept {
  Lp2dResult result;
  const double tol = feasibility_tolerance;
  if (!(lo.x() <= hi.x()) || !(lo.y() <= hi.y())) return result;

  // A row with a ~ 0 reads 0 <= b: either always true or never.
  for (const HalfPlane& h : constraints) {
    if (h.a.norm() < kDegenerateNorm && h.b < -tol) return result;
  }

  // Optimum over the box alone: the corner the objective points to.
  Eigen::Vector2d y(c.x() >= 0.0 ? hi.x() : lo.x(), c.y() >= 0.0 ? hi.y() : lo.y());

  const std::size_t total = 4 + constraints.size();
  Eigen::Vector2d a;
  Eigen::Vector2d aj;
  double b = 0.0;
  double bj = 0.0;
  for (std::size_t i = 4; i < total; ++i) {
    if (!row(constraints, lo, hi, i, a, b)) continue;
    if (a.dot(y) <= b + tol) continue;  // still optimal

    // The new optimum lies on the line a . y = b: y = p0 + t d, d a unit direction along it.
    const Eigen::Vector2d d(-a.y(), a.x());
    const Eigen::Vector2d p0 = b * a;
    double t_lo = -std::numeric_limits<double>::infinity();
    double t_hi = std::numeric_limits<double>::infinity();
    for (std::size_t j = 0; j < i; ++j) {
      if (!row(constraints, lo, hi, j, aj, bj)) continue;
      const double den = aj.dot(d);
      const double num = bj - aj.dot(p0);
      if (std::abs(den) < kParallel) {
        if (num < -tol) return result;  // parallel and on the wrong side: infeasible
        continue;
      }
      const double t = num / den;
      if (den > 0.0) {
        t_hi = std::min(t_hi, t);
      } else {
        t_lo = std::max(t_lo, t);
      }
    }
    if (t_lo > t_hi + tol) return result;  // empty interval: infeasible
    double t = 0.0;
    if (t_lo > t_hi) {
      t = 0.5 * (t_lo + t_hi);  // empty only by round-off: take the (near-)vertex
    } else {
      const double cd = c.dot(d);
      if (cd > 0.0) {
        t = t_hi;
      } else if (cd < 0.0) {
        t = t_lo;
      } else {
        t = std::clamp(d.dot(y - p0), t_lo, t_hi);  // objective flat along the line
      }
    }
    y = p0 + t * d;
  }

  result.feasible = true;
  result.y = y;
  result.objective = c.dot(y);
  return result;
}

}  // namespace amc::trajectory
