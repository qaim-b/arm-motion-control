// The 2-variable LP solver against brute-force vertex enumeration: the optimum of a bounded 2-D
// LP is at a vertex of the feasible polygon, and every vertex is the intersection of two
// constraint lines, so trying every pair is an independent exact reference.

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include <Eigen/LU>
#include <gtest/gtest.h>

#include <amc/core/types.hpp>
#include <amc/trajectory/lp2d.hpp>

namespace amc::trajectory {
namespace {

struct BruteForce {
  bool feasible = false;
  double objective = -std::numeric_limits<double>::infinity();
};

BruteForce bruteForce(const Eigen::Vector2d& c, const std::vector<HalfPlane>& cons,
                      const Eigen::Vector2d& lo, const Eigen::Vector2d& hi, double tol) {
  std::vector<HalfPlane> all = cons;
  all.push_back({{-1, 0}, -lo.x()});
  all.push_back({{1, 0}, hi.x()});
  all.push_back({{0, -1}, -lo.y()});
  all.push_back({{0, 1}, hi.y()});
  BruteForce out;
  for (std::size_t i = 0; i < all.size(); ++i) {
    for (std::size_t j = i + 1; j < all.size(); ++j) {
      Eigen::Matrix2d A;
      A.row(0) = all[i].a.transpose();
      A.row(1) = all[j].a.transpose();
      if (std::abs(A.determinant()) < 1e-12) continue;
      const Eigen::Vector2d y = A.inverse() * Eigen::Vector2d(all[i].b, all[j].b);
      bool ok = true;
      for (const HalfPlane& h : all) {
        const double n = h.a.norm();
        if (n < 1e-14) {
          ok = ok && h.b >= -tol;
          continue;
        }
        ok = ok && (h.a.dot(y) - h.b) / n <= tol;
      }
      if (ok) {
        out.feasible = true;
        out.objective = std::max(out.objective, c.dot(y));
      }
    }
  }
  return out;
}

TEST(Lp2d, AgreesWithVertexEnumerationOnRandomProblems) {
  std::mt19937_64 rng(7);
  const auto uni = [&](double lo, double hi) {
    return lo + (hi - lo) * static_cast<double>(rng() >> 11U) * 0x1.0p-53;
  };
  int feasible = 0;
  int infeasible = 0;
  for (int n = 0; n < 20000; ++n) {
    const int m = static_cast<int>(rng() % 31U);
    const double cx = uni(-1, 1);
    const double cy = uni(-1, 1);
    const Eigen::Vector2d c(cx, cy);
    std::vector<HalfPlane> cons;
    // Half-planes whose boundary passes near the origin, some far: mixes feasible/infeasible.
    for (int k = 0; k < m; ++k) {
      const double angle = uni(-kPi, kPi);
      const double scale = uni(0.1, 10.0);
      const double offset = uni(-0.5, 2.0);
      cons.push_back({scale * Eigen::Vector2d(std::cos(angle), std::sin(angle)), scale * offset});
    }
    const Eigen::Vector2d lo(-5.0, 0.0);
    const Eigen::Vector2d hi(5.0, 3.0);
    const Lp2dResult ours = solveLp2d(c, cons, lo, hi, 1e-9);
    const BruteForce ref = bruteForce(c, cons, lo, hi, 1e-9);
    ASSERT_EQ(ours.feasible, ref.feasible) << "problem " << n;
    if (ours.feasible) {
      ++feasible;
      EXPECT_NEAR(ours.objective, ref.objective, 1e-8) << "problem " << n;
      for (const HalfPlane& h : cons)
        EXPECT_LE(h.a.dot(ours.y) - h.b, 1e-8 * std::max(1.0, h.a.norm()));
      EXPECT_GE(ours.y.x(), lo.x() - 1e-9);
      EXPECT_LE(ours.y.x(), hi.x() + 1e-9);
      EXPECT_GE(ours.y.y(), lo.y() - 1e-9);
      EXPECT_LE(ours.y.y(), hi.y() + 1e-9);
    } else {
      ++infeasible;
    }
  }
  // The generator must exercise both outcomes.
  EXPECT_GT(feasible, 2000);
  EXPECT_GT(infeasible, 2000);
}

TEST(Lp2d, SimpleCases) {
  const Eigen::Vector2d lo(-10, -10);
  const Eigen::Vector2d hi(10, 10);
  // max x + y s.t. x + y <= 1: optimum value 1 (a whole edge is optimal).
  std::vector<HalfPlane> cons{{{1, 1}, 1}};
  Lp2dResult r = solveLp2d({1, 1}, cons, lo, hi);
  ASSERT_TRUE(r.feasible);
  EXPECT_NEAR(r.objective, 1.0, 1e-12);
  // No constraints: box corner.
  r = solveLp2d({1, -1}, {}, lo, hi);
  ASSERT_TRUE(r.feasible);
  EXPECT_TRUE(r.y.isApprox(Eigen::Vector2d(10, -10)));
  // Parallel, contradictory: x <= -1 and x >= 1.
  cons = {{{1, 0}, -1}, {{-1, 0}, -1}};
  EXPECT_FALSE(solveLp2d({0, 1}, cons, lo, hi).feasible);
  // A zero row 0 <= -1 is infeasible; 0 <= 1 is ignored.
  cons = {{{0, 0}, -1}};
  EXPECT_FALSE(solveLp2d({0, 1}, cons, lo, hi).feasible);
  cons = {{{0, 0}, 1}};
  EXPECT_TRUE(solveLp2d({0, 1}, cons, lo, hi).feasible);
  // A single feasible point: x >= 1, x <= 1, y >= 2, y <= 2.
  cons = {{{1, 0}, 1}, {{-1, 0}, -1}, {{0, 1}, 2}, {{0, -1}, -2}};
  r = solveLp2d({0.3, -0.7}, cons, lo, hi);
  ASSERT_TRUE(r.feasible);
  EXPECT_TRUE(r.y.isApprox(Eigen::Vector2d(1, 2), 1e-12));
  // Constraint outside the box: x >= 20.
  cons = {{{-1, 0}, -20}};
  EXPECT_FALSE(solveLp2d({0, 1}, cons, lo, hi).feasible);
}

}  // namespace
}  // namespace amc::trajectory
