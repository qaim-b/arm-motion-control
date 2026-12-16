#pragma once
// GJK distance between two convex sets given only by their support functions (M2).
//
// Gilbert, Johnson, Keerthi (1988), in the form of van den Bergen (2003) / Ericson (2005):
// the distance between convex sets A and B is the distance of the Minkowski difference
// D = A - B from the origin. GJK builds a simplex (1 to 4 points) of D and repeats:
//   v = point of the simplex closest to the origin (upper bound on the distance, |v|)
//   w = s_A(-v) - s_B(v): the support point of D in direction -v
//   v.w / |v| is a lower bound on the distance (the plane through w orthogonal to v separates
//   D from the origin), so stop when |v|^2 - v.w <= eps |v|^2
//   add w to the simplex and keep only the smallest face that contains the new closest point
// If the simplex becomes a tetrahedron that contains the origin, the sets intersect.
//
// The closest point on a segment / triangle / tetrahedron is found with the Voronoi-region
// tests of Ericson, "Real-Time Collision Detection", 5.1.2, 5.1.5 and 5.1.6, keeping barycentric
// coordinates so that the closest points on A and B can be recovered.
//
// A support type must provide `Vector3 support(const Vector3& d) const` (a point of the set
// maximising d.x) and `Vector3 center() const` (any interior point; used for the first
// direction). For polytopes (points, segments, boxes) the support points are vertices, so GJK
// ends after finitely many steps with the exact answer up to rounding.
//
// Header-only template, noexcept, allocation-free.

#include <array>
#include <cmath>
#include <limits>

#include <amc/core/types.hpp>

namespace amc::collision {

struct GjkOptions {
  int max_iterations = 64;
  /// Stop when |v|^2 - v.w <= relative_tolerance * |v|^2 (relative error of the distance).
  double relative_tolerance = 1e-12;
  /// |v| at or below this counts as touching (m).
  double absolute_tolerance = 1e-12;
  /// Early exit for boolean queries: stop as soon as the lower bound exceeds this (the sets are
  /// then known to be farther apart than it) ...
  double stop_if_farther_than = std::numeric_limits<double>::infinity();
  /// ... or the upper bound |v| drops to or below this (known to be at least this close).
  double stop_if_closer_than = -std::numeric_limits<double>::infinity();
};

struct GjkResult {
  double distance = 0.0;  ///< upper bound |v|; exact (to tolerance) if converged; 0 if intersecting
  double lower_bound = 0.0;           ///< max over iterations of v.w / |v| (0 if intersecting)
  Vector3 point_a = Vector3::Zero();  ///< closest point on A (on the final simplex)
  Vector3 point_b = Vector3::Zero();  ///< closest point on B
  int iterations = 0;
  bool intersecting = false;
  bool converged = false;  ///< false after an early exit or when max_iterations was hit
};

namespace detail {

struct SimplexVertex {
  Vector3 w = Vector3::Zero();  // a - b
  Vector3 a = Vector3::Zero();
  Vector3 b = Vector3::Zero();
};

struct Simplex {
  std::array<SimplexVertex, 4> v;
  std::array<double, 4> lambda{};
  int n = 0;
};

// Keep the listed vertices (indices into s.v) with the given barycentric weights.
inline void keepVertices(Simplex& s, std::initializer_list<int> idx,
                         std::initializer_list<double> lam) noexcept {
  std::array<SimplexVertex, 4> kept{};
  int k = 0;
  for (int i : idx)
    kept[static_cast<std::size_t>(k++)] = s.v[static_cast<std::size_t>(i)];
  k = 0;
  for (double w : lam) {
    s.v[static_cast<std::size_t>(k)] = kept[static_cast<std::size_t>(k)];
    s.lambda[static_cast<std::size_t>(k)] = w;
    ++k;
  }
  s.n = k;
}

inline Vector3 combination(const Simplex& s) noexcept {
  Vector3 p = Vector3::Zero();
  for (int i = 0; i < s.n; ++i)
    p += s.lambda[static_cast<std::size_t>(i)] * s.v[static_cast<std::size_t>(i)].w;
  return p;
}

// Closest point of segment v[i]-v[j] to the origin; reduces s to that feature.
inline void solveSegment(Simplex& s, int i, int j) noexcept {
  const Vector3& A = s.v[static_cast<std::size_t>(i)].w;
  const Vector3& B = s.v[static_cast<std::size_t>(j)].w;
  const Vector3 ab = B - A;
  const double denom = ab.squaredNorm();
  const double t = denom > 0.0 ? -A.dot(ab) / denom : 0.0;
  if (t <= 0.0) {
    keepVertices(s, {i}, {1.0});
  } else if (t >= 1.0) {
    keepVertices(s, {j}, {1.0});
  } else {
    keepVertices(s, {i, j}, {1.0 - t, t});
  }
}

// Closest point of triangle v[i] v[j] v[k] to the origin (Ericson 5.1.5 with P = 0).
inline void solveTriangle(Simplex& s, int i, int j, int k) noexcept {
  const Vector3& A = s.v[static_cast<std::size_t>(i)].w;
  const Vector3& B = s.v[static_cast<std::size_t>(j)].w;
  const Vector3& C = s.v[static_cast<std::size_t>(k)].w;
  const Vector3 ab = B - A;
  const Vector3 ac = C - A;
  const double d1 = -ab.dot(A);
  const double d2 = -ac.dot(A);
  if (d1 <= 0.0 && d2 <= 0.0) return keepVertices(s, {i}, {1.0});
  const double d3 = -ab.dot(B);
  const double d4 = -ac.dot(B);
  if (d3 >= 0.0 && d4 <= d3) return keepVertices(s, {j}, {1.0});
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double t = d1 - d3 > 0.0 ? d1 / (d1 - d3) : 0.0;
    return keepVertices(s, {i, j}, {1.0 - t, t});
  }
  const double d5 = -ab.dot(C);
  const double d6 = -ac.dot(C);
  if (d6 >= 0.0 && d5 <= d6) return keepVertices(s, {k}, {1.0});
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double t = d2 - d6 > 0.0 ? d2 / (d2 - d6) : 0.0;
    return keepVertices(s, {i, k}, {1.0 - t, t});
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0) {
    const double den = (d4 - d3) + (d5 - d6);
    const double t = den > 0.0 ? (d4 - d3) / den : 0.0;
    return keepVertices(s, {j, k}, {1.0 - t, t});
  }
  const double den = va + vb + vc;
  if (!(den > 0.0)) {
    // Degenerate (collinear) triangle: the closest point lies on one of its edges.
    Simplex best = s;
    double best_d = std::numeric_limits<double>::infinity();
    const std::array<std::array<int, 2>, 3> edges{{{i, j}, {j, k}, {i, k}}};
    for (const auto& e : edges) {
      Simplex trial = s;
      solveSegment(trial, e[0], e[1]);
      const double d = combination(trial).squaredNorm();
      if (d < best_d) {
        best_d = d;
        best = trial;
      }
    }
    s = best;
    return;
  }
  const double bv = vb / den;
  const double bw = vc / den;
  keepVertices(s, {i, j, k}, {1.0 - bv - bw, bv, bw});
}

// True if the origin and vertex d lie on opposite sides of plane (a, b, c), or the tetrahedron
// is degenerate (then every face must be examined).
inline bool originOutsidePlane(const Vector3& a, const Vector3& b, const Vector3& c,
                               const Vector3& d) noexcept {
  const Vector3 n = (b - a).cross(c - a);
  const double sign_p = -a.dot(n);
  const double sign_d = (d - a).dot(n);
  const double scale = n.norm() * (d - a).norm();
  if (std::abs(sign_d) <= 1e-12 * scale) return true;  // flat tetrahedron
  return sign_p * sign_d < 0.0;
}

// Closest point of the tetrahedron to the origin (Ericson 5.1.6). Returns false if the origin
// is inside (intersection).
inline bool solveTetrahedron(Simplex& s) noexcept {
  const Vector3& A = s.v[0].w;
  const Vector3& B = s.v[1].w;
  const Vector3& C = s.v[2].w;
  const Vector3& D = s.v[3].w;
  bool any_outside = false;
  double best_d = std::numeric_limits<double>::infinity();
  Simplex best = s;
  const auto tryFace = [&](int i, int j, int k) {
    Simplex trial = s;
    solveTriangle(trial, i, j, k);
    const double d = combination(trial).squaredNorm();
    if (d < best_d) {
      best_d = d;
      best = trial;
    }
  };
  if (originOutsidePlane(A, B, C, D)) {
    any_outside = true;
    tryFace(0, 1, 2);
  }
  if (originOutsidePlane(A, C, D, B)) {
    any_outside = true;
    tryFace(0, 2, 3);
  }
  if (originOutsidePlane(A, D, B, C)) {
    any_outside = true;
    tryFace(0, 3, 1);
  }
  if (originOutsidePlane(B, D, C, A)) {
    any_outside = true;
    tryFace(1, 3, 2);
  }
  if (!any_outside) return false;
  s = best;
  return true;
}

}  // namespace detail

template <class SupportA, class SupportB>
[[nodiscard]] GjkResult gjkDistance(const SupportA& shape_a, const SupportB& shape_b,
                                    const GjkOptions& options = {}) noexcept {
  GjkResult result;
  detail::Simplex simplex;

  Vector3 dir = shape_a.center() - shape_b.center();
  if (dir.squaredNorm() == 0.0) dir = Vector3::UnitX();
  {
    const Vector3 a = shape_a.support(-dir);
    const Vector3 b = shape_b.support(dir);
    simplex.v[0] = {a - b, a, b};
    simplex.lambda[0] = 1.0;
    simplex.n = 1;
  }
  Vector3 v = simplex.v[0].w;
  const double tol2 = options.absolute_tolerance * options.absolute_tolerance;

  const auto finish = [&](bool converged) {
    result.converged = converged;
    result.distance = v.norm();
    result.point_a = Vector3::Zero();
    result.point_b = Vector3::Zero();
    for (int i = 0; i < simplex.n; ++i) {
      const auto u = static_cast<std::size_t>(i);
      result.point_a += simplex.lambda[u] * simplex.v[u].a;
      result.point_b += simplex.lambda[u] * simplex.v[u].b;
    }
    return result;
  };
  const auto intersect = [&]() {
    result.intersecting = true;
    result.converged = true;
    result.distance = 0.0;
    result.lower_bound = 0.0;
    v = Vector3::Zero();
    return result;
  };

  for (int iter = 0; iter < options.max_iterations; ++iter) {
    result.iterations = iter + 1;
    const double vv = v.squaredNorm();
    if (vv <= tol2) {
      // Closest points are still meaningful (both sets touch there).
      GjkResult r = finish(true);
      r.intersecting = true;
      r.distance = 0.0;
      return r;
    }
    const Vector3 a = shape_a.support(-v);
    const Vector3 b = shape_b.support(v);
    const Vector3 w = a - b;
    const double vw = v.dot(w);
    if (vw > 0.0) {
      const double lower = vw / std::sqrt(vv);
      if (lower > result.lower_bound) result.lower_bound = lower;
      if (result.lower_bound > options.stop_if_farther_than) return finish(false);
    }
    if (vv - vw <= options.relative_tolerance * vv) return finish(true);
    if (std::sqrt(vv) <= options.stop_if_closer_than) return finish(false);
    // A support point already in the simplex means no further progress is possible.
    for (int i = 0; i < simplex.n; ++i) {
      if ((simplex.v[static_cast<std::size_t>(i)].w - w).squaredNorm() <= 1e-24 * (1.0 + vv)) {
        return finish(true);
      }
    }
    const detail::Simplex previous = simplex;
    simplex.v[static_cast<std::size_t>(simplex.n)] = {w, a, b};
    ++simplex.n;
    switch (simplex.n) {
      case 2:
        detail::solveSegment(simplex, 0, 1);
        break;
      case 3:
        detail::solveTriangle(simplex, 0, 1, 2);
        break;
      default:
        if (!detail::solveTetrahedron(simplex)) return intersect();
        break;
    }
    const Vector3 v_new = detail::combination(simplex);
    if (v_new.squaredNorm() >= vv) {
      // Rounding: no strict decrease. Keep the previous (better) simplex and stop.
      simplex = previous;
      return finish(true);
    }
    v = v_new;
  }
  return finish(false);
}

}  // namespace amc::collision
