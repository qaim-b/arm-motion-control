#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <amc/trajectory/spline_path.hpp>

namespace amc::trajectory {

SplinePath::SplinePath(std::span<const JointVector> waypoints, const Options& options)
    : options_(options) {
  for (const JointVector& w : waypoints) {
    if (!w.allFinite()) throw std::invalid_argument("SplinePath: non-finite waypoint");
    if (waypoints_.empty() || (w - waypoints_.back()).norm() > options.duplicate_tolerance) {
      waypoints_.push_back(w);
    }
  }
  if (waypoints_.size() < 2) {
    throw std::invalid_argument("SplinePath: need at least two distinct waypoints");
  }
  if (options.boundary == Boundary::kClamped &&
      (!options.start_tangent.allFinite() || !options.end_tangent.allFinite())) {
    throw std::invalid_argument("SplinePath: non-finite end tangent");
  }

  // Chord-length knots on [0, 1].
  const std::size_t n_points = waypoints_.size();
  const std::size_t n = n_points - 1;  // segments
  knots_.assign(n_points, 0.0);
  for (std::size_t k = 1; k < n_points; ++k)
    knots_[k] = knots_[k - 1] + (waypoints_[k] - waypoints_[k - 1]).norm();
  chord_length_ = knots_.back();
  for (std::size_t k = 1; k < n; ++k)
    knots_[k] /= chord_length_;
  knots_.back() = 1.0;

  std::vector<double> h(n);
  std::vector<JointVector> slope(n);  // D_k
  for (std::size_t k = 0; k < n; ++k) {
    h[k] = knots_[k + 1] - knots_[k];
    slope[k] = (waypoints_[k + 1] - waypoints_[k]) / h[k];
  }

  // Tridiagonal system for the second derivatives M_0..M_n:
  //   lower[k] M_{k-1} + diag[k] M_k + upper[k] M_{k+1} = rhs[k].
  std::vector<double> lower(n_points, 0.0);
  std::vector<double> diag(n_points, 1.0);
  std::vector<double> upper(n_points, 0.0);
  std::vector<JointVector> rhs(n_points, JointVector::Zero());
  for (std::size_t k = 1; k < n; ++k) {
    lower[k] = h[k - 1];
    diag[k] = 2.0 * (h[k - 1] + h[k]);
    upper[k] = h[k];
    rhs[k] = 6.0 * (slope[k] - slope[k - 1]);
  }
  if (options.boundary == Boundary::kClamped) {
    // q'(0) = d0:  2 h_0 M_0 + h_0 M_1 = 6 (D_0 - d0)
    // q'(1) = dn:  h_{n-1} M_{n-1} + 2 h_{n-1} M_n = 6 (dn - D_{n-1})
    diag[0] = 2.0 * h[0];
    upper[0] = h[0];
    rhs[0] = 6.0 * (slope[0] - options.start_tangent);
    lower[n] = h[n - 1];
    diag[n] = 2.0 * h[n - 1];
    rhs[n] = 6.0 * (options.end_tangent - slope[n - 1]);
  }  // kNatural: M_0 = M_n = 0 (diag 1, rhs 0, set above)

  // Thomas algorithm (forward elimination, back substitution).
  for (std::size_t k = 1; k < n_points; ++k) {
    const double w = lower[k] / diag[k - 1];
    diag[k] -= w * upper[k - 1];
    rhs[k] -= w * rhs[k - 1];
  }
  std::vector<JointVector> M(n_points);
  M[n] = rhs[n] / diag[n];
  for (std::size_t k = n; k-- > 0;)
    M[k] = (rhs[k] - upper[k] * M[k + 1]) / diag[k];

  segments_.resize(n);
  for (std::size_t k = 0; k < n; ++k) {
    Segment& seg = segments_[k];
    seg.s0 = knots_[k];
    seg.h = h[k];
    seg.a = waypoints_[k];
    seg.b = slope[k] - h[k] * (2.0 * M[k] + M[k + 1]) / 6.0;
    seg.c = 0.5 * M[k];
    seg.d = (M[k + 1] - M[k]) / (6.0 * h[k]);
  }
}

void SplinePath::evaluate(double s, JointVector& q, JointVector& dq,
                          JointVector& ddq) const noexcept {
  s = std::clamp(s, 0.0, 1.0);
  // Segment k with knots_[k] <= s < knots_[k + 1]; s = 1 belongs to the last segment.
  const auto it = std::upper_bound(knots_.begin() + 1, knots_.end() - 1, s);
  const auto k = static_cast<std::size_t>(it - (knots_.begin() + 1));
  const Segment& seg = segments_[k];
  const double t = s - seg.s0;
  q = seg.a + t * (seg.b + t * (seg.c + t * seg.d));
  dq = seg.b + t * (2.0 * seg.c + 3.0 * t * seg.d);
  ddq = 2.0 * seg.c + 6.0 * t * seg.d;
}

std::vector<double> SplinePath::knotGrid(int intervals, int min_stages) const {
  if (intervals < 1 || min_stages < 1) {
    throw std::invalid_argument("SplinePath::knotGrid: intervals and min_stages must be >= 1");
  }
  std::vector<double> grid{knots_.front()};
  for (std::size_t k = 0; k + 1 < knots_.size(); ++k) {
    const double s0 = knots_[k];
    const double h = knots_[k + 1] - s0;
    const int m = std::max(min_stages, static_cast<int>(std::ceil(h * intervals)));
    for (int i = 1; i < m; ++i)
      grid.push_back(s0 + h * static_cast<double>(i) / static_cast<double>(m));
    grid.push_back(knots_[k + 1]);
  }
  return grid;
}

}  // namespace amc::trajectory
