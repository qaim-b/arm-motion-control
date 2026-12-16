#pragma once
// SplinePath: a C2 cubic spline in joint space through a list of waypoints (e.g. the planner's
// shortcut-smoothed waypoints), the path that TOPP-RA times.
//
// Parameterisation: s in [0, 1], with knots at the normalised cumulative chord length,
//   s_0 = 0,  s_k = sum_{m<=k} |q_m - q_{m-1}| / sum_all |q_m - q_{m-1}|,  s_n = 1
// (Euclidean norm in joint space, radians). Chord-length knots keep |q'(s)| roughly constant
// along the path (close to the total chord length L), which avoids the overshoot that uniform
// knots give when waypoint spacing is uneven. s is NOT exactly arc length: |q'(s)| varies by a
// few per cent inside each segment. TOPP-RA does not need arc length, only a smooth q(s).
//
// Each segment k is a cubic in t = s - s_k:
//   q(s) = a_k + b_k t + c_k t^2 + d_k t^3
// The coefficients come from the standard second-derivative ("moment") formulation, one
// tridiagonal solve shared by all six joints (Thomas algorithm, diagonally dominant):
//   h_{k-1} M_{k-1} + 2 (h_{k-1} + h_k) M_k + h_k M_{k+1} = 6 (D_k - D_{k-1}),
//   h_k = s_{k+1} - s_k,  D_k = (q_{k+1} - q_k) / h_k,  M_k = q''(s_k).
// Boundary conditions:
//   kNatural  q''(0) = q''(1) = 0 (default; two waypoints give a straight line at constant
//             q', and among C2 interpolants it minimises the integral of |q''|^2),
//   kClamped  q'(0), q'(1) given (default zero).
// These are the same splines as scipy.interpolate.CubicSpline(knots, waypoints,
// bc_type="natural" / "clamped"), which the M5 comparison with the Python toppra package uses.
//
// Waypoints closer than Options::duplicate_tolerance to the previous kept waypoint are dropped
// (zero-length segments have no chord-length knot). Construction allocates and throws
// std::invalid_argument for fewer than two distinct waypoints or non-finite values. Evaluation is
// noexcept and allocation-free (binary search over the knots).

#include <span>
#include <vector>

#include <amc/core/types.hpp>
#include <amc/trajectory/joint_path.hpp>

namespace amc::trajectory {

class SplinePath final : public JointPath {
 public:
  enum class Boundary { kNatural, kClamped };

  struct Options {
    Boundary boundary = Boundary::kNatural;
    JointVector start_tangent = JointVector::Zero();  ///< q'(0) for kClamped (rad per unit s)
    JointVector end_tangent = JointVector::Zero();    ///< q'(1) for kClamped
    double duplicate_tolerance = 1e-9;                ///< rad, joint-space distance
  };

  /// One cubic piece, valid for s in [s0, s0 + h].
  struct Segment {
    double s0 = 0;
    double h = 0;
    JointVector a, b, c, d;  ///< q(s0 + t) = a + b t + c t^2 + d t^3
  };

  explicit SplinePath(std::span<const JointVector> waypoints, const Options& options);
  explicit SplinePath(std::span<const JointVector> waypoints) : SplinePath(waypoints, Options{}) {}

  [[nodiscard]] double sEnd() const noexcept override { return 1.0; }
  void evaluate(double s, JointVector& q, JointVector& dq,
                JointVector& ddq) const noexcept override;

  /// Waypoints actually used (duplicates removed), and their knots s_k (s_0 = 0, s_n = 1).
  [[nodiscard]] const std::vector<JointVector>& waypoints() const noexcept { return waypoints_; }
  [[nodiscard]] const std::vector<double>& knots() const noexcept { return knots_; }
  [[nodiscard]] const std::vector<Segment>& segments() const noexcept { return segments_; }
  [[nodiscard]] const Options& options() const noexcept { return options_; }
  /// Sum of joint-space distances between consecutive waypoints (rad).
  [[nodiscard]] double chordLength() const noexcept { return chord_length_; }

  /// A TOPP-RA grid (Toppra::solve(path, grid)) that contains every knot: knot interval k is
  /// split into max(min_stages, ceil(h_k * intervals)) equal stages. No stage is longer than
  /// 1 / intervals, and the grid has at most intervals + (min_stages + 1) * segments stages.
  /// Why the knots: q'' of a cubic spline is piecewise linear in s, so its extremes are at the
  /// knots. Where waypoints are close together with a turn (shortcutting leaves such zig-zags in
  /// planner paths), q'' peaks sharply at the knot between two short intervals. A uniform grid
  /// steps over it, never sees the peak, and the timing exceeds the acceleration and torque
  /// limits there. Why several stages per interval: across such a short, sharply curved
  /// interval q' also turns, and the limits are imposed only at stage ends. The measurements
  /// behind the default of 16 are in docs/notes/M7-kitchen-run.md (docs/results/kitchen/
  /// m7_knot_grid.txt; test: ToppraTest.KnotGridKeepsTheLimitsWhereWaypointsAreClose).
  /// Throws std::invalid_argument if intervals < 1 or min_stages < 1.
  [[nodiscard]] std::vector<double> knotGrid(int intervals, int min_stages = 16) const;

 private:
  Options options_;
  std::vector<JointVector> waypoints_;
  std::vector<double> knots_;
  std::vector<Segment> segments_;
  double chord_length_ = 0;
};

}  // namespace amc::trajectory
