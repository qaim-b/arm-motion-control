#pragma once
// A small exact solver for linear programs in two variables, used for every TOPP-RA stage:
//
//   maximise   c . y            y = (y0, y1)  (TOPP-RA: y = (u, x) = (s'', s'^2))
//   subject to a_k . y <= b_k   k = 1..m
//              lo <= y <= hi    (a bounded box, always present)
//
// Algorithm: Seidel's incremental method (Seidel 1991, deterministic order here). Start from the
// best box corner, then add the constraints one at a time. If the current optimum satisfies the
// new constraint it stays optimal. If not, the new optimum lies on the constraint's boundary line,
// so solve a 1-D LP along that line against all constraints added so far (an interval
// intersection). Worst case O(m^2) for m constraints (TOPP-RA stages have m <= ~30), no
// iterations, no tolerances to tune beyond one feasibility slack, and it reports infeasibility
// exactly when the 1-D interval is empty.
//
// Rows are normalised to |a_k| = 1, so the slack `feasibility_tolerance` is a distance in (y0, y1)
// space. noexcept and allocation-free.

#include <span>

#include <Eigen/Core>

namespace amc::trajectory {

struct HalfPlane {
  Eigen::Vector2d a = Eigen::Vector2d::Zero();
  double b = 0.0;  ///< a . y <= b
};

struct Lp2dResult {
  bool feasible = false;
  Eigen::Vector2d y = Eigen::Vector2d::Zero();  ///< an optimal point (if feasible)
  double objective = 0.0;
};

/// Solve the LP above. `lo` and `hi` must be finite with lo <= hi.
[[nodiscard]] Lp2dResult solveLp2d(const Eigen::Vector2d& c, std::span<const HalfPlane> constraints,
                                   const Eigen::Vector2d& lo, const Eigen::Vector2d& hi,
                                   double feasibility_tolerance = 1e-9) noexcept;

}  // namespace amc::trajectory
