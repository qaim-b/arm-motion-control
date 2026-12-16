#pragma once
// Time-optimal path parameterisation by reachability analysis (TOPP-RA; Pham & Pham, IEEE T-RO
// 2018). Given a path q(s), find the fastest timing s(t) that respects joint velocity,
// acceleration and torque limits, starting and ending at rest.
//
// Phase-plane variables: x = s'^2 (squared path speed) and u = s'' (path acceleration). On a grid
// 0 = s_0 < ... < s_N = sEnd with Delta_i = s_{i+1} - s_i, constant u on each stage gives
//   x_{i+1} = x_i + 2 Delta_i u_i                           (exact: d(s'^2)/ds = 2 s'')
// and with qd = q' s', qdd = q' u + q'' x every limit is linear in (u, x) at each grid point:
//   velocity      q'_j^2 x <= v_j^2                -> 0 <= x <= x_max(s) = min_j v_j^2 / q'_j^2
//   acceleration  -a_j <= q'_j u + q''_j x <= a_j
//   torque        -tau_j <= a_j(s) u + b_j(s) x + c_j(s) <= tau_j, from our RNEA (M4):
//                   c = RNEA(q, 0, 0),  a = RNEA(q, 0, q') - c,  b = RNEA(q, q', q'') - c
//                 (a = M q', b = M q'' + C(q, q') q', c = g(q); damping is not linear in (u, x),
//                  so the dynamics model must have none, see the constructor)
// Discretisation (ToppraOptions::discretization):
//   kCollocation    stage i uses the rows at s_i only. Between grid points x changes by 2 Delta u,
//                   so the limits can be exceeded inside a stage (by up to 6.7% on the
//                   reference paths with N = 1000: docs/results/m5_grid_sweep.csv).
//   kInterpolation  (default) stage i also enforces the rows at s_{i+1}, evaluated at the stage's
//                   end state x + 2 Delta u: a' u + b' (x + 2 Delta u) = (a' + 2 Delta b') u + b'
//                   x. Same as the Python toppra package's Interpolation scheme. Worst overshoot
//                   0.2% at N = 1000 (same file).
//
// Algorithm (src/trajectory/toppra.cpp):
//   1. Backward pass: K_N = {x_end}; for i = N-1..0 the controllable set
//        K_i = { x : exists u with (u, x) feasible at s_i and x + 2 Delta_i u in K_{i+1} }
//      is an interval [min x, max x] found with two 2-variable LPs (lp2d.hpp).
//   2. Forward pass: x_0 = x_start; at each stage take the largest u that keeps the stage
//      feasible and x_{i+1} in K_{i+1} (greedy; with x fixed this is an interval intersection).
//   K_i guarantees the greedy choice never paints itself into a corner, and greedy-maximal u is
//   time-optimal (for the discretised problem), giving bang-bang profiles.
//   3. Time: t_{i+1} = t_i + 2 Delta_i / (sqrt(x_i) + sqrt(x_{i+1})) (constant u per stage).
//
// Limits: joint torque limits come from the model (RobotModel::torqueLimits(), i.e. the motor
// ctrlrange). MuJoCo models carry no velocity or acceleration limits, so those are inputs
// (KinematicLimits::ur5e() gives the defaults used in this project). Position limits are a
// property of the path and are not enforced here.
//
// solve() allocates its result vectors (setup-time code). stageConstraints() is noexcept and
// allocation-free.

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <amc/core/types.hpp>
#include <amc/dynamics/dynamics_model.hpp>
#include <amc/trajectory/joint_path.hpp>

namespace amc::trajectory {

struct KinematicLimits {
  JointVector velocity = JointVector::Constant(kPi);  ///< rad/s, > 0 (infinity: none)
  JointVector acceleration =                          ///< rad/s^2, > 0 (infinity: none)
      (JointVector() << 15.0, 15.0, 15.0, 25.0, 25.0, 25.0).finished();

  /// The defaults above. UR5e values used in this project:
  ///   velocity     pi rad/s on every joint (UR5e datasheet: 180 deg/s on all six joints);
  ///   acceleration 15 rad/s^2 on joints 1-3, 25 rad/s^2 on the wrists. The datasheet and the
  ///                MuJoCo model give none; these are our choice, high enough that the torque
  ///                limits matter with a heavy payload (see docs/notes/M5-topp-ra.md).
  [[nodiscard]] static KinematicLimits ur5e() noexcept;
};

/// How the limits are imposed on stage i (constant u_i on [s_i, s_{i+1}]).
///   kCollocation    rows of s_i only, at (u_i, x_i): the textbook form; the constraint can be
///                   violated between grid points (by 6.7% at N = 1000 on the reference
///                   paths, docs/results/m5_grid_sweep.csv).
///   kInterpolation  also the rows of s_{i+1}, evaluated at (u_i, x_{i+1} = x_i + 2 Delta_i u_i),
///                   i.e. (a' + 2 Delta_i b') u + b' x within [lower', upper']: both ends of the
///                   stage are feasible (toppra's DiscretizationType.Interpolation).
enum class Discretization : std::uint8_t { kCollocation, kInterpolation };

struct ToppraOptions {
  int grid_intervals = 1000;  ///< N, uniform grid in s (solve(path) only)
  Discretization discretization = Discretization::kInterpolation;
  double torque_limit_scale = 1.0;  ///< use this fraction of the model's torque limits
  double x_start = 0.0;             ///< s'^2 at s = 0 (0: start at rest)
  double x_end = 0.0;               ///< s'^2 at s = sEnd (0: stop at rest)
};

enum class ToppraStatus : std::uint8_t {
  kSuccess,
  kInvalidGrid,           ///< grid not increasing, or does not span [0, sEnd]
  kInfeasibleStage,       ///< some K_i is empty (e.g. gravity alone exceeds a torque limit)
  kStartNotControllable,  ///< x_start is not in K_0
  kStalled,               ///< zero path speed on a whole stage (no finite timing)
};
[[nodiscard]] std::string toString(ToppraStatus status);

/// What limited the path acceleration u_i in the forward pass (diagnostics and plots).
enum class ActiveConstraint : std::uint8_t {
  kNone,
  kVelocity,         ///< x_i is on the velocity limit curve
  kAcceleration,     ///< a joint acceleration row bound u_i
  kTorque,           ///< a joint torque row bound u_i
  kControllableSet,  ///< x_{i+1} = max K_{i+1}: braking for a constraint further on
};

/// One linear constraint row at a grid point: lower <= a u + b x <= upper.
struct ConstraintRow {
  double a = 0;
  double b = 0;
  double lower = 0;
  double upper = 0;
  ActiveConstraint kind = ActiveConstraint::kNone;
  int joint = -1;
};

/// All constraints at one grid point.
struct StageConstraints {
  double s = 0;
  double x_max = 0;  ///< velocity limit on x (infinity if no joint moves)
  std::array<ConstraintRow, 2 * kNumJoints> rows{};
  int num_rows = 0;
  [[nodiscard]] std::span<const ConstraintRow> active() const noexcept {
    return {rows.data(), static_cast<std::size_t>(num_rows)};
  }
};

/// The rows imposed on one stage (see Discretization): up to 24.
struct StageRows {
  std::array<ConstraintRow, 4 * kNumJoints> rows{};
  int num_rows = 0;
  [[nodiscard]] std::span<const ConstraintRow> active() const noexcept {
    return {rows.data(), static_cast<std::size_t>(num_rows)};
  }
};

/// Rows of the stage from `here` = stageConstraints(s_i) and, for kInterpolation, `next` =
/// stageConstraints(s_{i+1}) with delta = s_{i+1} - s_i (next == nullptr: rows of `here` only).
[[nodiscard]] StageRows stageRows(const StageConstraints& here, const StageConstraints* next,
                                  double delta) noexcept;

struct PathParameterization {
  ToppraStatus status = ToppraStatus::kInvalidGrid;
  int failed_stage = -1;
  std::vector<double> s;        ///< grid, N + 1 points
  std::vector<double> x;        ///< s'^2 at the grid points
  std::vector<double> u;        ///< s'' on stage i (N values), u_i = (x_{i+1} - x_i) / (2 Delta_i)
  std::vector<double> t;        ///< time at the grid points (t_0 = 0)
  std::vector<double> k_lower;  ///< controllable sets K_i = [k_lower, k_upper]
  std::vector<double> k_upper;
  std::vector<double> x_max_velocity;    ///< velocity limit curve
  std::vector<ActiveConstraint> active;  ///< N values, see ActiveConstraint
  std::vector<int> active_joint;         ///< joint of an acceleration/torque limit, else -1
  int forward_pass_repairs = 0;  ///< stages where round-off made the u interval empty (info)

  [[nodiscard]] bool ok() const noexcept { return status == ToppraStatus::kSuccess; }
  [[nodiscard]] double duration() const noexcept { return t.empty() ? 0.0 : t.back(); }
};

class Toppra {
 public:
  /// Velocity and acceleration limits only. Throws std::invalid_argument on non-positive limits.
  explicit Toppra(const KinematicLimits& limits, const ToppraOptions& options = {});

  /// Also torque limits, from `dynamics` (kept by pointer: it must outlive this object; a payload
  /// set on it is used). Throws std::invalid_argument if the model has non-zero joint damping
  /// with include_damping on: damping torque is linear in s', not in (u, x) = (s'', s'^2).
  Toppra(const KinematicLimits& limits, const dynamics::DynamicsModel& dynamics,
         const ToppraOptions& options = {});

  /// Uniform grid of options().grid_intervals stages on [0, path.sEnd()].
  [[nodiscard]] PathParameterization solve(const JointPath& path) const;
  /// Caller's grid: strictly increasing, grid.front() == 0, grid.back() == path.sEnd().
  [[nodiscard]] PathParameterization solve(const JointPath& path,
                                           std::span<const double> grid) const;

  /// The constraint rows at path parameter s (acceleration rows, then torque rows).
  [[nodiscard]] StageConstraints stageConstraints(const JointPath& path, double s) const noexcept;

  [[nodiscard]] const KinematicLimits& limits() const noexcept { return limits_; }
  [[nodiscard]] const ToppraOptions& options() const noexcept { return options_; }
  [[nodiscard]] const dynamics::DynamicsModel* dynamics() const noexcept { return dynamics_; }
  /// Torque limits used (model limits x torque_limit_scale); infinity without a dynamics model.
  [[nodiscard]] const JointVector& torqueLimits() const noexcept { return torque_limits_; }

 private:
  KinematicLimits limits_;
  ToppraOptions options_;
  const dynamics::DynamicsModel* dynamics_ = nullptr;
  JointVector torque_limits_;
};

}  // namespace amc::trajectory
