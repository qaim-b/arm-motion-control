#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <amc/trajectory/lp2d.hpp>
#include <amc/trajectory/toppra.hpp>

namespace amc::trajectory {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kTinyDerivative = 1e-12;  // |q'_j| below this: joint j does not move here
// x box when no velocity limit applies at a grid point (s' up to 1e3 per unit s: the whole path
// in a millisecond). Keeps every LP bounded.
constexpr double kXBox = 1e6;
constexpr double kLpTolerance = 1e-10;

void checkPositive(const JointVector& v, const char* what) {
  for (int j = 0; j < kNumJoints; ++j) {
    if (!(v[j] > 0.0)) throw std::invalid_argument(std::string("Toppra: ") + what + " must be > 0");
  }
}

// Half-planes of stage i: every row as two inequalities, plus x + 2 Delta u within [lo, hi].
// Returns the number written. At most 2 * 24 + 2 = 50.
std::size_t stageHalfPlanes(const StageRows& stage, double two_delta, double k_lo, double k_hi,
                            std::array<HalfPlane, 8 * kNumJoints + 2>& out) noexcept {
  std::size_t n = 0;
  for (const ConstraintRow& r : stage.active()) {
    out[n++] = {{r.a, r.b}, r.upper};     //  a u + b x <= upper
    out[n++] = {{-r.a, -r.b}, -r.lower};  // -a u - b x <= -lower
  }
  out[n++] = {{two_delta, 1.0}, k_hi};     //  x + 2 Delta u <= max K_{i+1}
  out[n++] = {{-two_delta, -1.0}, -k_lo};  // -x - 2 Delta u <= -min K_{i+1}
  return n;
}

}  // namespace

StageRows stageRows(const StageConstraints& here, const StageConstraints* next,
                    double delta) noexcept {
  StageRows out;
  int n = 0;
  for (const ConstraintRow& r : here.active())
    out.rows[static_cast<std::size_t>(n++)] = r;
  if (next != nullptr) {
    // Row of s_{i+1} at x_{i+1} = x + 2 Delta u:  a' u + b' (x + 2 Delta u).
    for (const ConstraintRow& r : next->active()) {
      ConstraintRow shifted = r;
      shifted.a = r.a + 2.0 * delta * r.b;
      out.rows[static_cast<std::size_t>(n++)] = shifted;
    }
  }
  out.num_rows = n;
  return out;
}

KinematicLimits KinematicLimits::ur5e() noexcept {
  return KinematicLimits{};
}

std::string toString(ToppraStatus status) {
  switch (status) {
    case ToppraStatus::kSuccess:
      return "success";
    case ToppraStatus::kInvalidGrid:
      return "invalid grid";
    case ToppraStatus::kInfeasibleStage:
      return "infeasible stage (empty controllable set)";
    case ToppraStatus::kStartNotControllable:
      return "start speed not controllable";
    case ToppraStatus::kStalled:
      return "stalled (zero path speed over a stage)";
  }
  return "unknown";
}

Toppra::Toppra(const KinematicLimits& limits, const ToppraOptions& options)
    : limits_(limits), options_(options), torque_limits_(JointVector::Constant(kInf)) {
  checkPositive(limits.velocity, "velocity limits");
  checkPositive(limits.acceleration, "acceleration limits");
  if (options.grid_intervals < 1) throw std::invalid_argument("Toppra: grid_intervals < 1");
  if (!(options.x_start >= 0.0) || !(options.x_end >= 0.0)) {
    throw std::invalid_argument("Toppra: x_start and x_end must be >= 0");
  }
}

Toppra::Toppra(const KinematicLimits& limits, const dynamics::DynamicsModel& dynamics,
               const ToppraOptions& options)
    : Toppra(limits, options) {
  if (!(options.torque_limit_scale > 0.0)) {
    throw std::invalid_argument("Toppra: torque_limit_scale must be > 0");
  }
  if (dynamics.options().include_damping) {
    for (int j = 0; j < kNumJoints; ++j) {
      if (dynamics.robot().link(j).damping != 0.0) {
        throw std::invalid_argument(
            "Toppra: joint damping is not linear in (s'', s'^2); use a DynamicsModel with "
            "include_damping = false and cover the damping torque with torque_limit_scale");
      }
    }
  }
  dynamics_ = &dynamics;
  torque_limits_ = options.torque_limit_scale * dynamics.robot().torqueLimits();
}

StageConstraints Toppra::stageConstraints(const JointPath& path, double s) const noexcept {
  StageConstraints st;
  st.s = s;
  JointVector q;
  JointVector dq;
  JointVector ddq;
  path.evaluate(s, q, dq, ddq);

  st.x_max = kInf;
  for (int j = 0; j < kNumJoints; ++j) {
    if (std::abs(dq[j]) > kTinyDerivative && std::isfinite(limits_.velocity[j])) {
      st.x_max = std::min(st.x_max, (limits_.velocity[j] * limits_.velocity[j]) / (dq[j] * dq[j]));
    }
  }

  int n = 0;
  for (int j = 0; j < kNumJoints; ++j) {
    if (!std::isfinite(limits_.acceleration[j])) continue;
    const double a = limits_.acceleration[j];
    st.rows[static_cast<std::size_t>(n++)] = {dq[j], ddq[j], -a, a, ActiveConstraint::kAcceleration,
                                              j};
  }
  if (dynamics_ != nullptr) {
    // Torque coefficients: c = RNEA(q, 0, 0), a = RNEA(q, 0, q') - c, b = RNEA(q, q', q'') - c.
    const JointVector zero = JointVector::Zero();
    const JointVector c = dynamics_->rnea(q, zero, zero, 1.0);
    const JointVector a = dynamics_->rnea(q, zero, dq, 1.0) - c;
    const JointVector b = dynamics_->rnea(q, dq, ddq, 1.0) - c;
    for (int j = 0; j < kNumJoints; ++j) {
      if (!std::isfinite(torque_limits_[j])) continue;
      st.rows[static_cast<std::size_t>(n++)] = {a[j],
                                                b[j],
                                                -torque_limits_[j] - c[j],
                                                torque_limits_[j] - c[j],
                                                ActiveConstraint::kTorque,
                                                j};
    }
  }
  st.num_rows = n;
  return st;
}

PathParameterization Toppra::solve(const JointPath& path) const {
  const int N = options_.grid_intervals;
  std::vector<double> grid(static_cast<std::size_t>(N) + 1);
  for (int i = 0; i <= N; ++i)
    grid[static_cast<std::size_t>(i)] = path.sEnd() * static_cast<double>(i) / N;
  grid.back() = path.sEnd();
  return solve(path, grid);
}

PathParameterization Toppra::solve(const JointPath& path, std::span<const double> grid) const {
  PathParameterization out;
  if (grid.size() < 2 || grid.front() != 0.0 || grid.back() != path.sEnd()) return out;
  for (std::size_t i = 1; i < grid.size(); ++i) {
    if (!(grid[i] > grid[i - 1])) return out;
  }
  const std::size_t N = grid.size() - 1;
  out.s.assign(grid.begin(), grid.end());
  out.x.assign(N + 1, 0.0);
  out.u.assign(N, 0.0);
  out.t.assign(N + 1, 0.0);
  out.k_lower.assign(N + 1, 0.0);
  out.k_upper.assign(N + 1, 0.0);
  out.x_max_velocity.assign(N + 1, kInf);
  out.active.assign(N, ActiveConstraint::kNone);
  out.active_joint.assign(N, -1);

  std::vector<StageConstraints> points(N + 1);
  for (std::size_t i = 0; i <= N; ++i) {
    points[i] = stageConstraints(path, grid[i]);
    out.x_max_velocity[i] = points[i].x_max;
  }
  const bool interpolate = options_.discretization == Discretization::kInterpolation;
  std::vector<StageRows> stages(N);
  for (std::size_t i = 0; i < N; ++i)
    stages[i] = stageRows(points[i], interpolate ? &points[i + 1] : nullptr, grid[i + 1] - grid[i]);

  // ---- 1. Backward pass: controllable sets.
  out.k_lower[N] = options_.x_end;
  out.k_upper[N] = options_.x_end;
  std::array<HalfPlane, 8 * kNumJoints + 2> planes;
  for (std::size_t i = N; i-- > 0;) {
    const double delta = grid[i + 1] - grid[i];
    const double two_delta = 2.0 * delta;
    const std::size_t n =
        stageHalfPlanes(stages[i], two_delta, out.k_lower[i + 1], out.k_upper[i + 1], planes);
    const double x_box = std::min(points[i].x_max, kXBox);
    // |u| <= (x_box + max K_{i+1}) / (2 Delta) already follows from the K_{i+1} rows; the box is
    // a little wider so that it never binds.
    const double u_box = 2.0 * (x_box + out.k_upper[i + 1]) / two_delta + 1.0;
    const Eigen::Vector2d lo(-u_box, 0.0);
    const Eigen::Vector2d hi(u_box, x_box);
    const std::span<const HalfPlane> rows(planes.data(), n);
    const Lp2dResult upper = solveLp2d({0.0, 1.0}, rows, lo, hi, kLpTolerance);
    const Lp2dResult lower = solveLp2d({0.0, -1.0}, rows, lo, hi, kLpTolerance);
    if (!upper.feasible || !lower.feasible) {
      out.status = ToppraStatus::kInfeasibleStage;
      out.failed_stage = static_cast<int>(i);
      return out;
    }
    out.k_upper[i] = std::max(upper.y.y(), 0.0);
    out.k_lower[i] = std::clamp(lower.y.y(), 0.0, out.k_upper[i]);
  }

  // ---- 2. Forward pass: greedy maximal u.
  const double tol = 1e-9 * std::max(1.0, out.k_upper[0]);
  if (options_.x_start > out.k_upper[0] + tol || options_.x_start < out.k_lower[0] - tol) {
    out.status = ToppraStatus::kStartNotControllable;
    out.failed_stage = 0;
    return out;
  }
  double x = std::clamp(options_.x_start, out.k_lower[0], out.k_upper[0]);
  out.x[0] = x;
  for (std::size_t i = 0; i < N; ++i) {
    x = std::clamp(x, out.k_lower[i], out.k_upper[i]);
    out.x[i] = x;
    const double two_delta = 2.0 * (grid[i + 1] - grid[i]);
    double u_hi = (out.k_upper[i + 1] - x) / two_delta;
    double u_lo = (out.k_lower[i + 1] - x) / two_delta;
    ActiveConstraint why = ActiveConstraint::kControllableSet;
    int joint = -1;
    for (const ConstraintRow& r : stages[i].active()) {
      if (std::abs(r.a) <= kTinyDerivative) continue;  // u-independent: holds by K_i
      const double from_upper = (r.upper - r.b * x) / r.a;
      const double from_lower = (r.lower - r.b * x) / r.a;
      const double ub = r.a > 0.0 ? from_upper : from_lower;
      const double lb = r.a > 0.0 ? from_lower : from_upper;
      if (ub < u_hi) {
        u_hi = ub;
        why = r.kind;
        joint = r.joint;
      }
      u_lo = std::max(u_lo, lb);
    }
    // x is in K_i, so a non-empty interval is guaranteed up to round-off; count real gaps.
    if (u_lo - u_hi > 1e-9 * std::max(1.0, std::abs(u_hi))) ++out.forward_pass_repairs;
    if (x >= points[i].x_max * (1.0 - 1e-9)) {
      why = ActiveConstraint::kVelocity;
      joint = -1;
    }
    out.active[i] = why;
    out.active_joint[i] = joint;
    x = std::clamp(x + two_delta * u_hi, out.k_lower[i + 1], out.k_upper[i + 1]);
  }
  out.x[N] = x;

  // ---- 3. Timing, and u consistent with the final x values.
  // x below round-off of the profile's scale is a stop (x = 0). On a coarse grid the greedy pass
  // can reach x ~ 1e-16 at an interior point; two such points in a row would otherwise give a
  // finite but absurd stage time (1e7 s) instead of the honest answer, kStalled.
  const double x_zero = 1e-12 * std::max(1.0, *std::max_element(out.x.begin(), out.x.end()));
  for (double& xi : out.x) {
    if (xi < x_zero) xi = 0.0;
  }
  for (std::size_t i = 0; i < N; ++i) {
    const double delta = grid[i + 1] - grid[i];
    const double speed_sum = std::sqrt(out.x[i]) + std::sqrt(out.x[i + 1]);
    if (!(speed_sum > 0.0)) {
      out.status = ToppraStatus::kStalled;
      out.failed_stage = static_cast<int>(i);
      return out;
    }
    out.u[i] = (out.x[i + 1] - out.x[i]) / (2.0 * delta);
    out.t[i + 1] = out.t[i] + 2.0 * delta / speed_sum;
  }
  out.status = ToppraStatus::kSuccess;
  return out;
}

}  // namespace amc::trajectory
