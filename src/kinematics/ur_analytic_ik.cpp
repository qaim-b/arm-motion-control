#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <amc/core/so3.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/kinematics/ur_analytic_ik.hpp>

namespace amc {
namespace {

constexpr double kStructureTol = 1e-6;  // structure checks in the constructor (unit vectors, m)
constexpr double kReachTol = 1e-9;      // slack before declaring a target unreachable
constexpr double kShoulderTol = 1e-9;   // |x1(W)| (m) below which the shoulder is singular
constexpr double kWristTol = 1e-9;      // |sin q5| below which the wrist is singular
constexpr double kElbowTol = 1e-7;      // |sin(elbow)| below which the elbow is singular (acos
                                        // near +-1 only resolves the angle to ~sqrt(eps))

[[noreturn]] void notUr(const std::string& what) {
  throw std::invalid_argument("UrAnalyticIk: model is not UR-like: " + what);
}

double signOf(double v) noexcept {
  return v >= 0.0 ? 1.0 : -1.0;
}

// Rz(-q1) applied to a vector, given c = cos q1, s = sin q1.
Vector3 rotZInverse(double c, double s, const Vector3& v) noexcept {
  return {c * v.x() + s * v.y(), -s * v.x() + c * v.y(), v.z()};
}

}  // namespace

std::string toString(const IkBranch& branch) {
  std::string out = branch.shoulder == ShoulderBranch::kLeft ? "shoulder=left" : "shoulder=right";
  out += branch.elbow == ElbowBranch::kUp ? " elbow=up" : " elbow=down";
  out += branch.wrist == WristBranch::kNoFlip ? " wrist=noflip" : " wrist=flip";
  return out;
}

UrAnalyticIk::UrAnalyticIk(const RobotModel& model) : model_(&model) {
  FkResult fk;
  forwardKinematics(model, JointVector::Zero(), fk);
  std::array<Vector3, kNumJoints> axis;
  std::array<Vector3, kNumJoints> point;
  jointAxesWorld(model, fk, axis, point);

  // Canonical frame C: z along joint 1, y along joint 2, origin on joint 1 at the base origin's
  // height (so that d1 matches the UR DH table).
  const Vector3 z = axis[0];
  if (std::abs(axis[1].dot(z)) > kStructureTol) notUr("joint 2 is not perpendicular to joint 1");
  const Vector3 y = (axis[1] - axis[1].dot(z) * z).normalized();
  const Vector3 x = y.cross(z);
  const Vector3 base_origin = model.worldTBase().translation();
  const Vector3 origin = point[0] + (base_origin - point[0]).dot(z) * z;
  world_T_c_.linear().col(0) = x;
  world_T_c_.linear().col(1) = y;
  world_T_c_.linear().col(2) = z;
  world_T_c_.translation() = origin;
  c_T_world_ = world_T_c_.inverse();

  std::array<Vector3, kNumJoints> w;  // axes in C
  std::array<Vector3, kNumJoints> p;  // axis points in C
  for (std::size_t i = 0; i < static_cast<std::size_t>(kNumJoints); ++i) {
    w[i] = c_T_world_.linear() * axis[i];
    p[i] = c_T_world_ * point[i];
  }
  const auto parallelTo = [](const Vector3& a, const Vector3& unit) {
    return a.cross(unit).norm() < kStructureTol;
  };
  const Vector3 ey = Vector3::UnitY();
  const Vector3 ez = Vector3::UnitZ();
  if (!parallelTo(w[2], ey) || !parallelTo(w[3], ey)) notUr("joints 2, 3, 4 are not parallel");
  if (!parallelTo(w[4], ez)) notUr("joint 5 is not parallel to joint 1 at q = 0");
  if (!parallelTo(w[5], ey)) notUr("joint 6 is not parallel to joint 2 at q = 0");
  sign_ = {1.0, 1.0, signOf(w[2].y()), signOf(w[3].y()), signOf(w[4].z()), signOf(w[5].y())};

  // Axes parallel to y are lines (x, z) = const; axis 5 (parallel to z) is (x, y) = const.
  const double x4 = p[3].x();
  const double z4 = p[3].z();
  const double x5 = p[4].x();
  const double y5 = p[4].y();
  const double x6 = p[5].x();
  const double z6 = p[5].z();
  if (std::abs(x4 - x5) > kStructureTol) notUr("joint 5 does not intersect joint 4");
  if (std::abs(x6 - x5) > kStructureTol) notUr("joint 6 does not intersect joint 5");

  u2_ = {p[1].z(), p[1].x()};
  l1_ = std::complex<double>(p[2].z(), p[2].x()) - u2_;
  l2_ = std::complex<double>(z4, x4) - std::complex<double>(p[2].z(), p[2].x());
  if (std::abs(l1_) < kStructureTol || std::abs(l2_) < kStructureTol) {
    notUr("zero-length upper arm or forearm");
  }
  delta_ = std::arg(std::conj(l1_) * l2_);
  d4_ = y5;
  dz45_ = z6 - z4;

  const Pose c_T_tip0 = c_T_world_ * fk.link[kNumJoints - 1];
  r_tip0_ = c_T_tip0.linear();
  const Vector3 w0(x5, y5, z6);  // intersection of axes 5 and 6 at q = 0
  w_in_tip_ = c_T_tip0.inverse() * w0;

  const Vector3 flange0 = c_T_world_ * fk.flange.translation();
  geometry_.d1 = p[1].z();
  geometry_.a2 = std::abs(l1_);
  geometry_.a3 = std::abs(l2_);
  geometry_.d4 = y5;
  geometry_.d5 = std::abs(dz45_);
  geometry_.d6 = (flange0 - w0).norm();
}

IkBranch UrAnalyticIk::branchFromSigns(int s, int e, int w) const noexcept {
  IkBranch b;
  b.shoulder = (s * d4_ > 0.0) ? ShoulderBranch::kLeft : ShoulderBranch::kRight;
  b.elbow = (e * s > 0) ? ElbowBranch::kUp : ElbowBranch::kDown;
  b.wrist = (w > 0) ? WristBranch::kNoFlip : WristBranch::kFlip;
  return b;
}

IkSolutions UrAnalyticIk::solve(const Pose& world_T_tool,
                                const UrIkOptions& options) const noexcept {
  IkSolutions out;
  const Pose world_T_tip = world_T_tool * model_->tipTTool().inverse();
  const Pose T = c_T_world_ * world_T_tip;  // C_T_tip (target)
  const Matrix3 R_target = T.linear() * r_tip0_.transpose();
  const Vector3 W = T * w_in_tip_;

  // Step 1: q1. In link-1 coordinates W = (x1, d4, z): x1 = +-sqrt(rho^2 - d4^2).
  const double rho2 = W.x() * W.x() + W.y() * W.y();
  const double r2 = rho2 - d4_ * d4_;
  if (r2 < -kReachTol) return out;  // W inside the cylinder of radius |d4| around joint 1
  const double r_perp = std::sqrt(std::max(r2, 0.0));
  const bool shoulder_singular = r_perp < kShoulderTol;
  const double phi_w = std::atan2(W.y(), W.x());

  const int shoulder_count = shoulder_singular ? 1 : 2;
  for (int is = 0; is < shoulder_count; ++is) {
    const int s = (is == 0) ? 1 : -1;
    const double q1 = phi_w - std::atan2(d4_, s * r_perp);
    const double c1 = std::cos(q1);
    const double s1 = std::sin(q1);
    const Vector3 W1 = rotZInverse(c1, s1, W);

    // Step 2: Y-Z-Y decomposition N = Ry(alpha) Rz(beta) Ry(gamma).
    Matrix3 N;
    for (int col = 0; col < 3; ++col)
      N.col(col) = rotZInverse(c1, s1, R_target.col(col));
    const double sin_beta = 0.5 * (std::hypot(N(1, 0), N(1, 2)) + std::hypot(N(0, 1), N(2, 1)));
    const double cos_beta = N(1, 1);
    const bool wrist_singular = sin_beta < kWristTol;

    const int wrist_count = wrist_singular ? 1 : 2;
    for (int iw = 0; iw < wrist_count; ++iw) {
      const int wsign = (iw == 0) ? 1 : -1;
      double alpha = 0;
      double beta = 0;
      double gamma = 0;
      if (!wrist_singular) {
        beta = std::atan2(wsign * sin_beta, cos_beta);
        gamma = std::atan2(wsign * N(1, 2), wsign * N(1, 0));
        alpha = std::atan2(wsign * N(2, 1), -wsign * N(0, 1));
      } else {
        // N = Ry(alpha + gamma) (beta = 0) or Ry(alpha - gamma) Rz(pi) (beta = pi).
        gamma = sign_[5] * options.wrist_singular_q6;
        if (cos_beta > 0.0) {
          beta = std::atan2(sin_beta, cos_beta);
          alpha = std::atan2(N(0, 2), N(0, 0)) - gamma;
        } else {
          beta = std::atan2(sin_beta, cos_beta);
          alpha = std::atan2(N(0, 2), -N(0, 0)) + gamma;
        }
      }

      // Step 3: point on axis 4 where axis 5 meets it, in link-1 x-z plane, then planar 2R.
      const double ux = W1.x() - dz45_ * std::sin(alpha);
      const double uz = W1.z() - dz45_ * std::cos(alpha);
      const std::complex<double> D = std::complex<double>(uz, ux) - u2_;
      const double a2 = geometry_.a2;
      const double a3 = geometry_.a3;
      double c_el = (std::norm(D) - a2 * a2 - a3 * a3) / (2.0 * a2 * a3);
      if (c_el > 1.0 + kReachTol || c_el < -1.0 - kReachTol) continue;  // out of reach
      c_el = std::clamp(c_el, -1.0, 1.0);
      const double s_el = std::sqrt(std::max(0.0, 1.0 - c_el * c_el));
      const bool elbow_singular = s_el < kElbowTol;

      const int elbow_count = elbow_singular ? 1 : 2;
      for (int ie = 0; ie < elbow_count; ++ie) {
        const int esign = (ie == 0) ? 1 : -1;
        const double phi = std::atan2(esign * s_el, c_el);  // elbow angle theta3 + delta
        const double theta3 = phi - delta_;
        const std::complex<double> K = l1_ + std::polar(1.0, theta3) * l2_;
        const double q2 = std::arg(D) - std::arg(K);

        IkSolution& sol = out.solution[static_cast<std::size_t>(out.count++)];
        sol.q << q1, q2, sign_[2] * theta3, sign_[3] * (alpha - q2 - theta3), sign_[4] * beta,
            sign_[5] * gamma;
        sol.branch = branchFromSigns(s, esign, wsign);
        sol.singular = static_cast<std::uint8_t>((wrist_singular ? kWristSingular : 0U) |
                                                 (elbow_singular ? kElbowSingular : 0U) |
                                                 (shoulder_singular ? kShoulderSingular : 0U));
        sol.within_limits = true;
        for (int j = 0; j < kNumJoints; ++j) {
          double v = wrapToPi(sol.q[j]);
          const Link& link = model_->link(j);
          if (v < link.lower) v += kTwoPi;
          if (v > link.upper) v -= kTwoPi;
          if (v < link.lower || v > link.upper) sol.within_limits = false;
          sol.q[j] = v;
        }
      }
    }
  }
  return out;
}

double UrAnalyticIk::wristPointX1(const JointVector& q) const noexcept {
  const double theta3 = sign_[2] * q[2];
  const double alpha = q[1] + theta3 + sign_[3] * q[3];
  const std::complex<double> p45 =
      u2_ + std::polar(1.0, q[1]) * (l1_ + std::polar(1.0, theta3) * l2_);
  return p45.imag() + dz45_ * std::sin(alpha);
}

IkBranch UrAnalyticIk::branchOf(const JointVector& q) const noexcept {
  const int s = wristPointX1(q) >= 0.0 ? 1 : -1;
  const int e = std::sin(sign_[2] * q[2] + delta_) >= 0.0 ? 1 : -1;
  const int w = std::sin(sign_[4] * q[4]) >= 0.0 ? 1 : -1;
  return branchFromSigns(s, e, w);
}

UrSingularityMeasures UrAnalyticIk::singularity(const JointVector& q) const noexcept {
  UrSingularityMeasures m;
  m.wrist = std::abs(std::sin(q[4]));
  m.elbow = std::abs(std::sin(sign_[2] * q[2] + delta_));
  m.shoulder = std::abs(wristPointX1(q));
  return m;
}

JointVector nearestEquivalent(const RobotModel& model, const JointVector& q,
                              const JointVector& reference) noexcept {
  JointVector out = q;
  for (int j = 0; j < kNumJoints; ++j) {
    const Link& link = model.link(j);
    double best = q[j];
    double best_dist = std::numeric_limits<double>::infinity();
    for (int k = -2; k <= 2; ++k) {
      const double v = q[j] + static_cast<double>(k) * kTwoPi;
      if (v < link.lower || v > link.upper) continue;
      const double dist = std::abs(v - reference[j]);
      if (dist < best_dist) {
        best_dist = dist;
        best = v;
      }
    }
    out[j] = best;
  }
  return out;
}

}  // namespace amc
