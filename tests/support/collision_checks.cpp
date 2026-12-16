#include "collision_checks.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <sstream>
#include <stdexcept>

#include <amc/collision/distance.hpp>

namespace amc::testing {

using collision::Shape;
using collision::ShapeType;

// ---------------------------------------------------------------- sampler
Matrix3 ShapePairSampler::rotation() {
  // Shoemake's uniform random quaternion; one draw per statement (portable order).
  const double u1 = unit();
  const double u2 = unit();
  const double u3 = unit();
  const double a = std::sqrt(1.0 - u1);
  const double b = std::sqrt(u1);
  const Eigen::Quaterniond q(b * std::cos(kTwoPi * u3), a * std::sin(kTwoPi * u2),
                             a * std::cos(kTwoPi * u2), b * std::sin(kTwoPi * u3));
  return q.normalized().toRotationMatrix();
}

Shape ShapePairSampler::sampleShape(ShapeType type) {
  const double x = uniform(-0.5, 0.5);
  const double y = uniform(-0.5, 0.5);
  const double z = uniform(-0.5, 0.5);
  const Vector3 c(x, y, z);
  const Matrix3 R = rotation();
  switch (type) {
    case ShapeType::kSphere:
      return Shape::sphere(c, uniform(0.02, 0.2));
    case ShapeType::kCapsule: {
      const double r = uniform(0.02, 0.15);
      const double h = uniform(0.0, 0.3);
      return Shape::capsule(c - h * R.col(2), c + h * R.col(2), r);
    }
    case ShapeType::kBox:
    default: {
      const double hx = uniform(0.02, 0.3);
      const double hy = uniform(0.02, 0.3);
      const double hz = uniform(0.02, 0.3);
      Pose T = Pose::Identity();
      T.linear() = R;
      T.translation() = c;
      return Shape::box(T, Vector3(hx, hy, hz));
    }
  }
}

ShapePairSampler::Pair ShapePairSampler::sample() {
  static constexpr std::array<std::array<ShapeType, 2>, 6> kTypes{{
      {ShapeType::kSphere, ShapeType::kSphere},
      {ShapeType::kSphere, ShapeType::kCapsule},
      {ShapeType::kSphere, ShapeType::kBox},
      {ShapeType::kCapsule, ShapeType::kCapsule},
      {ShapeType::kCapsule, ShapeType::kBox},
      {ShapeType::kBox, ShapeType::kBox},
  }};
  Pair p;
  p.type = std::min(5, static_cast<int>(unit() * 6.0));
  p.a = sampleShape(kTypes[static_cast<std::size_t>(p.type)][0]);
  p.b = sampleShape(kTypes[static_cast<std::size_t>(p.type)][1]);
  return p;
}

// ---------------------------------------------------------------- MuJoCo reference
namespace {

constexpr const char* kPairXml = R"(
<mujoco>
  <worldbody>
    <body name="a" mocap="true">
      <geom name="a_sphere" type="sphere" size="0.1"/>
      <geom name="a_capsule" type="capsule" size="0.1 0.1"/>
      <geom name="a_box" type="box" size="0.1 0.1 0.1"/>
    </body>
    <body name="b" mocap="true" pos="1 0 0">
      <geom name="b_sphere" type="sphere" size="0.1"/>
      <geom name="b_capsule" type="capsule" size="0.1 0.1"/>
      <geom name="b_box" type="box" size="0.1 0.1 0.1"/>
    </body>
  </worldbody>
</mujoco>)";

}  // namespace

MujocoDistance::MujocoDistance() {
  std::array<char, 1024> error{};
  mjSpec* spec = mj_parseXMLString(kPairXml, nullptr, error.data(), static_cast<int>(error.size()));
  if (spec == nullptr) throw std::runtime_error(std::string("MujocoDistance: ") + error.data());
  model_.reset(mj_compile(spec, nullptr));
  mj_deleteSpec(spec);
  if (!model_) throw std::runtime_error("MujocoDistance: compile failed");
  data_.reset(mj_makeData(model_.get()));
  const std::array<const char*, 3> kinds{"sphere", "capsule", "box"};
  for (int side = 0; side < 2; ++side) {
    for (std::size_t k = 0; k < 3; ++k) {
      const std::string name = std::string(side == 0 ? "a_" : "b_") + kinds[k];
      const int id = mj_name2id(model_.get(), mjOBJ_GEOM, name.c_str());
      if (id < 0) throw std::runtime_error("MujocoDistance: missing geom " + name);
      geom_[static_cast<std::size_t>(side)][k] = id;
    }
  }
}

int MujocoDistance::setGeom(int side, const Shape& s) {
  const int g = geom_[static_cast<std::size_t>(side)][static_cast<std::size_t>(s.type)];
  mjModel* m = model_.get();
  mjData* d = data_.get();
  Matrix3 R = Matrix3::Identity();
  Vector3 center = s.p0;
  switch (s.type) {
    case ShapeType::kSphere:
      m->geom_size[3 * g] = s.radius;
      m->geom_rbound[g] = s.radius;
      break;
    case ShapeType::kCapsule: {
      const Vector3 axis = s.p1 - s.p0;
      const double half = 0.5 * axis.norm();
      center = 0.5 * (s.p0 + s.p1);
      // Any frame whose z is the capsule axis.
      const Vector3 z = half > 0 ? Vector3(axis.normalized()) : Vector3::UnitZ();
      const Vector3 x = z.unitOrthogonal();
      R.col(0) = x;
      R.col(1) = z.cross(x);
      R.col(2) = z;
      m->geom_size[3 * g] = s.radius;
      m->geom_size[3 * g + 1] = half;
      m->geom_rbound[g] = s.radius + half;
      break;
    }
    case ShapeType::kBox:
      R = s.R;
      for (int k = 0; k < 3; ++k)
        m->geom_size[3 * g + k] = s.half[k];
      m->geom_rbound[g] = s.half.norm();
      break;
  }
  for (int k = 0; k < 3; ++k) {
    d->geom_xpos[3 * g + k] = center[k];
    for (int c = 0; c < 3; ++c)
      d->geom_xmat[9 * g + 3 * k + c] = R(k, c);  // row-major
  }
  return g;
}

double MujocoDistance::distance(const Shape& a, const Shape& b) {
  const int ga = setGeom(0, a);
  const int gb = setGeom(1, b);
  return mj_geomDistance(model_.get(), data_.get(), ga, gb, 10.0, nullptr);
}

// ---------------------------------------------------------------- brute force
namespace {

// Minimum of a convex (unimodal) function on [0, 1] by golden-section search.
double goldenMin(const std::function<double(double)>& f) {
  constexpr double kInvPhi = 0.6180339887498949;
  double lo = 0.0;
  double hi = 1.0;
  double x1 = hi - kInvPhi * (hi - lo);
  double x2 = lo + kInvPhi * (hi - lo);
  double f1 = f(x1);
  double f2 = f(x2);
  for (int i = 0; i < 90; ++i) {
    if (f1 <= f2) {
      hi = x2;
      x2 = x1;
      f2 = f1;
      x1 = hi - kInvPhi * (hi - lo);
      f1 = f(x1);
    } else {
      lo = x1;
      x1 = x2;
      f1 = f2;
      x2 = lo + kInvPhi * (hi - lo);
      f2 = f(x2);
    }
  }
  return std::min({f1, f2, f(0.0), f(1.0)});
}

double bfPointSegment(const Vector3& p, const Vector3& a, const Vector3& b) {
  return goldenMin([&](double t) { return (p - (a + t * (b - a))).norm(); });
}

double bfSegmentSegment(const Vector3& a0, const Vector3& a1, const Vector3& b0,
                        const Vector3& b1) {
  return goldenMin([&](double s) { return bfPointSegment(a0 + s * (a1 - a0), b0, b1); });
}

double bfPointBox(const Vector3& p, const Shape& box) {
  const Vector3 local = box.R.transpose() * (p - box.p0);
  double sum = 0.0;
  for (int k = 0; k < 3; ++k) {
    const double excess = std::max(std::abs(local[k]) - box.half[k], 0.0);
    sum += excess * excess;
  }
  return std::sqrt(sum);
}

double bfSegmentBox(const Vector3& a, const Vector3& b, const Shape& box) {
  return goldenMin([&](double s) { return bfPointBox(a + s * (b - a), box); });
}

double bfBoxBox(const Shape& A, const Shape& B) {
  double best = std::numeric_limits<double>::infinity();
  for (int pass = 0; pass < 2; ++pass) {
    const Shape& X = pass == 0 ? A : B;
    const Shape& Y = pass == 0 ? B : A;
    for (int axis = 0; axis < 3; ++axis) {
      const int u = (axis + 1) % 3;
      const int v = (axis + 2) % 3;
      for (int corner = 0; corner < 4; ++corner) {
        Vector3 local = Vector3::Zero();
        local[u] = (corner & 1) != 0 ? X.half[u] : -X.half[u];
        local[v] = (corner & 2) != 0 ? X.half[v] : -X.half[v];
        local[axis] = -X.half[axis];
        const Vector3 e0 = X.p0 + X.R * local;
        local[axis] = X.half[axis];
        const Vector3 e1 = X.p0 + X.R * local;
        best = std::min(best, bfSegmentBox(e0, e1, Y));
      }
    }
  }
  return best;
}

}  // namespace

double bruteForceDistance(const Shape& a, const Shape& b) {
  const bool box_a = a.type == ShapeType::kBox;
  const bool box_b = b.type == ShapeType::kBox;
  double core = 0.0;
  if (!box_a && !box_b) {
    core = bfSegmentSegment(a.p0, a.p1, b.p0, b.p1);
  } else if (box_a && box_b) {
    core = bfBoxBox(a, b);
  } else {
    const Shape& round = box_a ? b : a;
    const Shape& box = box_a ? a : b;
    core = bfSegmentBox(round.p0, round.p1, box);
  }
  return core - a.radius - b.radius;
}

// ---------------------------------------------------------------- the check
DistanceCheck checkDistances(long samples, std::uint64_t seed) {
  DistanceCheck check;
  check.samples = samples;
  ShapePairSampler sampler(seed);
  MujocoDistance mujoco;
  const auto accumulate = [&](DistanceTypeStats& s, double ours, double mj, double bf,
                              bool core_separated) {
    ++s.pairs;
    if (mj > 0.0) {
      ++s.separated;
      s.max_error_vs_mujoco = std::max(s.max_error_vs_mujoco, std::abs(ours - mj));
    } else if (core_separated) {
      s.max_error_overlapping_round = std::max(s.max_error_overlapping_round, std::abs(ours - mj));
    }
    if (bf > 0.0) s.max_error_vs_brute = std::max(s.max_error_vs_brute, std::abs(ours - bf));
    if (std::abs(mj) > check.decision_band) {
      ++s.decided;
      if ((ours <= 0.0) == (mj <= 0.0)) ++s.agree;
    }
  };
  for (long n = 0; n < samples; ++n) {
    const ShapePairSampler::Pair p = sampler.sample();
    const double ours = collision::distance(p.a, p.b).distance;
    const double mj = mujoco.distance(p.a, p.b);
    const double bf = bruteForceDistance(p.a, p.b);
    // Our negative values are exact when the cores are apart and the pair is not box-box
    // (box-box cores have no radius): see distance.hpp.
    const bool exact_negative = p.type != 5 && ours + p.a.radius + p.b.radius > 1e-9;
    accumulate(check.by_type[static_cast<std::size_t>(p.type)], ours, mj, bf, exact_negative);
    accumulate(check.total, ours, mj, bf, exact_negative);
  }
  return check;
}

std::string toJson(const DistanceCheck& c) {
  std::ostringstream o;
  o.precision(6);
  const auto stats = [&](const DistanceTypeStats& s) {
    std::ostringstream t;
    t.precision(6);
    t << "{\"pairs\": " << s.pairs << ", \"separated_per_mujoco\": " << s.separated
      << ", \"max_error_vs_mujoco_m\": " << s.max_error_vs_mujoco
      << ", \"max_error_vs_brute_force_m\": " << s.max_error_vs_brute
      << ", \"decided_pairs_abs_d_gt_1mm\": " << s.decided << ", \"yes_no_agree\": " << s.agree
      << ", \"max_error_penetrating_exact_cases_m\": " << s.max_error_overlapping_round << "}";
    return t.str();
  };
  o << "{\"samples\": " << c.samples << ", \"distance_tolerance_m\": " << c.distance_tolerance
    << ", \"decision_band_m\": " << c.decision_band
    << ", \"required_agreement\": " << c.required_agreement << ", \"agreement\": " << c.agreement()
    << ", \"distance_pass\": " << (c.distancePass() ? "true" : "false")
    << ", \"agreement_pass\": " << (c.agreementPass() ? "true" : "false")
    << ", \"total\": " << stats(c.total) << ", \"by_type\": {";
  for (std::size_t i = 0; i < c.by_type.size(); ++i) {
    o << (i == 0 ? "" : ", ") << "\"" << kPairTypeNames[i] << "\": " << stats(c.by_type[i]);
  }
  o << "}}";
  return o.str();
}

}  // namespace amc::testing
