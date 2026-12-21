#pragma once
// M2 acceptance checks, shared by the GoogleTest suite and bench/m2_acceptance.
//
// References for the distance check:
//   * MuJoCo 4.1's own mj_geomDistance on sphere / capsule / box geoms (its collision functions
//     are references in tests only, never called by core code);
//   * an independent brute-force reference: golden-section minimisation of convex 1D
//     distance functions (point-segment, segment-segment, segment-box; box-box as the minimum
//     over the 24 box edges), written without any of src/collision.

#include <array>
#include <cstdint>
#include <memory>
#include <random>
#include <string>

#include <mujoco/mujoco.h>

#include <amc/collision/shapes.hpp>
#include <amc/core/types.hpp>

namespace amc::testing {

/// Random shape pairs (portable stream: mt19937_64 + fixed mappings). Sizes: sphere radius
/// 0.02-0.2 m; capsule radius 0.02-0.15 m, half-length 0-0.3 m; box half extents 0.02-0.3 m.
/// Centres uniform in a 1 m cube, orientations uniform on SO(3). Each pair type (6 of them)
/// is equally likely.
class ShapePairSampler {
 public:
  explicit ShapePairSampler(std::uint64_t seed) : engine_(seed) {}
  struct Pair {
    collision::Shape a;
    collision::Shape b;
    int type = 0;  ///< 0 SS, 1 SC, 2 SB, 3 CC, 4 CB, 5 BB
  };
  [[nodiscard]] Pair sample();
  [[nodiscard]] collision::Shape sampleShape(collision::ShapeType type);
  [[nodiscard]] double unit() { return static_cast<double>(engine_() >> 11U) * 0x1.0p-53; }
  [[nodiscard]] double uniform(double lo, double hi) { return lo + (hi - lo) * unit(); }
  [[nodiscard]] Matrix3 rotation();

 private:
  std::mt19937_64 engine_;
};

inline constexpr std::array<const char*, 6> kPairTypeNames{
    "sphere-sphere", "sphere-capsule", "sphere-box", "capsule-capsule", "capsule-box", "box-box"};

/// mj_geomDistance on a small model with one sphere, capsule and box per side. Geom sizes and
/// poses are written into the model/data before each query.
class MujocoDistance {
 public:
  MujocoDistance();
  /// Signed distance from MuJoCo (negative: penetration depth). distmax = 10 m.
  [[nodiscard]] double distance(const collision::Shape& a, const collision::Shape& b);

 private:
  int setGeom(int side, const collision::Shape& s);
  struct ModelDeleter {
    void operator()(mjModel* m) const noexcept { mj_deleteModel(m); }
  };
  struct DataDeleter {
    void operator()(mjData* d) const noexcept { mj_deleteData(d); }
  };
  std::unique_ptr<mjModel, ModelDeleter> model_;
  std::unique_ptr<mjData, DataDeleter> data_;
  std::array<std::array<int, 3>, 2> geom_{};  // [side][sphere, capsule, box]
};

/// Brute-force reference distance (separated pairs exact to ~1e-12 m; overlapping cores give
/// -(r_a + r_b), as our convention).
[[nodiscard]] double bruteForceDistance(const collision::Shape& a, const collision::Shape& b);

struct DistanceTypeStats {
  long pairs = 0;
  long separated = 0;                      ///< MuJoCo distance > 0
  double max_error_vs_mujoco = 0;          ///< over pairs MuJoCo reports separated
  double max_error_vs_brute = 0;           ///< over pairs the brute force reports separated
  long decided = 0;                        ///< pairs with |MuJoCo distance| > 1 mm
  long agree = 0;                          ///< ... where our yes/no (d <= 0) matches MuJoCo's
  double max_error_overlapping_round = 0;  ///< info: penetrating pairs where ours is exact
};

struct DistanceCheck {
  long samples = 0;
  std::array<DistanceTypeStats, 6> by_type{};
  DistanceTypeStats total;
  double distance_tolerance = 1e-4;
  double decision_band = 1e-3;
  double required_agreement = 0.9999;
  [[nodiscard]] double agreement() const {
    return total.decided > 0 ? static_cast<double>(total.agree) / static_cast<double>(total.decided)
                             : 0.0;
  }
  [[nodiscard]] bool distancePass() const {
    return samples > 0 && total.max_error_vs_mujoco <= distance_tolerance;
  }
  [[nodiscard]] bool agreementPass() const { return agreement() >= required_agreement; }
  [[nodiscard]] bool pass() const { return distancePass() && agreementPass(); }
};

[[nodiscard]] DistanceCheck checkDistances(long samples, std::uint64_t seed);
[[nodiscard]] std::string toJson(const DistanceCheck& c);

}  // namespace amc::testing
