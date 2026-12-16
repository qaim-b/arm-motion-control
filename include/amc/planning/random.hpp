#pragma once
// Portable seeded random numbers for the planners (M3).
//
// SplitMix64 (Steele, Lea, Flood 2014): a 64-bit state advanced by a fixed odd constant and
// scrambled by two multiply-xorshift rounds. Its output is fully specified here, and so is the
// mapping to [0, 1), so a planner seeded with the same value makes the same choices with every
// compiler and standard library (std::uniform_real_distribution is implementation-defined).

#include <cstdint>

#include <amc/core/types.hpp>

namespace amc::planning {

class Random {
 public:
  explicit Random(std::uint64_t seed) noexcept : state_(seed) {}

  [[nodiscard]] std::uint64_t next() noexcept {
    std::uint64_t z = (state_ += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31U);
  }
  /// Uniform in [0, 1).
  [[nodiscard]] double unit() noexcept { return static_cast<double>(next() >> 11U) * 0x1.0p-53; }
  [[nodiscard]] double uniform(double lo, double hi) noexcept { return lo + (hi - lo) * unit(); }
  /// Uniform integer in [0, n), n > 0.
  [[nodiscard]] int index(int n) noexcept {
    const auto i = static_cast<int>(unit() * static_cast<double>(n));
    return i < n ? i : n - 1;
  }
  /// Uniform in the box [lo, hi] (one draw per joint, in joint order).
  [[nodiscard]] JointVector uniform(const JointVector& lo, const JointVector& hi) noexcept {
    JointVector q;
    for (int j = 0; j < kNumJoints; ++j)
      q[j] = uniform(lo[j], hi[j]);
    return q;
  }

 private:
  std::uint64_t state_;
};

/// Mix several values into one seed (for per-segment / per-attempt seeds).
[[nodiscard]] inline std::uint64_t mixSeed(std::uint64_t a, std::uint64_t b) noexcept {
  Random r(a ^ (b * 0xD1B54A32D192ED03ULL + 0x8CB92BA72F3D8DD7ULL));
  return r.next();
}

}  // namespace amc::planning
