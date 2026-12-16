#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>

#include <amc/sim/scenario.hpp>

#ifndef AMC_MODELS_DIR
#error "AMC_MODELS_DIR must be defined by the build"
#endif

namespace amc::sim {
namespace {

// Uniform doubles from mt19937_64 with a fixed mapping (std::uniform_real_distribution is
// implementation-defined, so it could differ between standard libraries).
class SeededRandom {
 public:
  explicit SeededRandom(std::uint64_t seed) : engine_(seed) {}
  double unit() { return static_cast<double>(engine_() >> 11U) * 0x1.0p-53; }  // [0, 1)
  double uniform(double lo, double hi) { return lo + (hi - lo) * unit(); }

 private:
  std::mt19937_64 engine_;
};

constexpr int kColumns = 4;           // 2 x 2 grid
constexpr double kColumnGap = 0.03;   // m between neighbouring columns at maximum box size
constexpr double kStackGap = 0.0005;  // m dropped onto the box below (settles in a few steps)
constexpr double kYawJitter = 2.0 * kPi / 180.0;
constexpr double kPositionJitter = 0.005;
constexpr int kMaxRedraws = 1000;

}  // namespace

std::string defaultCellXmlPath() {
  return std::string(AMC_MODELS_DIR) + "/cell.xml";
}

Scenario generateScenario(const ScenarioConfig& config, const CellGeometry& cell,
                          const BoxAcceptor& accept) {
  if (config.n_boxes < 1 || config.n_boxes > 4 * kColumns) {
    throw std::invalid_argument("ScenarioConfig: n_boxes must be in 1..16");
  }
  if (!(config.min_box_size > 0.0 && config.min_box_size <= config.max_box_size) ||
      !(config.min_box_mass > 0.0 && config.min_box_mass <= config.max_box_mass)) {
    throw std::invalid_argument("ScenarioConfig: invalid size or mass range");
  }
  const double pitch = config.max_box_size + kColumnGap;
  if (pitch > 2.0 * cell.pallet_half_x || pitch > 2.0 * cell.pallet_half_y) {
    throw std::invalid_argument("ScenarioConfig: boxes do not fit on the pallet");
  }

  Scenario scenario;
  scenario.config = config;
  scenario.cell = cell;
  SeededRandom rng(config.seed);

  std::array<double, kColumns> column_top{};  // height of each column above the pallet top (m)
  for (int i = 0; i < config.n_boxes; ++i) {
    const int column = i % kColumns;
    const int layer = i / kColumns;
    const double cx = (static_cast<double>(column / 2) - 0.5) * pitch;  // pallet frame
    const double cy = (static_cast<double>(column % 2) - 0.5) * pitch;

    BoxSpec box;
    box.name = (i < 10 ? "box_0" : "box_") + std::to_string(i);
    box.column = column;
    box.layer = layer;
    bool placed = false;
    for (int attempt = 0; attempt <= kMaxRedraws; ++attempt) {
      // One draw per statement: the order of evaluation of function arguments is unspecified.
      const double sx = rng.uniform(config.min_box_size, config.max_box_size);
      const double sy = rng.uniform(config.min_box_size, config.max_box_size);
      const double sz = rng.uniform(config.min_box_size, config.max_box_size);
      box.size = Vector3(sx, sy, sz);
      box.mass = rng.uniform(config.min_box_mass, config.max_box_mass);
      const double yaw = rng.uniform(-kYawJitter, kYawJitter);
      const double dx = rng.uniform(-kPositionJitter, kPositionJitter);
      const double dy = rng.uniform(-kPositionJitter, kPositionJitter);
      const double shade = rng.uniform(0.85, 1.1);

      const double z =
          column_top[static_cast<std::size_t>(column)] + kStackGap + 0.5 * box.size.z();
      Pose pallet_T_box = Pose::Identity();
      pallet_T_box.translation() = Vector3(cx + dx, cy + dy, z);
      pallet_T_box.linear() = Eigen::AngleAxisd(yaw, Vector3::UnitZ()).toRotationMatrix();
      box.pose = cell.pallet_top * pallet_T_box;
      box.rgba = {static_cast<float>(std::min(1.0, 0.72 * shade)),
                  static_cast<float>(std::min(1.0, 0.54 * shade)),
                  static_cast<float>(std::min(1.0, 0.33 * shade)), 1.0F};

      const bool in_reach = (box.topCenter() - cell.shoulder_center).norm() <= config.reach;
      if (in_reach && (!accept || accept(box))) {
        placed = true;
        break;
      }
      ++scenario.redraws;
    }
    if (!placed) {
      throw std::runtime_error("generateScenario: cannot place " + box.name +
                               " (out of reach or not accepted after 1000 redraws)");
    }
    column_top[static_cast<std::size_t>(column)] += kStackGap + box.size.z();
    scenario.boxes.push_back(box);
  }
  return scenario;
}

}  // namespace amc::sim
