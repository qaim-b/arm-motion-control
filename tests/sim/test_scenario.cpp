#include <random>

#include <gtest/gtest.h>

#include <amc/sim/scenario.hpp>

namespace amc::sim {
namespace {

CellGeometry testCell() {
  // Matches models/cell.xml (checked against the real file in test_simulation.cpp).
  CellGeometry cell;
  cell.pallet_top.translation() = Vector3(0.5, 0.0, -0.52);
  cell.pallet_half_x = 0.39;
  cell.pallet_half_y = 0.39;
  cell.shoulder_center = Vector3(0.0, 0.0, 0.163);
  return cell;
}

TEST(Scenario, SameSeedGivesIdenticalBoxes) {
  ScenarioConfig config;
  config.seed = 42;
  const Scenario a = generateScenario(config, testCell());
  const Scenario b = generateScenario(config, testCell());
  ASSERT_EQ(a.boxes.size(), b.boxes.size());
  for (std::size_t i = 0; i < a.boxes.size(); ++i) {
    EXPECT_EQ(a.boxes[i].name, b.boxes[i].name);
    EXPECT_EQ(a.boxes[i].size, b.boxes[i].size);  // bitwise identical
    EXPECT_EQ(a.boxes[i].mass, b.boxes[i].mass);
    EXPECT_TRUE(a.boxes[i].pose.isApprox(b.boxes[i].pose, 0.0));
  }
}

// Pins the draw order: box_00's edges and mass are the first four draws of the stream, in the
// order x, y, z, mass. Drawing several values inside one expression (e.g. Vector3(draw(), draw(),
// draw())) has unspecified evaluation order; gcc and clang then built different scenes from the
// same seed. CI runs this under both compilers.
TEST(Scenario, DrawOrderIsFixedSoAllCompilersAgree) {
  ScenarioConfig config;
  config.seed = 42;
  config.n_boxes = 1;
  const Scenario s = generateScenario(config, testCell());
  ASSERT_EQ(s.redraws, 0);
  std::mt19937_64 engine(42);  // fully specified by the standard
  const auto draw = [&engine](double lo, double hi) {
    return lo + (hi - lo) * (static_cast<double>(engine() >> 11U) * 0x1.0p-53);
  };
  const double x = draw(config.min_box_size, config.max_box_size);
  const double y = draw(config.min_box_size, config.max_box_size);
  const double z = draw(config.min_box_size, config.max_box_size);
  const double mass = draw(config.min_box_mass, config.max_box_mass);
  EXPECT_EQ(s.boxes[0].size.x(), x);
  EXPECT_EQ(s.boxes[0].size.y(), y);
  EXPECT_EQ(s.boxes[0].size.z(), z);
  EXPECT_EQ(s.boxes[0].mass, mass);
}

TEST(Scenario, DifferentSeedsDiffer) {
  ScenarioConfig a_config;
  ScenarioConfig b_config;
  a_config.seed = 1;
  b_config.seed = 2;
  const Scenario a = generateScenario(a_config, testCell());
  const Scenario b = generateScenario(b_config, testCell());
  EXPECT_NE(a.boxes[0].size, b.boxes[0].size);
}

TEST(Scenario, BoxesRespectRangesReachAndStacking) {
  for (std::uint64_t seed = 0; seed < 200; ++seed) {
    ScenarioConfig config;
    config.seed = seed;
    const CellGeometry cell = testCell();
    const Scenario s = generateScenario(config, cell);
    ASSERT_EQ(static_cast<int>(s.boxes.size()), config.n_boxes);
    for (const BoxSpec& box : s.boxes) {
      for (int k = 0; k < 3; ++k) {
        EXPECT_GE(box.size[k], config.min_box_size);
        EXPECT_LE(box.size[k], config.max_box_size);
      }
      EXPECT_GE(box.mass, config.min_box_mass);
      EXPECT_LE(box.mass, config.max_box_mass);
      EXPECT_LE((box.topCenter() - cell.shoulder_center).norm(), config.reach) << box.name;
      // Footprint inside the pallet (yaw jitter included, conservatively).
      const Vector3 local = cell.pallet_top.inverse() * box.pose.translation();
      const double half_diag = 0.5 * std::hypot(box.size.x(), box.size.y());
      EXPECT_LE(std::abs(local.x()) + std::min(half_diag, 0.5 * box.size.x() + 0.02),
                cell.pallet_half_x + 1e-9);
    }
    // Each box rests on the one below it in its column.
    for (std::size_t i = 4; i < s.boxes.size(); ++i) {
      const BoxSpec& below = s.boxes[i - 4];
      const BoxSpec& above = s.boxes[i];
      const double gap = (above.pose.translation().z() - 0.5 * above.size.z()) -
                         (below.pose.translation().z() + 0.5 * below.size.z());
      EXPECT_NEAR(gap, 0.0005, 1e-9);
    }
  }
}

TEST(Scenario, RejectsBadConfig) {
  ScenarioConfig config;
  config.n_boxes = 0;
  EXPECT_THROW((void)generateScenario(config, testCell()), std::invalid_argument);
  config.n_boxes = 17;
  EXPECT_THROW((void)generateScenario(config, testCell()), std::invalid_argument);
  config.n_boxes = 4;
  config.min_box_size = 0.4;
  EXPECT_THROW((void)generateScenario(config, testCell()), std::invalid_argument);
}

}  // namespace
}  // namespace amc::sim
