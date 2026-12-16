#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <amc/sim/scenario.hpp>

namespace amc::sim {
namespace {

// Level frame of a board in models/cell.xml: open towards +x (the robot), so the level's x axis
// (along the width) is world -y and its y axis (towards the front) world +x.
Pose levelTop(double x, double z) {
  Pose top = Pose::Identity();
  top.linear().col(0) = -Vector3::UnitY();
  top.linear().col(1) = Vector3::UnitX();
  top.linear().col(2) = Vector3::UnitZ();
  top.translation() = Vector3(x, 0.0, z);
  return top;
}

CellGeometry testCell() {
  // Matches models/cell.xml (checked against the real file in test_simulation.cpp).
  CellGeometry cell;
  cell.counter = "counter_top";
  cell.counter_top.translation() = Vector3(0.55, 0.17, 0.0);
  cell.staging.translation() = Vector3(0.47, 0.165, 0.0);
  cell.staging_half_x = 0.35;
  cell.staging_half_y = 0.415;
  cell.robot_axis = Vector3::Zero();
  cell.shoulder_center = Vector3(0.0, 0.0, 0.163);
  cell.shelves.push_back(
      makeShelfLevel("shelf_board_low", levelTop(-0.68, -0.47), 0.45, 0.16, 0.57));
  cell.shelves.push_back(
      makeShelfLevel("shelf_board_mid", levelTop(-0.68, 0.12), 0.45, 0.16, 0.67));
  return cell;
}

BoxSpec item(double x, double y, double z) {
  BoxSpec b;
  b.size = Vector3(x, y, z);
  return b;
}

// Distance between two upright items' footprints (convex quads): 0 if they overlap, else the
// smallest corner-to-edge distance. Independent of the generator's separating-axis test.
std::array<Eigen::Vector2d, 4> corners(const BoxSpec& b) {
  std::array<Eigen::Vector2d, 4> c;
  for (int k = 0; k < 4; ++k) {
    const Vector3 p = b.pose * Vector3(((k == 1 || k == 2) ? 0.5 : -0.5) * b.size.x(),
                                       (k >= 2 ? 0.5 : -0.5) * b.size.y(), 0.0);
    c[static_cast<std::size_t>(k)] = p.head<2>();
  }
  return c;  // in order around the quad
}
bool inside(const Eigen::Vector2d& p, const std::array<Eigen::Vector2d, 4>& q) {
  double sign = 0;
  for (std::size_t k = 0; k < 4; ++k) {
    const Eigen::Vector2d e = q[(k + 1) % 4] - q[k];
    const Eigen::Vector2d d = p - q[k];
    const double cross = e.x() * d.y() - e.y() * d.x();
    if (sign == 0) sign = cross;
    if (cross * sign < 0) return false;
  }
  return true;
}
double pointSegment(const Eigen::Vector2d& p, const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
  const Eigen::Vector2d ab = b - a;
  const double t = std::clamp((p - a).dot(ab) / ab.squaredNorm(), 0.0, 1.0);
  return (a + t * ab - p).norm();
}
double footprintDistance(const BoxSpec& a, const BoxSpec& b) {
  const auto ca = corners(a);
  const auto cb = corners(b);
  double d = 1e9;
  for (std::size_t i = 0; i < 4; ++i) {
    if (inside(ca[i], cb) || inside(cb[i], ca)) return 0.0;
    for (std::size_t k = 0; k < 4; ++k) {
      d = std::min(d, pointSegment(ca[i], cb[k], cb[(k + 1) % 4]));
      d = std::min(d, pointSegment(cb[i], ca[k], ca[(k + 1) % 4]));
    }
  }
  return d;
}

TEST(Scenario, SameSeedGivesIdenticalItems) {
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

// Pins the draw order. Every candidate takes nine draws, in the order kind, x, y, z scale, mass,
// shade, yaw, u, v; the accepted item is the candidate after `redraws` rejected ones. Drawing
// several values inside one expression has unspecified evaluation order; gcc and clang then
// built different scenes from the same seed. CI runs this under both compilers.
TEST(Scenario, DrawOrderIsFixedSoAllCompilersAgree) {
  ScenarioConfig config;
  config.seed = 42;
  config.n_boxes = 1;
  const CellGeometry cell = testCell();
  const Scenario s = generateScenario(config, cell);
  std::mt19937_64 engine(42);  // fully specified by the standard
  const auto unit = [&engine] { return static_cast<double>(engine() >> 11U) * 0x1.0p-53; };
  const auto draw = [&](double lo, double hi) { return lo + (hi - lo) * unit(); };
  for (int k = 0; k < 9 * s.redraws; ++k)
    (void)unit();
  const double pick = unit();
  const double sx = draw(0.94, 1.06);
  const double sy = draw(0.94, 1.06);
  const double sz = draw(0.94, 1.06);
  const double mass01 = unit();
  (void)draw(0.92, 1.06);  // shade
  const double yaw = draw(-kPi, kPi);
  const double u = draw(-1.0, 1.0);
  const double v = draw(-1.0, 1.0);

  const auto catalogue = groceryCatalogue();
  const GroceryKind& kind =
      catalogue[std::min(catalogue.size() - 1,
                         static_cast<std::size_t>(pick * static_cast<double>(catalogue.size())))];
  const BoxSpec& b = s.boxes[0];
  EXPECT_EQ(b.kind, kind.name);
  EXPECT_EQ(b.name, std::string(kind.name) + "_00");
  EXPECT_EQ(b.size.x(), kind.size.x() * sx);
  EXPECT_EQ(b.size.y(), kind.size.y() * sy);
  EXPECT_EQ(b.size.z(), kind.size.z() * sz);
  EXPECT_EQ(b.mass, kind.min_mass + (kind.max_mass - kind.min_mass) * mass01);
  const Vector3 centre =
      cell.staging * Vector3(u * cell.staging_half_x, v * cell.staging_half_y, 0.0);
  EXPECT_EQ(b.pose.translation().x(), centre.x());
  EXPECT_EQ(b.pose.translation().y(), centre.y());
  EXPECT_TRUE(
      b.pose.linear().isApprox(Eigen::AngleAxisd(yaw, Vector3::UnitZ()).toRotationMatrix(), 1e-15));
}

TEST(Scenario, DifferentSeedsDiffer) {
  ScenarioConfig a_config;
  ScenarioConfig b_config;
  a_config.seed = 1;
  b_config.seed = 2;
  const Scenario a = generateScenario(a_config, testCell());
  const Scenario b = generateScenario(b_config, testCell());
  EXPECT_FALSE(a.boxes[0].pose.isApprox(b.boxes[0].pose, 1e-9));
}

TEST(Scenario, ItemsRespectCatalogueStagingGapsReachAndShelves) {
  const CellGeometry cell = testCell();
  std::set<std::string> kinds_seen;
  for (std::uint64_t seed = 0; seed < 200; ++seed) {
    ScenarioConfig config;
    config.seed = seed;
    const Scenario s = generateScenario(config, cell);
    ASSERT_EQ(static_cast<int>(s.boxes.size()), config.n_boxes);
    for (std::size_t i = 0; i < s.boxes.size(); ++i) {
      const BoxSpec& box = s.boxes[i];
      kinds_seen.insert(box.kind);
      const auto catalogue = groceryCatalogue();
      const auto kind = std::find_if(catalogue.begin(), catalogue.end(),
                                     [&](const GroceryKind& k) { return box.kind == k.name; });
      ASSERT_NE(kind, catalogue.end()) << box.kind;
      for (int k = 0; k < 3; ++k) {
        EXPECT_GE(box.size[k], 0.94 * kind->size[k] - 1e-12) << box.name;
        EXPECT_LE(box.size[k], 1.06 * kind->size[k] + 1e-12) << box.name;
      }
      EXPECT_GE(box.mass, kind->min_mass);
      EXPECT_LE(box.mass, kind->max_mass);
      EXPECT_EQ(box.support, "counter_top");
      // Upright, standing on the counter.
      EXPECT_NEAR(box.pose.linear()(2, 2), 1.0, 1e-12);
      EXPECT_NEAR(box.pose.translation().z() - 0.5 * box.size.z(), 0.0005, 1e-12);
      // Footprint inside the staging area.
      for (const Eigen::Vector2d& c : corners(box)) {
        EXPECT_LE(std::abs(c.x() - 0.47), 0.35 + 1e-12) << box.name;
        EXPECT_LE(std::abs(c.y() - 0.165), 0.415 + 1e-12) << box.name;
      }
      // Reach band and rated reach.
      const double r = box.pose.translation().head<2>().norm();
      EXPECT_GE(r, config.min_distance);
      EXPECT_LE(r, config.max_distance);
      EXPECT_LE((box.topCenter() - cell.shoulder_center).norm(), config.reach) << box.name;
      // Gap to every other item.
      for (std::size_t j = 0; j < i; ++j) {
        EXPECT_GE(footprintDistance(box, s.boxes[j]), config.item_gap - 1e-9)
            << "seed " << seed << " " << box.name << " " << s.boxes[j].name;
      }
    }
    EXPECT_TRUE(shelvesCanHold(cell.shelves, s.boxes)) << "seed " << seed;
  }
  EXPECT_EQ(kinds_seen.size(), groceryCatalogue().size());  // every kind occurs
}

TEST(Shelves, SpotsAreCentredAndSpacedByThePitch) {
  const ShelfLevel level = makeShelfLevel("b", levelTop(-0.68, 0.12), 0.45, 0.16, 0.67);
  ASSERT_EQ(level.spots.size(), 6U);
  for (std::size_t k = 0; k < 6; ++k)
    EXPECT_NEAR(level.spots[k], (static_cast<double>(k) - 2.5) * kShelfSpotPitch, 1e-12);
  EXPECT_NEAR(level.maxItemHeight(), 0.67 - kShelfArmHeadroom, 1e-12);
  const ShelfLevel open = makeShelfLevel("b", levelTop(-0.68, 0.12), 0.45, 0.16,
                                         std::numeric_limits<double>::infinity());
  EXPECT_TRUE(std::isinf(open.maxItemHeight()));
}

TEST(Shelves, FitDependsOnHeadroomWidthAndDepth) {
  const ShelfLevel low = makeShelfLevel("low", levelTop(-0.68, -0.47), 0.45, 0.16, 0.57);
  EXPECT_TRUE(fitsShelf(low, item(0.17, 0.10, 0.165)));
  EXPECT_FALSE(fitsShelf(low, item(0.17, 0.10, 0.175)));  // too tall for the headroom
  EXPECT_TRUE(fitsShelf(low, item(0.20, 0.06, 0.10), 1));
  EXPECT_FALSE(fitsShelf(low, item(0.20, 0.06, 0.10), 0));  // 0.20 across a 0.115 spot
  EXPECT_FALSE(fitsShelf(low, item(0.12, 0.12, 0.10)));     // too wide either way
  EXPECT_FALSE(fitsShelf(low, item(0.29, 0.10, 0.10)));     // deeper than the board allows
}

TEST(Shelves, ShelfPoseStandsTheItemBehindTheFrontEdge) {
  const ShelfLevel level = makeShelfLevel("b", levelTop(-0.68, 0.12), 0.45, 0.16, 0.67);
  const BoxSpec b = item(0.17, 0.06, 0.25);
  for (int yaw = 0; yaw < 4; ++yaw) {
    const Pose p = shelfPose(level, 0, b, yaw, 0.002);
    const Vector3 local = level.top.inverse() * p.translation();
    const double depth = (yaw % 2 != 0) ? b.size.x() : b.size.y();
    EXPECT_NEAR(local.x(), level.spots[0], 1e-12);
    EXPECT_NEAR(local.y() + 0.5 * depth, level.half_depth - kShelfFrontInset, 1e-12);
    EXPECT_NEAR(local.z(), 0.002 + 0.5 * b.size.z(), 1e-12);
    EXPECT_NEAR(p.linear()(2, 2), 1.0, 1e-12);
  }
}

TEST(Shelves, CanHoldMatchesItemsToSpots) {
  const CellGeometry cell = testCell();  // 6 spots low (items <= 0.14 m), 6 spots high
  const std::vector<BoxSpec> six_tall(6, item(0.10, 0.06, 0.25));
  const std::vector<BoxSpec> seven_tall(7, item(0.10, 0.06, 0.25));
  const std::vector<BoxSpec> twelve_flat(12, item(0.10, 0.06, 0.05));
  const std::vector<BoxSpec> thirteen_flat(13, item(0.10, 0.06, 0.05));
  EXPECT_TRUE(shelvesCanHold(cell.shelves, six_tall));
  EXPECT_FALSE(shelvesCanHold(cell.shelves, seven_tall));
  EXPECT_TRUE(shelvesCanHold(cell.shelves, twelve_flat));
  EXPECT_FALSE(shelvesCanHold(cell.shelves, thirteen_flat));
  std::vector<BoxSpec> mixed(6, item(0.10, 0.06, 0.25));
  mixed.insert(mixed.end(), 6, item(0.10, 0.06, 0.05));
  EXPECT_TRUE(shelvesCanHold(cell.shelves, mixed));  // tall ones high, flat ones low
  mixed.push_back(item(0.10, 0.06, 0.05));
  EXPECT_FALSE(shelvesCanHold(cell.shelves, mixed));
}

TEST(Scenario, RejectsBadConfig) {
  ScenarioConfig config;
  config.n_boxes = 0;
  EXPECT_THROW((void)generateScenario(config, testCell()), std::invalid_argument);
  config.n_boxes = 17;
  EXPECT_THROW((void)generateScenario(config, testCell()), std::invalid_argument);
  config.n_boxes = 4;
  config.min_distance = 0.8;
  EXPECT_THROW((void)generateScenario(config, testCell()), std::invalid_argument);
  config.min_distance = 0.3;
  CellGeometry no_shelves = testCell();
  no_shelves.shelves.clear();
  EXPECT_THROW((void)generateScenario(config, no_shelves), std::invalid_argument);
}

}  // namespace
}  // namespace amc::sim
