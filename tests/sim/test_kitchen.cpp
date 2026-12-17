// The kitchen file and the kitchen scenario (sim/kitchen.hpp).

#include <cmath>
#include <set>
#include <sstream>
#include <stdexcept>

#include <gtest/gtest.h>

#include <amc/sim/kitchen.hpp>
#include <amc/sim/simulation.hpp>

namespace amc::sim {
namespace {

TEST(Kitchen, StandardFileParses) {
  const Kitchen k = loadKitchen(standardKitchenPath());
  EXPECT_EQ(k.name, "standard kitchen");
  EXPECT_EQ(k.items.size(), 8U);
  EXPECT_GE(k.handover.size(), 1U);
  std::set<std::string> names;
  for (const KitchenItem& item : k.items) {
    EXPECT_FALSE(item.label.empty()) << item.name;
    EXPECT_TRUE(names.insert(item.name).second) << item.name;
  }
  EXPECT_EQ(findItem(k, "rice"), 0);
  EXPECT_EQ(findItem(k, "nothing"), -1);
}

TEST(Kitchen, BadLinesNameTheLine) {
  const auto parse = [](const std::string& text) {
    std::istringstream in(text);
    return parseKitchen(in, "t.kitchen");
  };
  const std::string ok_tail = "handover 0.4 -0.1 0\n";
  EXPECT_NO_THROW(parse("item rice rice_bag low 1 1 Rice\n" + ok_tail));
  try {
    (void)parse(ok_tail + "item rice no_such_kind low 1 1 Rice\n");
    FAIL() << "unknown kind accepted";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("t.kitchen:2"), std::string::npos) << e.what();
  }
  EXPECT_THROW(parse("item rice rice_bag low 1 1\n" + ok_tail), std::runtime_error);  // no label
  EXPECT_THROW(parse("item rice rice_bag low 1 4 Rice\n" + ok_tail), std::runtime_error);
  EXPECT_THROW(parse("item a-b rice_bag low 1 1 Rice\n" + ok_tail), std::runtime_error);
  EXPECT_THROW(parse("item rice rice_bag low 1 1 Rice\nitem rice tea_box mid 1 1 Tea\n" + ok_tail),
               std::runtime_error);
  EXPECT_THROW(parse("item rice rice_bag low 1 1 Rice\n"), std::runtime_error);  // no handover
  EXPECT_THROW(parse(ok_tail), std::runtime_error);                              // no items
  EXPECT_THROW(parse("shelf 1 2 3\n" + ok_tail), std::runtime_error);
  EXPECT_THROW(parse("handover 0.4 -0.1\nitem rice rice_bag low 1 1 Rice\n"), std::runtime_error);
}

TEST(Kitchen, ScenarioPutsEveryItemInItsSpot) {
  const Kitchen k = loadKitchen(standardKitchenPath());
  const Simulation sim = Simulation::create(k);
  const Scenario& sc = sim.scenario();
  ASSERT_EQ(sc.boxes.size(), k.items.size());
  for (std::size_t i = 0; i < sc.boxes.size(); ++i) {
    const BoxSpec& b = sc.boxes[i];
    EXPECT_EQ(b.name, k.items[i].name);
    EXPECT_EQ(b.support, "shelf_board_" + k.items[i].level);
    const ShelfLevel* level = nullptr;
    for (const ShelfLevel& l : sc.cell.shelves) {
      if (l.board == b.support) level = &l;
    }
    ASSERT_NE(level, nullptr);
    // Bottom just above the board, upright, inside the board's footprint.
    const double bottom = b.pose.translation().z() - 0.5 * b.size.z();
    EXPECT_NEAR(bottom - level->top.translation().z(), 0.0005, 1e-9) << b.name;
    EXPECT_NEAR(b.pose.linear()(2, 2), 1.0, 1e-12);
    const Vector3 local = level->top.inverse() * b.pose.translation();
    EXPECT_LE(std::abs(local.x()), level->half_width) << b.name;
    EXPECT_LE(std::abs(local.y()), level->half_depth) << b.name;
    EXPECT_TRUE(fitsShelf(*level, b, k.items[i].turn)) << b.name;
  }
  // The MuJoCo model has a body per item at its pose.
  for (int i = 0; i < sim.numBoxes(); ++i) {
    EXPECT_LE(
        (sim.boxPose(i).translation() - sc.boxes[static_cast<std::size_t>(i)].pose.translation())
            .norm(),
        1e-9);
  }
}

TEST(Kitchen, ScenarioRefusesASharedOrMissingSpot) {
  Kitchen k = loadKitchen(standardKitchenPath());
  const Simulation sim = Simulation::create(k);
  const CellGeometry& cell = sim.scenario().cell;
  Kitchen shared = k;
  shared.items[1].level = shared.items[0].level;
  shared.items[1].spot = shared.items[0].spot;
  EXPECT_THROW((void)kitchenScenario(shared, cell), std::runtime_error);
  Kitchen missing = k;
  missing.items[0].level = "attic";
  EXPECT_THROW((void)kitchenScenario(missing, cell), std::runtime_error);
  Kitchen off = k;
  off.items[0].spot = 99;
  EXPECT_THROW((void)kitchenScenario(off, cell), std::runtime_error);
  Kitchen tall = k;  // a cereal box is too tall for the low board
  tall.items[0].kind = "cereal_box";
  EXPECT_THROW((void)kitchenScenario(tall, cell), std::runtime_error);
}

TEST(Kitchen, HandoverPoseStandsOnTheCounter) {
  const Kitchen k = loadKitchen(standardKitchenPath());
  const Simulation sim = Simulation::create(k);
  const Scenario& sc = sim.scenario();
  const BoxSpec& b = sc.boxes[0];
  for (int q = 0; q < 4; ++q) {
    const Pose p = handoverPose(sc.cell, k.handover[0], b, q, 0.002);
    EXPECT_NEAR(p.translation().x(), k.handover[0].x, 1e-12);
    EXPECT_NEAR(p.translation().y(), k.handover[0].y, 1e-12);
    EXPECT_NEAR(p.translation().z() - 0.5 * b.size.z() - sc.cell.counter_top.translation().z(),
                0.002, 1e-12);
    EXPECT_NEAR(p.linear()(2, 2), 1.0, 1e-12);
  }
}

}  // namespace
}  // namespace amc::sim
