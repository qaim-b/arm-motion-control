#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include <amc/sim/kitchen.hpp>

#ifndef AMC_MODELS_DIR
#error "AMC_MODELS_DIR must be defined by the build"
#endif

namespace amc::sim {
namespace {

constexpr double kStackGap = 0.0005;  // m above the board or counter; settles in a few steps
constexpr const char* kBoardPrefix = "shelf_board_";

[[noreturn]] void fail(const std::string& source, int line, const std::string& what) {
  std::string where = source.empty() ? "kitchen" : source;
  if (line > 0) where += ":" + std::to_string(line);
  throw std::runtime_error(where + ": " + what);
}

bool validName(const std::string& s) {
  return !s.empty() && std::all_of(s.begin(), s.end(), [](char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_';
  });
}

const GroceryKind* findKind(const std::string& name) {
  for (const GroceryKind& k : groceryCatalogue()) {
    if (name == k.name) return &k;
  }
  return nullptr;
}

// The rest of the line after the stream's position, without surrounding blanks.
std::string rest(std::istringstream& in) {
  std::string s;
  std::getline(in, s);
  const auto b = s.find_first_not_of(" \t");
  if (b == std::string::npos) return "";
  const auto e = s.find_last_not_of(" \t\r");
  return s.substr(b, e - b + 1);
}

}  // namespace

std::string standardKitchenPath() {
  return std::string(AMC_MODELS_DIR) + "/kitchen/standard.kitchen";
}

Kitchen parseKitchen(std::istream& in, const std::string& source) {
  Kitchen k;
  k.source = source;
  std::string raw;
  int line = 0;
  while (std::getline(in, raw)) {
    ++line;
    if (const auto hash = raw.find('#'); hash != std::string::npos) raw.erase(hash);
    std::istringstream ls(raw);
    std::string key;
    if (!(ls >> key)) continue;
    if (key == "kitchen") {
      k.name = rest(ls);
    } else if (key == "handover") {
      HandoverSpot h;
      double yaw_deg = 0;
      if (!(ls >> h.x >> h.y >> yaw_deg) || !rest(ls).empty()) {
        fail(source, line, "expected: handover <x> <y> <yaw_deg>");
      }
      h.yaw = yaw_deg * kPi / 180.0;
      k.handover.push_back(h);
    } else if (key == "item") {
      KitchenItem item;
      if (!(ls >> item.name >> item.kind >> item.level >> item.spot >> item.turn)) {
        fail(source, line, "expected: item <name> <kind> <level> <spot> <turn> <label...>");
      }
      item.label = rest(ls);
      if (!validName(item.name)) fail(source, line, "bad item name '" + item.name + "'");
      if (findKind(item.kind) == nullptr) fail(source, line, "unknown kind '" + item.kind + "'");
      if (item.turn < 0 || item.turn > 3) fail(source, line, "turn must be 0..3");
      if (item.spot < 0) fail(source, line, "spot must be >= 0");
      if (item.label.empty()) fail(source, line, "item '" + item.name + "' has no label");
      if (findItem(k, item.name) >= 0) fail(source, line, "duplicate item '" + item.name + "'");
      k.items.push_back(std::move(item));
    } else {
      fail(source, line, "unknown record '" + key + "'");
    }
  }
  if (k.items.empty()) fail(source, 0, "no items");
  if (k.items.size() > 16) fail(source, 0, "at most 16 items");
  if (k.handover.empty()) fail(source, 0, "no handover spot");
  return k;
}

Kitchen loadKitchen(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read kitchen file " + path);
  return parseKitchen(f, path);
}

int findItem(const Kitchen& kitchen, const std::string& name) {
  for (std::size_t i = 0; i < kitchen.items.size(); ++i) {
    if (kitchen.items[i].name == name) return static_cast<int>(i);
  }
  return -1;
}

Scenario kitchenScenario(const Kitchen& kitchen, const CellGeometry& cell) {
  Scenario sc;
  sc.config.n_boxes = static_cast<int>(kitchen.items.size());
  sc.cell = cell;
  std::set<std::pair<std::string, int>> taken;
  for (const KitchenItem& item : kitchen.items) {
    const std::string board = kBoardPrefix + item.level;
    const ShelfLevel* level = nullptr;
    for (const ShelfLevel& l : cell.shelves) {
      if (l.board == board) level = &l;
    }
    if (level == nullptr) fail(kitchen.source, 0, item.name + ": no shelf board '" + board + "'");
    if (item.spot >= static_cast<int>(level->spots.size())) {
      fail(kitchen.source, 0,
           item.name + ": spot " + std::to_string(item.spot) + " not on " + board + " (it has " +
               std::to_string(level->spots.size()) + ")");
    }
    if (!taken.insert({board, item.spot}).second) {
      fail(
          kitchen.source, 0,
          item.name + ": spot " + std::to_string(item.spot) + " on " + board + " is already taken");
    }
    const GroceryKind& kind = *findKind(item.kind);
    BoxSpec box;
    box.name = item.name;
    box.kind = kind.name;
    box.size = kind.size;
    box.mass = 0.5 * (kind.min_mass + kind.max_mass);
    for (std::size_t c = 0; c < 3; ++c)
      box.rgba[c] = kind.rgb[c];
    box.rgba[3] = 1.0F;
    if (!fitsShelf(*level, box, item.turn)) {
      fail(kitchen.source, 0,
           item.name + " (" + item.kind + ") does not fit " + board + " at turn " +
               std::to_string(item.turn));
    }
    box.pose = shelfPose(*level, item.spot, box, item.turn, kStackGap);
    box.support = level->board;
    sc.boxes.push_back(std::move(box));
  }
  return sc;
}

Pose handoverPose(const CellGeometry& cell, const HandoverSpot& spot, const BoxSpec& item,
                  int yaw_quarters, double clearance) {
  Pose p = Pose::Identity();
  p.linear() =
      Eigen::AngleAxisd(spot.yaw + 0.5 * kPi * yaw_quarters, Vector3::UnitZ()).toRotationMatrix();
  p.translation() =
      Vector3(spot.x, spot.y, cell.counter_top.translation().z() + clearance + 0.5 * item.size.z());
  return p;
}

}  // namespace amc::sim
