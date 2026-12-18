#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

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

// Sizes are as the item stands (z = height); masses are the filled package. Colours are muted
// versions of typical packaging (low saturation, no primaries), so the scene reads well next to
// the grey arm, the walnut shelves and the stone worktop.
const std::array<GroceryKind, 12> kCatalogue{{
    {"cereal_box", Vector3(0.17, 0.06, 0.25), 0.45, 0.60, {0.62F, 0.38F, 0.32F}},
    {"milk_carton", Vector3(0.07, 0.07, 0.20), 1.03, 1.07, {0.83F, 0.87F, 0.89F}},
    {"juice_carton", Vector3(0.09, 0.06, 0.19), 1.02, 1.07, {0.78F, 0.62F, 0.40F}},
    {"tea_box", Vector3(0.13, 0.075, 0.075), 0.10, 0.20, {0.50F, 0.56F, 0.46F}},
    {"pasta_box", Vector3(0.19, 0.075, 0.045), 0.50, 0.53, {0.37F, 0.43F, 0.49F}},
    {"rice_bag", Vector3(0.17, 0.105, 0.06), 0.98, 1.04, {0.91F, 0.87F, 0.75F}},
    {"flour_bag", Vector3(0.16, 0.10, 0.07), 0.98, 1.04, {0.80F, 0.70F, 0.54F}},
    {"sugar_box", Vector3(0.13, 0.09, 0.11), 0.98, 1.03, {0.84F, 0.74F, 0.70F}},
    {"coffee_bag", Vector3(0.12, 0.08, 0.18), 0.25, 0.52, {0.36F, 0.27F, 0.22F}},
    {"cracker_box", Vector3(0.16, 0.06, 0.14), 0.20, 0.30, {0.80F, 0.70F, 0.46F}},
    {"porridge_oats", Vector3(0.14, 0.10, 0.19), 0.50, 0.55, {0.72F, 0.60F, 0.42F}},
    {"cookie_box", Vector3(0.18, 0.08, 0.05), 0.25, 0.35, {0.52F, 0.46F, 0.50F}},
}};

constexpr double kSizeJitter = 0.06;  // +-6 % per edge
constexpr double kStackGap = 0.0005;  // m dropped onto the counter (settles in a few steps)
constexpr int kMaxRedraws = 2000;

// Footprint of an item on the counter: centre, yaw and half extents (2D, world x-y).
struct Footprint {
  Eigen::Vector2d center;
  Eigen::Vector2d axis_x;  // unit
  Eigen::Vector2d axis_y;  // unit
  double hx = 0;
  double hy = 0;
};

Footprint footprintOf(const BoxSpec& box) {
  Footprint f;
  f.center = box.pose.translation().head<2>();
  f.axis_x = box.pose.linear().col(0).head<2>().normalized();
  f.axis_y = Eigen::Vector2d(-f.axis_x.y(), f.axis_x.x());
  f.hx = 0.5 * box.size.x();
  f.hy = 0.5 * box.size.y();
  return f;
}

// Separating-axis test of two rectangles, each grown by gap / 2 on every side. Growing a
// rectangle as a rectangle contains its rounded growth, so "no overlap" proves a distance of
// at least `gap`.
bool closerThan(const Footprint& a, const Footprint& b, double gap) {
  const double g = 0.5 * gap;
  const Eigen::Vector2d d = b.center - a.center;
  for (const Eigen::Vector2d& u : {a.axis_x, a.axis_y, b.axis_x, b.axis_y}) {
    const double ra =
        (a.hx + g) * std::abs(u.dot(a.axis_x)) + (a.hy + g) * std::abs(u.dot(a.axis_y));
    const double rb =
        (b.hx + g) * std::abs(u.dot(b.axis_x)) + (b.hy + g) * std::abs(u.dot(b.axis_y));
    if (std::abs(u.dot(d)) > ra + rb) return false;  // separated along u
  }
  return true;
}

// Bipartite matching (Kuhn): can item i take one of the spots in adj[i]?
bool augment(int item, const std::vector<std::vector<int>>& adj, std::vector<int>& spot_owner,
             std::vector<bool>& seen) {
  for (int spot : adj[static_cast<std::size_t>(item)]) {
    const auto s = static_cast<std::size_t>(spot);
    if (seen[s]) continue;
    seen[s] = true;
    if (spot_owner[s] < 0 || augment(spot_owner[s], adj, spot_owner, seen)) {
      spot_owner[s] = item;
      return true;
    }
  }
  return false;
}

std::string itemName(const char* kind, int index) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%s_%02d", kind, index);
  return buf;
}

}  // namespace

std::string defaultCellXmlPath() {
  return std::string(AMC_MODELS_DIR) + "/cell.xml";
}

std::span<const GroceryKind> groceryCatalogue() noexcept {
  return kCatalogue;
}

ShelfLevel makeShelfLevel(std::string board, const Pose& top, double half_width, double half_depth,
                          double headroom) {
  ShelfLevel level;
  level.board = std::move(board);
  level.top = top;
  level.half_width = half_width;
  level.half_depth = half_depth;
  level.headroom = headroom;
  const auto n = static_cast<int>(std::floor((2.0 * half_width + 1e-9) / kShelfSpotPitch));
  for (int k = 0; k < n; ++k)
    level.spots.push_back((k - 0.5 * (n - 1)) * kShelfSpotPitch);
  return level;
}

bool fitsShelf(const ShelfLevel& level, const BoxSpec& item, int yaw_quarters) {
  const bool turned = (yaw_quarters % 2) != 0;
  const double across = turned ? item.size.y() : item.size.x();
  const double depth = turned ? item.size.x() : item.size.y();
  return item.size.z() <= level.maxItemHeight() && across <= kShelfSpotPitch - kShelfSpotGap &&
         depth <= 2.0 * level.half_depth - kShelfFrontInset - kShelfBackGap;
}

bool fitsShelf(const ShelfLevel& level, const BoxSpec& item) {
  return fitsShelf(level, item, 0) || fitsShelf(level, item, 1);
}

Pose shelfPose(const ShelfLevel& level, int spot, const BoxSpec& item, int yaw_quarters,
               double clearance) {
  const bool turned = (yaw_quarters % 2) != 0;
  const double depth = turned ? item.size.x() : item.size.y();
  Pose local = Pose::Identity();
  local.translation() =
      Vector3(level.spots.at(static_cast<std::size_t>(spot)),
              level.half_depth - kShelfFrontInset - 0.5 * depth, clearance + 0.5 * item.size.z());
  local.linear() = Eigen::AngleAxisd(0.5 * kPi * yaw_quarters, Vector3::UnitZ()).toRotationMatrix();
  return level.top * local;
}

bool shelvesCanHold(std::span<const ShelfLevel> levels, std::span<const BoxSpec> items) {
  std::vector<std::vector<int>> adj(items.size());
  int n_spots = 0;
  for (const ShelfLevel& level : levels) {
    const auto n = static_cast<int>(level.spots.size());
    for (std::size_t i = 0; i < items.size(); ++i) {
      if (!fitsShelf(level, items[i])) continue;
      for (int k = 0; k < n; ++k)
        adj[i].push_back(n_spots + k);
    }
    n_spots += n;
  }
  std::vector<int> owner(static_cast<std::size_t>(n_spots), -1);
  for (std::size_t i = 0; i < items.size(); ++i) {
    std::vector<bool> seen(static_cast<std::size_t>(n_spots), false);
    if (!augment(static_cast<int>(i), adj, owner, seen)) return false;
  }
  return true;
}

Scenario generateScenario(const ScenarioConfig& config, const CellGeometry& cell,
                          const BoxAcceptor& accept) {
  if (config.n_boxes < 1 || config.n_boxes > 16) {
    throw std::invalid_argument("ScenarioConfig: n_boxes must be in 1..16");
  }
  if (!(config.item_gap >= 0.0) || !(config.min_distance < config.max_distance)) {
    throw std::invalid_argument("ScenarioConfig: invalid gap or distance band");
  }
  if (!(cell.staging_half_x > 0.0 && cell.staging_half_y > 0.0) || cell.shelves.empty()) {
    throw std::invalid_argument("generateScenario: the scene needs a staging area and shelves");
  }

  Scenario scenario;
  scenario.config = config;
  scenario.cell = cell;
  SeededRandom rng(config.seed);
  const std::span<const GroceryKind> catalogue = groceryCatalogue();
  const double counter_z = cell.counter_top.translation().z();

  for (int i = 0; i < config.n_boxes; ++i) {
    bool placed = false;
    for (int attempt = 0; attempt <= kMaxRedraws; ++attempt) {
      // One draw per statement: the order of evaluation of function arguments is unspecified.
      const double pick = rng.unit();
      const double sx = rng.uniform(1.0 - kSizeJitter, 1.0 + kSizeJitter);
      const double sy = rng.uniform(1.0 - kSizeJitter, 1.0 + kSizeJitter);
      const double sz = rng.uniform(1.0 - kSizeJitter, 1.0 + kSizeJitter);
      const double mass01 = rng.unit();
      const double shade = rng.uniform(0.92, 1.06);
      const double yaw = rng.uniform(-kPi, kPi);
      const double u = rng.uniform(-1.0, 1.0);
      const double v = rng.uniform(-1.0, 1.0);

      const auto k =
          std::min(catalogue.size() - 1,
                   static_cast<std::size_t>(pick * static_cast<double>(catalogue.size())));
      const GroceryKind& kind = catalogue[k];
      BoxSpec box;
      box.kind = kind.name;
      box.name = itemName(kind.name, i);
      box.size = kind.size.cwiseProduct(Vector3(sx, sy, sz));
      box.mass = kind.min_mass + (kind.max_mass - kind.min_mass) * mass01;
      box.support = cell.counter;
      for (std::size_t c = 0; c < 3; ++c)
        box.rgba[c] = static_cast<float>(std::min(1.0, static_cast<double>(kind.rgb[c]) * shade));
      box.rgba[3] = 1.0F;

      const Vector3 centre_on_counter =
          cell.staging * Vector3(u * cell.staging_half_x, v * cell.staging_half_y, 0.0);
      box.pose = Pose::Identity();
      box.pose.linear() = Eigen::AngleAxisd(yaw, Vector3::UnitZ()).toRotationMatrix();
      box.pose.translation() = Vector3(centre_on_counter.x(), centre_on_counter.y(),
                                       counter_z + kStackGap + 0.5 * box.size.z());

      // 1. footprint inside the staging area (all four corners).
      bool ok = true;
      const Pose staging_inv = cell.staging.inverse();
      for (int c = 0; c < 4 && ok; ++c) {
        const Vector3 corner = box.pose * Vector3(((c & 1) != 0 ? 0.5 : -0.5) * box.size.x(),
                                                  ((c & 2) != 0 ? 0.5 : -0.5) * box.size.y(), 0.0);
        const Vector3 local = staging_inv * corner;
        ok = std::abs(local.x()) <= cell.staging_half_x &&
             std::abs(local.y()) <= cell.staging_half_y;
      }
      // 2. gap to every item so far.
      const Footprint fp = footprintOf(box);
      for (const BoxSpec& other : scenario.boxes) {
        if (!ok) break;
        ok = !closerThan(fp, footprintOf(other), config.item_gap);
      }
      // 3. reach band and rated reach.
      if (ok) {
        const double r = (box.pose.translation() - cell.robot_axis).head<2>().norm();
        ok = r >= config.min_distance && r <= config.max_distance &&
             (box.topCenter() - cell.shoulder_center).norm() <= config.reach;
      }
      // 4. the shelves can still hold everything.
      if (ok) {
        scenario.boxes.push_back(box);
        ok = shelvesCanHold(cell.shelves, scenario.boxes);
        scenario.boxes.pop_back();
      }
      // 5. the caller's test (top-down grasp has an IK solution).
      if (ok && accept) ok = accept(box);
      if (ok) {
        scenario.boxes.push_back(std::move(box));
        placed = true;
        break;
      }
      ++scenario.redraws;
    }
    if (!placed) {
      throw std::runtime_error("generateScenario: cannot place item " + std::to_string(i) +
                               " after " + std::to_string(kMaxRedraws) + " redraws");
    }
  }
  return scenario;
}

}  // namespace amc::sim
