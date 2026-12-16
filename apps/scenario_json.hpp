#pragma once
// Scenario file the apps write next to their model and log (viewer/FORMAT.md 2.4): every grocery
// item with its kind, size, mass and initial position, for the viewer's item tooltip.

#include <fstream>
#include <stdexcept>
#include <string>

#include <amc/sim/scenario.hpp>

namespace amc::apps {

inline void writeScenarioJson(const std::string& path, const sim::Scenario& sc) {
  std::ofstream f(path);
  if (!f) throw std::runtime_error("cannot write " + path);
  f.precision(6);
  f << "{\n  \"seed\": " << sc.config.seed << ",\n  \"n_items\": " << sc.boxes.size()
    << ",\n  \"redraws\": " << sc.redraws << ",\n  \"reach_m\": " << sc.config.reach
    << ",\n  \"items\": [\n";
  for (std::size_t i = 0; i < sc.boxes.size(); ++i) {
    const sim::BoxSpec& b = sc.boxes[i];
    const Vector3 p = b.pose.translation();
    const double reach = (b.topCenter() - sc.cell.shoulder_center).norm();
    f << "    {\"name\": \"" << b.name << "\", \"kind\": \"" << b.kind << "\", \"size_m\": ["
      << b.size.x() << ", " << b.size.y() << ", " << b.size.z() << "], \"mass_kg\": " << b.mass
      << ", \"position_m\": [" << p.x() << ", " << p.y() << ", " << p.z()
      << "], \"grasp_distance_from_shoulder_m\": " << reach << "}"
      << (i + 1 < sc.boxes.size() ? "," : "") << "\n";
  }
  f << "  ]\n}\n";
}

}  // namespace amc::apps
