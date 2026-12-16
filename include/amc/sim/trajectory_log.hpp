#pragma once
// CSV trajectory log for offline rendering: one row per sample, "time,qpos_0,...,qpos_{nq-1}".
// The full qpos (arm and free-floating boxes) is written so a renderer can restore the scene.

#include <fstream>
#include <string>

#include <mujoco/mujoco.h>

namespace amc::sim {

class TrajectoryCsvWriter {
 public:
  /// Opens `path` and writes the header. Throws std::runtime_error if the file cannot be opened.
  TrajectoryCsvWriter(const std::string& path, const mjModel& model);

  /// Append the current state of `data`.
  void write(const mjData& data);

  [[nodiscard]] int rows() const noexcept { return rows_; }

 private:
  std::ofstream out_;
  int nq_ = 0;
  int rows_ = 0;
};

}  // namespace amc::sim
