#include <iomanip>
#include <stdexcept>

#include <amc/sim/trajectory_log.hpp>

namespace amc::sim {

TrajectoryCsvWriter::TrajectoryCsvWriter(const std::string& path, const mjModel& model)
    : out_(path), nq_(static_cast<int>(model.nq)) {
  if (!out_) throw std::runtime_error("TrajectoryCsvWriter: cannot open '" + path + "'");
  out_ << "time";
  for (int i = 0; i < nq_; ++i)
    out_ << ",qpos_" << i;
  out_ << '\n' << std::setprecision(10);
}

void TrajectoryCsvWriter::write(const mjData& data) {
  out_ << data.time;
  for (int i = 0; i < nq_; ++i)
    out_ << ',' << data.qpos[i];
  out_ << '\n';
  ++rows_;
}

}  // namespace amc::sim
