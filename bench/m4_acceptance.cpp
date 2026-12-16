// M4 acceptance runner: the same checks (same code, same seeds) as the GoogleTest acceptance
// tests in tests/dynamics/test_dynamics_model.cpp, with the measured numbers written to files.
//
//   m4_acceptance [out_dir=docs/results] [samples=10000]
//
// Writes <out_dir>/m4_acceptance.json (all fields) and m4_acceptance.txt (one line per check
// with PASS/FAIL). Exit code 0 only if every check passes.

#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include <amc/dynamics/dynamics_model.hpp>

#include "dynamics_checks.hpp"
#include "mujoco_reference.hpp"

namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point t0) {
  return std::chrono::duration<double>(Clock::now() - t0).count();
}

const char* verdict(bool pass) {
  return pass ? "PASS" : "FAIL";
}

mjModel* loadCell() {
  std::array<char, 1024> error{};
  mjModel* m = mj_loadXML(amc::testing::cellXmlPath().c_str(), nullptr, error.data(), 1024);
  if (m == nullptr) throw std::runtime_error(error.data());
  return m;
}

}  // namespace

int main(int argc, char** argv) {
  using namespace amc;
  const std::string out_dir = argc > 1 ? argv[1] : testing::resultsDir();
  const int n = argc > 2 ? std::atoi(argv[2]) : 10000;

  const RobotModel robot = RobotModel::fromXmlFile(testing::cellXmlPath());
  const dynamics::Payload payload = testing::testPayload();
  const dynamics::DynamicsModel nominal(robot);
  dynamics::DynamicsModel loaded(robot);
  loaded.setPayload(payload);
  testing::MujocoDynamics ref_nominal(loadCell(), robot);
  testing::MujocoDynamics ref_loaded(
      testing::compileWithPayload(testing::cellXmlPath(), robot, payload), robot);

  // Seeds match tests/dynamics/test_dynamics_model.cpp.
  auto t0 = Clock::now();
  const testing::RneaCheck rnea0 = testing::checkRnea(nominal, ref_nominal, n, 11, "nominal");
  const double rnea0_s = secondsSince(t0);
  t0 = Clock::now();
  const testing::RneaCheck rnea1 = testing::checkRnea(loaded, ref_loaded, n, 12, "payload_4kg");
  const double rnea1_s = secondsSince(t0);
  t0 = Clock::now();
  const testing::MassMatrixCheck m0 =
      testing::checkMassMatrix(nominal, ref_nominal, n, 13, "nominal");
  const double m0_s = secondsSince(t0);
  t0 = Clock::now();
  const testing::MassMatrixCheck m1 =
      testing::checkMassMatrix(loaded, ref_loaded, n, 14, "payload_4kg");
  const double m1_s = secondsSince(t0);

  std::ostringstream json;
  json << "{\n\"generated_by\": \"bench/m4_acceptance\",\n\"samples\": " << n
       << ",\n\"model\": \"models/cell.xml (UR5e, armature 0.1 kg m^2 per joint, damping 0); "
          "MuJoCo reference with constraints disabled\""
       << ",\n\"payload\": {\"mass_kg\": " << payload.mass << ", \"com_tool_m\": ["
       << payload.com.x() << ", " << payload.com.y() << ", " << payload.com.z()
       << "], \"box_size_m\": [0.35, 0.25, 0.2]}"
       << ",\n\"rnea_nominal\": " << testing::toJson(rnea0)
       << ",\n\"rnea_payload\": " << testing::toJson(rnea1)
       << ",\n\"mass_matrix_nominal\": " << testing::toJson(m0)
       << ",\n\"mass_matrix_payload\": " << testing::toJson(m1) << "\n}\n";

  std::array<char, 4096> buf{};
  std::string txt = "M4 acceptance (bench/m4_acceptance, " + std::to_string(n) +
                    " samples each; q uniform in limits, |qd| <= pi rad/s, |qdd| <= 20 rad/s^2)\n";
  for (const testing::RneaCheck* c : {&rnea0, &rnea1}) {
    std::snprintf(buf.data(), buf.size(),
                  "%s  RNEA vs mj_inverse (%s, payload %.1f kg): max |tau - tau_mj| %.3e N m "
                  "(tol %g; largest |tau| %.1f N m, max relative error %.2e) [%.1f s]\n",
                  verdict(c->pass()), c->label.c_str(), c->payload_mass, c->max_abs_error,
                  c->tolerance, c->max_abs_torque, c->max_relative_error,
                  c == &rnea0 ? rnea0_s : rnea1_s);
    txt += buf.data();
  }
  for (const testing::MassMatrixCheck* c : {&m0, &m1}) {
    std::snprintf(buf.data(), buf.size(),
                  "%s  CRBA vs mj_fullM (%s): max |M - M_mj| %.3e (tol %g); max |M - M^T| %.1e; "
                  "eigenvalues in [%.4f, %.4f], Cholesky failures %d; max |M e_j - RNEA column| "
                  "%.2e [%.1f s]\n",
                  verdict(c->pass()), c->label.c_str(), c->max_abs_error, c->tolerance,
                  c->max_asymmetry, c->min_eigenvalue, c->max_eigenvalue, c->cholesky_failures,
                  c->max_rnea_column_error, c == &m0 ? m0_s : m1_s);
    txt += buf.data();
  }

  std::ofstream(out_dir + "/m4_acceptance.json") << json.str();
  std::ofstream(out_dir + "/m4_acceptance.txt") << txt;
  std::fputs(txt.c_str(), stdout);
  const bool all = rnea0.pass() && rnea1.pass() && m0.pass() && m1.pass();
  return all ? 0 : 1;
}
