#include <cmath>
#include <stdexcept>
#include <utility>

#include <amc/sim/plant.hpp>

namespace amc::sim {

PlantOptions PlantOptions::ideal() noexcept {
  PlantOptions o;
  o.frictionloss.setZero();
  o.damping.setZero();
  o.encoder_noise = 0.0;
  o.encoder_resolution = 0.0;
  o.delay_cycles = 0;
  return o;
}

Plant::Plant(Simulation simulation, const PlantOptions& options)
    : sim_(std::move(simulation)), options_(options), rng_(options.seed) {
  if (options.delay_cycles < 0 || options.delay_cycles > PlantOptions::kMaxDelay) {
    throw std::invalid_argument("Plant: delay_cycles must be in 0..8");
  }
  if (!(options.encoder_noise >= 0.0) || !(options.encoder_resolution >= 0.0) ||
      !(options.friction_time_constant >= 0.0) || (options.frictionloss.array() < 0.0).any() ||
      (options.damping.array() < 0.0).any()) {
    throw std::invalid_argument("Plant: noise, resolution, friction and damping must be >= 0");
  }
  mjModel& m = sim_.mutableModel();
  for (int j = 0; j < kNumJoints; ++j) {
    const int dof = sim_.robot().link(j).mj_dof_adr;
    m.dof_frictionloss[dof] = options.frictionloss[j];
    m.dof_damping[dof] = options.damping[j];
    if (options.friction_time_constant > 0.0) {
      m.dof_solref[mjNREF * dof] = options.friction_time_constant;  // time constant
      m.dof_solref[mjNREF * dof + 1] = 1.0;                         // damping ratio
    }
  }
  if (options.contacts) {
    m.opt.disableflags &= ~static_cast<int>(mjDSBL_CONTACT);
  } else {
    m.opt.disableflags |= static_cast<int>(mjDSBL_CONTACT);
  }
  tau_max_ = sim_.robot().torqueLimits();
  reset(sim_.jointPositions(), JointVector::Zero());
}

void Plant::reset(const JointVector& q, const JointVector& tau_hold) noexcept {
  sim_.reset();
  sim_.setJointPositions(q);
  for (JointVector& c : queue_)
    c = tau_hold;
  read_ = 0;
  applied_ = tau_hold;
  saturated_ = false;
}

JointVector Plant::measuredPositions() noexcept {
  JointVector q = sim_.jointPositions();
  for (int j = 0; j < kNumJoints; ++j) {
    double v = q[j];
    if (options_.encoder_noise > 0.0) v += options_.encoder_noise * noise_(rng_);
    if (options_.encoder_resolution > 0.0) {
      v = options_.encoder_resolution * std::round(v / options_.encoder_resolution);
    }
    q[j] = v;
  }
  return q;
}

void Plant::step(const JointVector& tau_command) noexcept {
  const JointVector clamped = tau_command.cwiseMax(-tau_max_).cwiseMin(tau_max_);
  saturated_ = (clamped.array() != tau_command.array()).any();
  // Ring buffer of delay + 1 commands: write this cycle's command `delay` slots ahead of the
  // read position, then apply the one at the read position (written `delay` cycles ago).
  const int n = options_.delay_cycles + 1;
  queue_[static_cast<std::size_t>((read_ + options_.delay_cycles) % n)] = clamped;
  applied_ = queue_[static_cast<std::size_t>(read_)];
  read_ = (read_ + 1) % n;
  sim_.setJointTorques(applied_);
  sim_.step(1);
}

}  // namespace amc::sim
