#pragma once
// The simulated robot as a controller sees it (M6): MuJoCo is the plant, stepped once per 1 ms
// control cycle, with the imperfections of a real arm added on purpose:
//   - joint Coulomb friction (MuJoCo dof_frictionloss, solved by the constraint solver, so it
//     sticks at zero velocity; made stiff with friction_time_constant) and viscous damping
//     (dof_damping); the controller's model has neither;
//   - torque saturation: commands are clamped to the motor limits (and counted);
//   - encoder noise: the measured q has white Gaussian noise and is quantised to the encoder
//     resolution; the controller never sees the true q or any velocity;
//   - a transport delay: the command computed in cycle k is applied from cycle k + delay on.
// Model mismatch (wrong link masses) belongs to the controller's DynamicsModel, not here.
//
// Call order per cycle: q = measuredPositions(); tau = controller(...); step(tau).
// step() and measuredPositions() are noexcept and allocation-free.

#include <array>
#include <cstdint>
#include <random>

#include <amc/core/types.hpp>
#include <amc/model/robot_model.hpp>
#include <amc/sim/simulation.hpp>

namespace amc::sim {

struct PlantOptions {
  /// N m. About 4-5% of each joint's torque limit (our assumption; the Menagerie model has none).
  JointVector frictionloss = (JointVector() << 6.0, 6.0, 4.0, 1.5, 1.5, 1.5).finished();
  /// N m s/rad.
  JointVector damping = (JointVector() << 2.0, 2.0, 2.0, 0.5, 0.5, 0.5).finished();
  /// s. MuJoCo solves friction as a soft constraint (solref time constant, default 0.02 s), which
  /// lets a joint creep under a torque below the friction level. 2 ms (two timesteps, the
  /// smallest MuJoCo recommends) makes it stick like real joint friction. 0 keeps the model's.
  double friction_time_constant = 0.002;
  double encoder_noise = 2e-5;                       ///< rad, std of the noise on measured q
  double encoder_resolution = 2.0 * kPi / 524288.0;  ///< rad (19-bit encoder); 0 = none
  int delay_cycles = 1;                              ///< 0..kMaxDelay
  bool contacts = false;   ///< false: contacts off (tracking tests; collisions are M2/M3's job)
  std::uint64_t seed = 1;  ///< encoder noise stream

  static constexpr int kMaxDelay = 8;

  /// No friction, damping, noise, quantisation or delay: the plant is the rigid-body model.
  [[nodiscard]] static PlantOptions ideal() noexcept;
};

class Plant {
 public:
  /// Takes the simulation and applies the options to its model (friction, damping, contact
  /// flag). The control period is the model's timestep. Throws std::invalid_argument for a
  /// delay outside 0..kMaxDelay or negative noise/friction.
  Plant(Simulation simulation, const PlantOptions& options);

  /// Arm at rest at q; the delay line is filled with tau_hold (e.g. the gravity torque), so the
  /// first `delay` cycles apply it.
  void reset(const JointVector& q, const JointVector& tau_hold) noexcept;

  /// Encoder reading now (true q + noise, quantised). Draws new noise on every call.
  [[nodiscard]] JointVector measuredPositions() noexcept;

  /// One control cycle: clamp the command to the torque limits, queue it, apply the command that
  /// is due (`delay` cycles old), and advance the physics by one timestep.
  void step(const JointVector& tau_command) noexcept;

  // True state (for evaluation only; a controller must not use these).
  [[nodiscard]] JointVector positions() const noexcept { return sim_.jointPositions(); }
  [[nodiscard]] JointVector velocities() const noexcept { return sim_.jointVelocities(); }
  [[nodiscard]] const JointVector& appliedTorque() const noexcept { return applied_; }
  /// True if the last command was clamped on some joint.
  [[nodiscard]] bool saturated() const noexcept { return saturated_; }

  [[nodiscard]] double time() const noexcept { return sim_.time(); }
  [[nodiscard]] double controlPeriod() const noexcept { return sim_.timestep(); }
  [[nodiscard]] const JointVector& torqueLimits() const noexcept { return tau_max_; }
  [[nodiscard]] const RobotModel& robot() const noexcept { return sim_.robot(); }
  [[nodiscard]] const PlantOptions& options() const noexcept { return options_; }
  [[nodiscard]] Simulation& simulation() noexcept { return sim_; }

 private:
  Simulation sim_;
  PlantOptions options_;
  JointVector tau_max_;
  std::array<JointVector, PlantOptions::kMaxDelay + 1> queue_{};
  int read_ = 0;
  JointVector applied_ = JointVector::Zero();
  bool saturated_ = false;
  std::mt19937_64 rng_;
  std::normal_distribution<double> noise_{0.0, 1.0};
};

}  // namespace amc::sim
