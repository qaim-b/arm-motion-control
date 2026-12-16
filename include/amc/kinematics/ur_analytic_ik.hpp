#pragma once
// Closed-form inverse kinematics for UR-style arms, with all geometry derived from RobotModel.
//
// Structure required (checked in the constructor at q = 0, else std::invalid_argument):
//   joint 1 axis z; joints 2, 3, 4 parallel to each other and perpendicular to joint 1;
//   joint 5 parallel to joint 1 and intersecting joint 4; joint 6 parallel to joint 2 and
//   intersecting joint 5. This is the UR3/5/10/16 (CB3 and e-Series) layout.
//
// Method (details in docs/notes/M1-kinematics.md). Work in a frame C with z = joint-1 axis and
// y = joint-2 axis at q = 0. Then the chain rotation factors as
//   Rz(q1) * Ry(q2 + s3 q3 + s4 q4) * Rz(s5 q5) * Ry(s6 q6) * R_tip0        (s_i = +-1 axis signs)
//   1. W = intersection of axes 5 and 6 is fixed in the tip frame, so W follows from the target.
//      Axis 5 always lies in the plane y1 = d4 of link 1, giving q1 (two shoulder solutions).
//   2. Rz(-q1) R R_tip0^T = Ry(alpha) Rz(beta) Ry(gamma) is a Y-Z-Y Euler decomposition:
//      beta (two wrist solutions) gives q5, gamma gives q6, alpha = q2 + s3 q3 + s4 q4.
//   3. The point where axes 4 and 5 meet is W minus the known wrist offset; reaching it is a
//      planar 2R problem in the x-z plane of link 1 (two elbow solutions) giving q2, q3; then q4.
//
// Singularities (handled explicitly, flagged on each solution):
//   wrist    sin(q5) = 0: axis 6 parallel to axes 2-4. Only q2+q3+q4 and q6 combine, so q6 is set
//            to UrIkOptions::wrist_singular_q6 and the two wrist branches coincide (one returned).
//   shoulder x1(W) = 0: the wrist point is in the plane of axis 1 and the joint-2 direction; the
//            two shoulder branches coincide (one returned).
//   elbow    sin(elbow) = 0: arm fully stretched/folded; the two elbow branches coincide.
// Unreachable targets give zero solutions.
//
// Returned angles are wrapped to (-pi, pi], then shifted by 2 pi if that brings them inside the
// joint limits. `within_limits` reports whether the whole vector is inside the limits. Use
// nearestEquivalent() to pick the 2 pi copy of each joint closest to a reference configuration.
//
// Noexcept and allocation-free after construction. Keeps a pointer to the RobotModel, which must
// outlive the solver; tipTTool() is read on every solve.

#include <array>
#include <complex>
#include <cstdint>
#include <string>

#include <amc/core/types.hpp>
#include <amc/model/robot_model.hpp>

namespace amc {

/// Shoulder: kLeft if, looking from joint 1's axis towards the wrist point W, the lateral
/// shoulder offset (d4) is on the left (PUMA "lefty"). Changes only through a shoulder singularity.
enum class ShoulderBranch : std::uint8_t { kLeft = 0, kRight = 1 };
/// Elbow: kUp if the elbow lies above the shoulder-wrist line when W is in front of the shoulder
/// (mirrored when W is behind). Changes only through an elbow singularity.
enum class ElbowBranch : std::uint8_t { kUp = 0, kDown = 1 };
/// Wrist: kNoFlip if sin(q5 * s5) > 0, where s5 orients joint 5's axis upward at q = 0 (the UR
/// "home" pose q5 = -pi/2 is kNoFlip on the Menagerie model). Changes only through q5 = 0 or pi.
enum class WristBranch : std::uint8_t { kNoFlip = 0, kFlip = 1 };

struct IkBranch {
  ShoulderBranch shoulder = ShoulderBranch::kLeft;
  ElbowBranch elbow = ElbowBranch::kUp;
  WristBranch wrist = WristBranch::kNoFlip;

  /// 0..7 = 4 * shoulder + 2 * elbow + wrist.
  [[nodiscard]] int index() const noexcept {
    return 4 * static_cast<int>(shoulder) + 2 * static_cast<int>(elbow) + static_cast<int>(wrist);
  }
  bool operator==(const IkBranch&) const = default;
};

[[nodiscard]] std::string toString(const IkBranch& branch);

/// Bit flags in IkSolution::singular.
inline constexpr std::uint8_t kWristSingular = 1U;
inline constexpr std::uint8_t kElbowSingular = 2U;
inline constexpr std::uint8_t kShoulderSingular = 4U;

struct IkSolution {
  JointVector q = JointVector::Zero();
  IkBranch branch;
  std::uint8_t singular = 0;  ///< kWristSingular | kElbowSingular | kShoulderSingular
  bool within_limits = true;
};

/// Up to 8 solutions, fixed capacity (no allocation).
struct IkSolutions {
  std::array<IkSolution, 8> solution{};
  int count = 0;

  [[nodiscard]] bool empty() const noexcept { return count == 0; }
  [[nodiscard]] int size() const noexcept { return count; }
  [[nodiscard]] const IkSolution& operator[](int i) const noexcept {
    return solution[static_cast<std::size_t>(i)];
  }
  [[nodiscard]] const IkSolution* begin() const noexcept { return solution.data(); }
  [[nodiscard]] const IkSolution* end() const noexcept { return solution.data() + count; }
};

/// UR-style parameters as derived from the model (metres), same meaning as the UR DH table.
struct UrGeometry {
  double d1 = 0;  ///< joint-2 axis height above the base origin, along joint 1
  double a2 = 0;  ///< joint 2 to joint 3 axis distance (upper arm)
  double a3 = 0;  ///< joint 3 to joint 4 axis distance (forearm)
  double d4 = 0;  ///< offset of joint-5 axis from joint-1 axis along the joint-2 direction
  double d5 = 0;  ///< distance between joint-4 and joint-6 axes along joint 5
  double d6 = 0;  ///< distance from the joint-5/6 intersection to the flange along joint 6
};

/// Distances from the three singular sets (all zero exactly at the singularity).
struct UrSingularityMeasures {
  double wrist = 0;     ///< |sin q5|
  double elbow = 0;     ///< |sin(elbow angle)|, elbow angle 0 = arm straight
  double shoulder = 0;  ///< |x1(W)| in metres: distance of the wrist point from the singular plane
};

struct UrIkOptions {
  /// At a wrist singularity only q4 + q6 is determined; q6 is set to this value.
  double wrist_singular_q6 = 0.0;
};

class UrAnalyticIk {
 public:
  /// Derives the geometry from `model` at q = 0. Throws std::invalid_argument if the axes do
  /// not have the UR structure (tolerance 1e-6).
  explicit UrAnalyticIk(const RobotModel& model);

  /// All IK solutions for a world-frame tool pose (world_T_tool, tool = model.tipTTool()).
  [[nodiscard]] IkSolutions solve(const Pose& world_T_tool,
                                  const UrIkOptions& options = {}) const noexcept;

  /// Branch of any configuration, consistent with IkSolution::branch.
  [[nodiscard]] IkBranch branchOf(const JointVector& q) const noexcept;

  /// Singularity measures of a configuration.
  [[nodiscard]] UrSingularityMeasures singularity(const JointVector& q) const noexcept;

  [[nodiscard]] const UrGeometry& geometry() const noexcept { return geometry_; }

 private:
  struct Signs {
    int shoulder;  // sign of x1(W)
    int elbow;     // sign of sin(elbow angle)
    int wrist;     // sign of sin(s5 q5)
  };
  [[nodiscard]] IkBranch branchFromSigns(int s, int e, int w) const noexcept;
  [[nodiscard]] double wristPointX1(const JointVector& q) const noexcept;

  const RobotModel* model_;
  UrGeometry geometry_;

  Pose world_T_c_ = Pose::Identity();  // canonical frame C (z: joint-1 axis, y: joint-2 axis)
  Pose c_T_world_ = Pose::Identity();
  Matrix3 r_tip0_ = Matrix3::Identity();   // C_R_tip at q = 0
  Vector3 w_in_tip_ = Vector3::Zero();     // W (axes 5/6 intersection) in the tip-link frame
  std::array<double, kNumJoints> sign_{};  // axis signs s_i (s_1 = s_2 = +1 by construction)
  std::complex<double> u2_;                // joint-2 axis in the link-1 x-z plane: z + i x
  std::complex<double> l1_;                // joint 2 -> joint 3 at q = 0 (complex z + i x)
  std::complex<double> l2_;                // joint 3 -> joint 4 at q = 0
  double delta_ = 0;                       // arg(conj(l1) l2): elbow angle offset at q = 0
  double d4_ = 0;                          // y of axis 5 in link-1 frame
  double dz45_ = 0;                        // z(W) - z(joint 4 axis) at q = 0
};

/// For each joint, the 2*pi-shifted copy of q[j] that is within the joint limits and closest
/// to reference[j]. Joints with no in-limit copy keep q[j].
[[nodiscard]] JointVector nearestEquivalent(const RobotModel& model, const JointVector& q,
                                            const JointVector& reference) noexcept;

}  // namespace amc
