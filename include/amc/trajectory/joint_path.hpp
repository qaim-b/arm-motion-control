#pragma once
// A geometric joint-space path q(s), s in [0, sEnd()], with its first two derivatives with
// respect to the path parameter. TOPP-RA (toppra.hpp) times any JointPath; SplinePath is the one
// the planner's waypoints go through. Evaluation must be noexcept and allocation-free.

#include <amc/core/types.hpp>

namespace amc::trajectory {

class JointPath {
 public:
  virtual ~JointPath() = default;

  /// The path parameter runs over [0, sEnd()].
  [[nodiscard]] virtual double sEnd() const noexcept = 0;

  /// q(s), q'(s) = dq/ds, q''(s) = d^2q/ds^2. s outside [0, sEnd()] is clamped to it.
  virtual void evaluate(double s, JointVector& q, JointVector& dq,
                        JointVector& ddq) const noexcept = 0;

  [[nodiscard]] JointVector q(double s) const noexcept {
    JointVector q;
    JointVector dq;
    JointVector ddq;
    evaluate(s, q, dq, ddq);
    return q;
  }

 protected:
  JointPath() = default;
  JointPath(const JointPath&) = default;
  JointPath(JointPath&&) = default;
  JointPath& operator=(const JointPath&) = default;
  JointPath& operator=(JointPath&&) = default;
};

}  // namespace amc::trajectory
