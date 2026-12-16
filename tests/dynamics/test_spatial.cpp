// Spatial algebra: every closed-form operation in spatial.hpp against the 6x6 matrix definitions
// in Featherstone (2008), chapter 2.

#include <random>

#include <gtest/gtest.h>

#include <amc/dynamics/spatial.hpp>

namespace amc::dynamics {
namespace {

class SpatialTest : public ::testing::Test {
 protected:
  std::mt19937_64 rng{42};
  double uniform() { return static_cast<double>(rng() >> 11U) * 0x1.0p-53 * 2.0 - 1.0; }
  Vector3 vec3() {
    const double x = uniform();
    const double y = uniform();
    const double z = uniform();
    return {x, y, z};
  }
  Vector6 vec6() {
    Vector6 v;
    v.head<3>() = vec3();
    v.tail<3>() = vec3();
    return v;
  }
  Pose pose() {
    Pose T = Pose::Identity();
    T.linear() = Eigen::Quaterniond(uniform(), uniform(), uniform(), uniform())
                     .normalized()
                     .toRotationMatrix();
    T.translation() = vec3();
    return T;
  }
  SpatialInertia inertia() {
    const Vector3 d = vec3().cwiseAbs() + Vector3::Constant(0.1);
    // Principal moments must satisfy the triangle inequality: build from a point-mass cloud.
    Matrix3 Ic = Matrix3::Zero();
    for (int k = 0; k < 4; ++k) {
      const Vector3 p = vec3().cwiseProduct(d);
      Ic += p.squaredNorm() * Matrix3::Identity() - p * p.transpose();
    }
    return SpatialInertia::fromMassComInertia(1.0 + std::abs(uniform()), vec3(), Ic);
  }
};

TEST_F(SpatialTest, TransformMatchesFeatherstoneMatrices) {
  for (int n = 0; n < 200; ++n) {
    const SpatialTransform X = SpatialTransform::fromPose(pose());
    const Matrix6 Xm = X.matrix();
    const Vector6 m = vec6();
    const Vector6 f = vec6();
    EXPECT_TRUE(X.apply(m).isApprox(Xm * m, 1e-12));
    EXPECT_TRUE(X.applyForce(f).isApprox(Xm.inverse().transpose() * f, 1e-12));
    EXPECT_TRUE(X.applyTransposeForce(f).isApprox(Xm.transpose() * f, 1e-12));
    EXPECT_TRUE(X.applyInverse(m).isApprox(Xm.inverse() * m, 1e-12));
    EXPECT_TRUE(X.inverse().matrix().isApprox(Xm.inverse(), 1e-12));
    // Power is frame independent: (X m) . (X^* f) = m . f
    EXPECT_NEAR(X.apply(m).dot(X.applyForce(f)), m.dot(f), 1e-12);
  }
}

TEST_F(SpatialTest, FromPoseMapsVelocitiesLikeRigidBodyKinematics) {
  // A body rotating with w (A coords) about A's origin: the point at B's origin moves with
  // w x p. In B coordinates the motion vector is [R^T w; R^T (w x p)].
  const Pose a_T_b = pose();
  const Vector3 w = vec3();
  MotionVector m_a;
  m_a << w, Vector3::Zero();
  const MotionVector m_b = SpatialTransform::fromPose(a_T_b).apply(m_a);
  const Matrix3 R = a_T_b.linear();
  EXPECT_TRUE(m_b.head<3>().isApprox(R.transpose() * w, 1e-12));
  EXPECT_TRUE(m_b.tail<3>().isApprox(R.transpose() * w.cross(a_T_b.translation()), 1e-12));
}

TEST_F(SpatialTest, CompositionMatchesMatrixProductAndPoseProduct) {
  for (int n = 0; n < 100; ++n) {
    const Pose a_T_b = pose();
    const Pose b_T_c = pose();
    const SpatialTransform b_X_a = SpatialTransform::fromPose(a_T_b);
    const SpatialTransform c_X_b = SpatialTransform::fromPose(b_T_c);
    const SpatialTransform c_X_a = c_X_b * b_X_a;
    EXPECT_TRUE(c_X_a.matrix().isApprox(c_X_b.matrix() * b_X_a.matrix(), 1e-12));
    EXPECT_TRUE(c_X_a.matrix().isApprox(SpatialTransform::fromPose(a_T_b * b_T_c).matrix(), 1e-12));
  }
}

TEST_F(SpatialTest, CrossProductsMatchMatrixFormsAndDuality) {
  for (int n = 0; n < 100; ++n) {
    const Vector6 v = vec6();
    const Vector6 m = vec6();
    const Vector6 f = vec6();
    const Matrix6 crm = crossMotionMatrix(v);
    EXPECT_TRUE(crossMotion(v, m).isApprox(crm * m, 1e-12));
    EXPECT_TRUE(crossForce(v, f).isApprox(-crm.transpose() * f, 1e-12));  // v x* = -(v x)^T
    EXPECT_NEAR(crossMotion(v, v).norm(), 0.0, 1e-15);
  }
}

TEST_F(SpatialTest, InertiaMatrixFormAndKineticEnergy) {
  for (int n = 0; n < 100; ++n) {
    const SpatialInertia I = inertia();
    const Vector6 m = vec6();
    EXPECT_TRUE((I * m).isApprox(I.matrix() * m, 1e-12));
    EXPECT_TRUE(I.matrix().isApprox(I.matrix().transpose(), 0.0));
    // Kinetic energy 0.5 m.I m equals 0.5 (m_body |v_com|^2 + w.Ic w).
    const Vector3 w = m.head<3>();
    const Vector3 v_com = m.tail<3>() + w.cross(I.com());
    const double T = 0.5 * (I.mass * v_com.squaredNorm() + w.dot(I.inertiaAboutCom() * w));
    EXPECT_NEAR(0.5 * m.dot(I * m), T, 1e-12);
  }
}

TEST_F(SpatialTest, InertiaChangeOfFrameMatchesCongruenceAndPhysics) {
  for (int n = 0; n < 200; ++n) {
    const SpatialInertia I_b = inertia();
    const Pose a_T_b = pose();
    const SpatialTransform b_X_a = SpatialTransform::fromPose(a_T_b);
    const SpatialInertia I_a = I_b.expressedInParent(b_X_a);
    // Matrix definition: I_A = B_X_A^T I_B B_X_A.
    EXPECT_TRUE(
        I_a.matrix().isApprox(b_X_a.matrix().transpose() * I_b.matrix() * b_X_a.matrix(), 1e-12));
    // Physics: same body, so the COM maps with the pose and the COM inertia rotates.
    EXPECT_NEAR(I_a.mass, I_b.mass, 1e-15);
    EXPECT_TRUE(I_a.com().isApprox(a_T_b * I_b.com(), 1e-12));
    const Matrix3 R = a_T_b.linear();
    EXPECT_TRUE(I_a.inertiaAboutCom().isApprox(R * I_b.inertiaAboutCom() * R.transpose(), 1e-12));
  }
}

TEST_F(SpatialTest, InertiaRoundTripAndSum) {
  const Vector3 c(0.1, -0.2, 0.3);
  Matrix3 Ic;
  Ic << 0.3, 0.01, -0.02, 0.01, 0.25, 0.03, -0.02, 0.03, 0.2;
  const SpatialInertia I = SpatialInertia::fromMassComInertia(2.0, c, Ic);
  EXPECT_TRUE(I.com().isApprox(c, 1e-15));
  EXPECT_TRUE(I.inertiaAboutCom().isApprox(Ic, 1e-14));
  // Two point masses vs their sum.
  const SpatialInertia a =
      SpatialInertia::fromMassComInertia(1.0, Vector3(1, 0, 0), Matrix3::Zero());
  const SpatialInertia b =
      SpatialInertia::fromMassComInertia(1.0, Vector3(-1, 0, 0), Matrix3::Zero());
  const SpatialInertia s = a + b;
  EXPECT_NEAR(s.mass, 2.0, 0.0);
  EXPECT_TRUE(s.com().isZero(0.0));
  EXPECT_NEAR(s.inertiaAboutCom()(1, 1), 2.0, 1e-15);  // 2 x 1 kg x (1 m)^2 about y
  EXPECT_NEAR(s.inertiaAboutCom()(0, 0), 0.0, 1e-15);
}

}  // namespace
}  // namespace amc::dynamics
