// Unit test of the foot kinematics used by the joint-kinematics MPC (robot-free, no ROS master needed).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <string>

#include <ocs2_core/automatic_differentiation/CppAdInterface.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <rbdyn/RigidBodyModel.hpp>

#include "legged_mpc/FootKinematics.h"

using namespace legged_mpc;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

namespace {

constexpr int NUM_SAMPLES = 2000;  // random poses per leg
const char* LEG_NAMES[NUM_LEGS] = {"RF", "LF", "RH", "LH"};

// Joint limits of go2.urdf (HAA, HFE, KFE), the same for all legs
const Vec3 Q_MIN(-1.0472, -1.5708, -2.7227);
const Vec3 Q_MAX(1.0472, 3.4907, -0.83776);

struct Sampler {
  std::mt19937 gen{42};
  double scalar(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(gen); }
  Vec3 vec(double s) { return Vec3(scalar(-s, s), scalar(-s, s), scalar(-s, s)); }
  Vec3 joints() { return Vec3(scalar(Q_MIN(0), Q_MAX(0)), scalar(Q_MIN(1), Q_MAX(1)), scalar(Q_MIN(2), Q_MAX(2))); }
  Vec3 euler() { return Vec3(scalar(-3.1, 3.1), scalar(-0.8, 0.8), scalar(-0.8, 0.8)); }  // yaw, pitch, roll
};

double maxAbs(const Eigen::MatrixXd& m) { return m.cwiseAbs().maxCoeff(); }

void report(const std::string& what, double err, double tol) {
  std::cout << "  " << what << ": max error " << err << " (limit " << tol << ")\n";
}

// z = [p, euler, v, omega, q, dq] (18) -> [s, s_dot] (6) of one leg, reference point at refOffset
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> footMap(size_t leg, const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& z,
                                                   const Vec3& refOffset) {
  using vec3_t = Eigen::Matrix<SCALAR_T, 3, 1>;
  const vec3_t p = z.template segment<3>(0), euler = z.template segment<3>(3), v = z.template segment<3>(6);
  const vec3_t w = z.template segment<3>(9), q = z.template segment<3>(12), dq = z.template segment<3>(15);
  const vec3_t offset = refOffset.cast<SCALAR_T>();
  Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> y(6);
  y.template head<3>() = footPositionWorld<SCALAR_T>(leg, p, euler, q, offset);
  y.template tail<3>() = footVelocityWorld<SCALAR_T>(leg, v, euler, w, q, dq, offset);
  return y;
}

const Vec3 COM_OFFSET(0.02, -0.003, -0.021);  // any nonzero offset exercises the CoM terms

}  // namespace

// Leg index mapping and signs: hips at (+-0.1934, +-0.0465) in the project leg order
TEST(FootKinematics, LegOrder) {
  const int xSign[NUM_LEGS] = {1, 1, -1, -1};
  const int ySign[NUM_LEGS] = {-1, 1, -1, 1};
  for (size_t i = 0; i < NUM_LEGS; i++) {
    const Leg<double> leg = makeLeg<double>(i);
    EXPECT_EQ(leg._xSign, xSign[i]) << LEG_NAMES[i];
    EXPECT_EQ(leg._ySign, ySign[i]) << LEG_NAMES[i];
  }
}

// Same rotation convention as the single rigid body flow map, which uses the OCS2 function
TEST(FootKinematics, RotationMatchesOcs2) {
  Sampler rnd;
  double err = 0.0;
  for (int k = 0; k < NUM_SAMPLES; k++) {
    const Vec3 euler = rnd.euler();
    err = std::max(err, maxAbs(bodyToWorldRotation<double>(euler) - ocs2::getRotationMatrixFromZyxEulerAngles<double>(euler)));
  }
  report("rotation vs OCS2", err, 1e-12);
  EXPECT_LE(err, 1e-12);
}

// World foot position against the URDF based rbdyn model
TEST(FootKinematics, ForwardKinematicsMatchesRbdyn) {
  RigidBodyModel<double> model(GO2_URDF_FILE, ReferenceFrame::GLOBAL);
  ModelState<double> state;
  state.dq = Eigen::VectorXd::Zero(12);
  Sampler rnd;
  double err = 0.0;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    const int frame = model.getFrameID(std::string(LEG_NAMES[i]) + "_foot_fixed");
    for (int k = 0; k < NUM_SAMPLES; k++) {
      const Vec3 p = rnd.vec(2.0), euler = rnd.euler(), q = rnd.joints();
      const Eigen::Quaterniond quat(ocs2::getRotationMatrixFromZyxEulerAngles<double>(euler));
      // The installed rbdyn fills its floating base vector as [position, quaternion] but reads the quaternion from the
      // first four elements, and ignores the base position. So the quaternion is written there and p is added here.
      state.basePosition << quat.w(), quat.x(), quat.y();
      state.baseOrientation << quat.z(), 0.0, 0.0, 0.0;
      state.q = Eigen::VectorXd::Zero(12);
      state.q.segment<3>(3 * i) = q;
      const Vec3 expected = p + model.forwardKinematic(frame, state);
      err = std::max(err, maxAbs(footPositionWorld<double>(i, p, euler, q, Vec3::Zero()) - expected));
    }
  }
  report("foot position vs rbdyn [m]", err, 1e-9);
  EXPECT_LE(err, 1e-9);
}

// The CoM-referenced form gives the same foot as the base-referenced one
TEST(FootKinematics, ReferencePointConsistency) {
  Sampler rnd;
  double err = 0.0;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    for (int k = 0; k < NUM_SAMPLES; k++) {
      const Vec3 p = rnd.vec(2.0), euler = rnd.euler(), v = rnd.vec(2.0), w = rnd.vec(3.0), q = rnd.joints(), dq = rnd.vec(15.0);
      const Vec3 r = ocs2::getRotationMatrixFromZyxEulerAngles<double>(euler) * COM_OFFSET;
      const Vec3 pCom = p + r, vCom = v + w.cross(r);
      err = std::max(err, maxAbs(footPositionWorld<double>(i, pCom, euler, q, COM_OFFSET) -
                                 footPositionWorld<double>(i, p, euler, q, Vec3::Zero())));
      err = std::max(err, maxAbs(footVelocityWorld<double>(i, vCom, euler, w, q, dq, COM_OFFSET) -
                                 footVelocityWorld<double>(i, v, euler, w, q, dq, Vec3::Zero())));
    }
  }
  report("CoM vs base reference", err, 1e-12);
  EXPECT_LE(err, 1e-12);
}

// Leg Jacobian against central differences of the foot position
TEST(FootKinematics, JacobianMatchesFiniteDifference) {
  Sampler rnd;
  const double h = 1e-6;
  double err = 0.0;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    Leg<double> leg = makeLeg<double>(i);
    for (int k = 0; k < NUM_SAMPLES; k++) {
      const Vec3 q = rnd.joints();
      Mat3 fd;
      for (int j = 0; j < 3; j++) {
        const Vec3 d = h * Vec3::Unit(j);
        fd.col(j) = (leg.calcFootPos(q + d, FrameType::BASE) - leg.calcFootPos(q - d, FrameType::BASE)) / (2.0 * h);
      }
      err = std::max(err, maxAbs(leg.calcLegJac(q) - fd));
    }
  }
  report("Jacobian vs finite difference", err, 1e-6);
  EXPECT_LE(err, 1e-6);
}

// World foot velocity against the time derivative of the world foot position
TEST(FootKinematics, VelocityMatchesPositionDerivative) {
  Sampler rnd;
  const double h = 1e-6;
  double err = 0.0;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    for (int k = 0; k < NUM_SAMPLES; k++) {
      const Vec3 p = rnd.vec(2.0), euler = rnd.euler(), v = rnd.vec(2.0), w = rnd.vec(3.0), q = rnd.joints(), dq = rnd.vec(15.0);
      const Vec3 dEuler = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>(euler, w);
      const Vec3 fd = (footPositionWorld<double>(i, p + h * v, euler + h * dEuler, q + h * dq, COM_OFFSET) -
                       footPositionWorld<double>(i, p - h * v, euler - h * dEuler, q - h * dq, COM_OFFSET)) /
                      (2.0 * h);
      err = std::max(err, maxAbs(footVelocityWorld<double>(i, v, euler, w, q, dq, COM_OFFSET) - fd));
    }
  }
  report("foot velocity vs finite difference [m/s]", err, 1e-6);
  EXPECT_LE(err, 1e-6);
}

// Compiles with the CppAD scalar through OCS2 code generation; values and derivatives agree with double
TEST(FootKinematics, AutoDiff) {
  Sampler rnd;
  const double h = 1e-6;
  double errValue = 0.0, errJac = 0.0;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    ocs2::CppAdInterface ad([i](const ocs2::ad_vector_t& z, ocs2::ad_vector_t& y) { y = footMap<ocs2::ad_scalar_t>(i, z, COM_OFFSET); },
                            18, "go2_test_foot_kinematics_" + std::string(LEG_NAMES[i]), "/tmp/legged_mpc/test");
    ad.createModels(ocs2::CppAdInterface::ApproximationOrder::First, false);
    for (int k = 0; k < NUM_SAMPLES; k++) {
      Eigen::VectorXd z(18);
      z << rnd.vec(2.0), rnd.euler(), rnd.vec(2.0), rnd.vec(3.0), rnd.joints(), rnd.vec(15.0);
      if (k == 0) z.setZero();  // level base at rest, straight leg: derivatives must stay finite
      const Eigen::VectorXd y = ad.getFunctionValue(z);
      const Eigen::MatrixXd J = ad.getJacobian(z);
      ASSERT_TRUE(y.allFinite() && J.allFinite()) << LEG_NAMES[i] << " sample " << k;
      Eigen::MatrixXd fd(6, 18);
      for (int j = 0; j < 18; j++) {
        const Eigen::VectorXd d = h * Eigen::VectorXd::Unit(18, j);
        fd.col(j) = (footMap<double>(i, z + d, COM_OFFSET) - footMap<double>(i, z - d, COM_OFFSET)) / (2.0 * h);
      }
      errValue = std::max(errValue, maxAbs(y - footMap<double>(i, z, COM_OFFSET)));
      errJac = std::max(errJac, maxAbs(J - fd));
    }
  }
  report("AD value vs double", errValue, 1e-9);
  report("AD derivative vs finite difference", errJac, 1e-6);
  EXPECT_LE(errValue, 1e-9);
  EXPECT_LE(errJac, 1e-6);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
