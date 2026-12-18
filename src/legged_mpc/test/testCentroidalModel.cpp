// Centroidal momentum matrix through rbdyn with the CppAD scalar: generated code against rbdyn in double,
// derivatives against finite differences, and convention checks against independent computations.
#include <gtest/gtest.h>

#include <random>

#include <ocs2_core/automatic_differentiation/CppAdInterface.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>

#include "legged_mpc/CentroidalFlowMap.h"
#include "legged_mpc/CentroidalModel.h"
#include "legged_mpc/SrbModelParams.h"

using namespace legged_mpc;

namespace {
constexpr int NX = 3 + CENTROIDAL_NUM_JOINTS;            // [euler zyx, joints]
constexpr int NY = 6 * CENTROIDAL_GEN_VEL_DIM + 1 + 3;   // [A column major, mass, com offset]

template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> evaluate(RigidBodyModel<SCALAR_T>& model, const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& x) {
  const Eigen::Matrix<SCALAR_T, 3, 1> euler = x.template head<3>();
  const Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1> q = x.template tail<CENTROIDAL_NUM_JOINTS>();
  const auto c = computeCentroidalQuantities<SCALAR_T>(model, euler, q);
  Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> y(NY);
  for (int col = 0; col < CENTROIDAL_GEN_VEL_DIM; col++) y.template segment<6>(6 * col) = c.A.col(col);
  y(6 * CENTROIDAL_GEN_VEL_DIM) = c.mass;
  y.template tail<3>() = c.comOffsetWorld;
  return y;
}

class CentroidalModelTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    // rbdyn models cannot be created with new (ambiguous operator new of the two base classes): static storage
    static RigidBodyModel<double> modelInstance(GO2_URDF_FILE, ReferenceFrame::GLOBAL);
    static RigidBodyModel<ocs2::ad_scalar_t> adModelInstance(GO2_URDF_FILE, ReferenceFrame::GLOBAL);
    model = &modelInstance;
    adModel = &adModelInstance;
    auto fn = [](const ocs2::ad_vector_t& x, ocs2::ad_vector_t& y) { y = evaluate<ocs2::ad_scalar_t>(*adModel, x); };
    ad.reset(new ocs2::CppAdInterface(fn, NX, "go2_centroidal_model_test", "/tmp/legged_mpc/test_centroidal"));
    ad->createModels(ocs2::CppAdInterface::ApproximationOrder::First, false);
    nominal = computeSrbModelParams(GO2_URDF_FILE, 0.30);
  }
  static void TearDownTestSuite() { ad.reset(); }

  // Random configuration around the nominal stance: orientation up to ~0.6 rad, joints +-0.5 rad
  Eigen::VectorXd randomConfig() {
    std::uniform_real_distribution<double> d(-1.0, 1.0);
    Eigen::VectorXd x(NX);
    x << 3.0 * d(rng), 0.6 * d(rng), 0.6 * d(rng), nominal.nominalJointPos;
    for (int i = 0; i < CENTROIDAL_NUM_JOINTS; i++) x(3 + i) += 0.5 * d(rng);
    return x;
  }

  static RigidBodyModel<double>* model;
  static RigidBodyModel<ocs2::ad_scalar_t>* adModel;
  static std::unique_ptr<ocs2::CppAdInterface> ad;
  static SrbModelParams nominal;
  std::mt19937 rng{42};
};
RigidBodyModel<double>* CentroidalModelTest::model = nullptr;
RigidBodyModel<ocs2::ad_scalar_t>* CentroidalModelTest::adModel = nullptr;
std::unique_ptr<ocs2::CppAdInterface> CentroidalModelTest::ad;
SrbModelParams CentroidalModelTest::nominal;
}  // namespace

// Generated code = rbdyn in double
TEST_F(CentroidalModelTest, generatedCodeMatchesDouble) {
  double worst = 0.0;
  for (int k = 0; k < 200; k++) {
    const Eigen::VectorXd x = randomConfig();
    const Eigen::VectorXd yRef = evaluate<double>(*model, x);
    const Eigen::VectorXd y = ad->getFunctionValue(x);
    worst = std::max(worst, (y - yRef).cwiseAbs().maxCoeff());
  }
  std::cout << "[generatedCodeMatchesDouble] largest difference " << worst << std::endl;
  EXPECT_LT(worst, 1e-10);
}

// CppAD Jacobian = central finite differences of the double version
TEST_F(CentroidalModelTest, jacobianMatchesFiniteDifferences) {
  const double eps = 1e-6;
  double worst = 0.0;
  for (int k = 0; k < 20; k++) {
    const Eigen::VectorXd x = randomConfig();
    const Eigen::MatrixXd J = ad->getJacobian(x);
    ASSERT_EQ(J.rows(), NY);
    ASSERT_EQ(J.cols(), NX);
    for (int i = 0; i < NX; i++) {
      Eigen::VectorXd xp = x, xm = x;
      xp(i) += eps;
      xm(i) -= eps;
      const Eigen::VectorXd col = (evaluate<double>(*model, xp) - evaluate<double>(*model, xm)) / (2.0 * eps);
      worst = std::max(worst, (J.col(i) - col).cwiseAbs().maxCoeff());
    }
  }
  std::cout << "[jacobianMatchesFiniteDifferences] largest difference " << worst << std::endl;
  EXPECT_LT(worst, 1e-6);
}

// Structure and conventions, against computations that do not go through quaternionFromZyxEuler
TEST_F(CentroidalModelTest, conventions) {
  for (int k = 0; k < 50; k++) {
    const Eigen::VectorXd x = randomConfig();
    const Eigen::Vector3d euler = x.head<3>();
    const Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> q = x.tail<CENTROIDAL_NUM_JOINTS>();
    const auto c = computeCentroidalQuantities<double>(*model, euler, q);
    const Eigen::Matrix3d R = ocs2::getRotationMatrixFromZyxEulerAngles<double>(euler);

    // quaternion: same rotation as the OCS2 ZYX rotation matrix
    const Eigen::Vector4d quat = quaternionFromZyxEuler<double>(euler);
    EXPECT_LT((Eigen::Quaterniond(quat(0), quat(1), quat(2), quat(3)).toRotationMatrix() - R).cwiseAbs().maxCoeff(), 1e-12);

    // linear rows of the base columns: m I and -m [r]x
    EXPECT_NEAR(c.mass, nominal.mass, 1e-9);
    EXPECT_LT((c.A.block(3, 3, 3, 3) - c.mass * Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff(), 1e-9);
    // angular rows: no contribution of the base linear velocity (momentum about the CoM)
    EXPECT_LT(c.A.block(0, 3, 3, 3).cwiseAbs().maxCoeff(), 1e-9);
    // composite inertia about the CoM: symmetric, positive definite
    const Eigen::Matrix3d IG = c.A.block(0, 0, 3, 3);
    EXPECT_LT((IG - IG.transpose()).cwiseAbs().maxCoeff(), 1e-9);
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(IG).eigenvalues().minCoeff(), 0.0);

    // A is independent of the base position: rbdyn directly with a non-zero position
    Eigen::VectorXd genCoord(19);
    genCoord << quat, 1.3, -0.7, 0.42, q;
    EXPECT_LT((model->getCentroidalMomentumMatrix(genCoord) - c.A).cwiseAbs().maxCoeff(), 1e-10);
  }

  // nominal joints, rotated base: CoM offset and inertia rotate with the base (values from SrbModelParams, identity orientation)
  for (int k = 0; k < 20; k++) {
    Eigen::VectorXd x = randomConfig();
    x.tail<CENTROIDAL_NUM_JOINTS>() = nominal.nominalJointPos;
    const Eigen::Vector3d euler = x.head<3>();
    const Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> q = x.tail<CENTROIDAL_NUM_JOINTS>();
    const auto c = computeCentroidalQuantities<double>(*model, euler, q);
    const Eigen::Matrix3d R = ocs2::getRotationMatrixFromZyxEulerAngles<double>(euler);
    EXPECT_LT((c.comOffsetWorld - R * nominal.comOffsetBody).cwiseAbs().maxCoeff(), 1e-9);
    EXPECT_LT((c.A.block(0, 0, 3, 3) - R * nominal.inertiaBody * R.transpose()).cwiseAbs().maxCoeff(), 1e-9);
  }
}

// Linear momentum = m * CoM velocity, with the CoM velocity from finite differences of the CoM position
TEST_F(CentroidalModelTest, linearMomentumIsMassTimesComVelocity) {
  const double eps = 1e-6;
  std::uniform_real_distribution<double> d(-1.0, 1.0);
  double worst = 0.0;
  for (int k = 0; k < 50; k++) {
    const Eigen::VectorXd x = randomConfig();
    Eigen::VectorXd u(CENTROIDAL_GEN_VEL_DIM);
    for (int i = 0; i < u.size(); i++) u(i) = d(rng);
    const Eigen::Vector3d omega = u.head<3>(), vBase = u.segment<3>(3);

    auto com = [&](double dt) {  // CoM position after moving along u for dt (base position starts at 0)
      const Eigen::Matrix3d R0 = ocs2::getRotationMatrixFromZyxEulerAngles<double>(Eigen::Vector3d(x.head<3>()));
      const Eigen::Matrix3d R = Eigen::AngleAxisd(omega.norm() * dt, omega.normalized()).toRotationMatrix() * R0;
      // ZYX Euler angles (yaw, pitch, roll) of R
      const Eigen::Vector3d e(std::atan2(R(1, 0), R(0, 0)), -std::asin(R(2, 0)), std::atan2(R(2, 1), R(2, 2)));
      const Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> q = x.tail<CENTROIDAL_NUM_JOINTS>() + dt * u.tail<CENTROIDAL_NUM_JOINTS>();
      return Eigen::Vector3d(vBase * dt + computeCentroidalQuantities<double>(*model, e, q).comOffsetWorld);
    };
    const Eigen::Vector3d vCom = (com(eps) - com(-eps)) / (2.0 * eps);
    const auto c = computeCentroidalQuantities<double>(*model, Eigen::Vector3d(x.head<3>()),
                                                       Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>(x.tail<CENTROIDAL_NUM_JOINTS>()));
    worst = std::max(worst, (c.A.bottomRows<3>() * u - c.mass * vCom).cwiseAbs().maxCoeff());
  }
  std::cout << "[linearMomentumIsMassTimesComVelocity] largest difference " << worst << " kg m/s" << std::endl;
  EXPECT_LT(worst, 1e-6);
}

// Observation of the bridge: base twist and joints -> centroidal state -> base twist (equation 5)
TEST_F(CentroidalModelTest, stateFromBaseRoundTrip) {
  std::uniform_real_distribution<double> d(-1.0, 1.0);
  double worst = 0.0, worstLayout = 0.0;
  for (int k = 0; k < 50; k++) {
    const Eigen::VectorXd cfg = randomConfig();
    const Eigen::Vector3d euler = cfg.head<3>(), basePos(d(rng), d(rng), 0.3 + 0.1 * d(rng));
    const Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> q = cfg.tail<CENTROIDAL_NUM_JOINTS>();
    Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> dq;
    for (int i = 0; i < dq.size(); i++) dq(i) = 5.0 * d(rng);
    const Eigen::Vector3d omega(d(rng), d(rng), d(rng)), vBase(d(rng), d(rng), d(rng));

    Eigen::VectorXd x(CENTROIDAL_STATE_DIM);
    centroidalStateFromBase<double>(*model, basePos, euler, omega, vBase, q, dq, x);
    const auto c = computeCentroidalQuantities<double>(*model, euler, q);
    Eigen::Vector3d omegaBack, vBack;
    baseVelocityFromMomentum<double>(c, Eigen::Vector3d(x.segment<3>(IDX_C_VCOM)), Eigen::Vector3d(x.segment<3>(IDX_C_ANG)), dq, omegaBack, vBack);
    worst = std::max({worst, (omegaBack - omega).cwiseAbs().maxCoeff(), (vBack - vBase).cwiseAbs().maxCoeff()});
    worstLayout = std::max({worstLayout, (x.segment<3>(IDX_C_POS) - basePos).norm(), (x.segment<3>(IDX_C_EULER) - euler).norm(),
                            (x.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q) - q).norm()});
  }
  std::cout << "[stateFromBaseRoundTrip] largest base twist difference " << worst << std::endl;
  EXPECT_LT(worst, 1e-10);
  EXPECT_EQ(worstLayout, 0.0);
}

// Base acceleration (reference of the WBC) against the finite difference of the base twist along the integrated
// model, with joint velocities that change linearly in time (joint acceleration term)
TEST_F(CentroidalModelTest, baseAccelerationMatchesFiniteDifference) {
  std::uniform_real_distribution<double> d(-1.0, 1.0);
  const double gravity = 9.81, delta = 1e-4;
  const Eigen::Vector3d contactOffset(0.0, 0.0, 0.02);
  double worstAcc = 0.0, worstDomega = 0.0, largestAcc = 0.0, largestJointTerm = 0.0;
  for (int k = 0; k < 30; k++) {
    const Eigen::VectorXd cfg = randomConfig();
    const Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> q = cfg.tail<CENTROIDAL_NUM_JOINTS>();
    Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> dq, ddq;
    Eigen::VectorXd u0(CENTROIDAL_INPUT_DIM);
    for (int i = 0; i < CENTROIDAL_NUM_JOINTS; i++) {
      dq(i) = 3.0 * d(rng);
      ddq(i) = 50.0 * d(rng);
      u0(IDX_C_FORCE + i) = (i % 3 == 2) ? 40.0 + 30.0 * d(rng) : 15.0 * d(rng);
    }
    u0.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ) = dq;
    Eigen::VectorXd x0(CENTROIDAL_STATE_DIM);
    centroidalStateFromBase<double>(*model, Eigen::Vector3d(0.1, -0.2, 0.3), Eigen::Vector3d(cfg.head<3>()),
                                    Eigen::Vector3d(d(rng), d(rng), d(rng)), Eigen::Vector3d(d(rng), d(rng), d(rng)), q, dq, x0);

    auto input = [&](double t) {
      Eigen::VectorXd u = u0;
      u.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ) += t * ddq;
      return u;
    };
    auto f = [&](const Eigen::VectorXd& x, double t) { return Eigen::VectorXd(centroidalFlowMap<double>(*model, x, input(t), contactOffset, gravity)); };
    auto twist = [&](double h) {  // base twist after integrating from 0 to h (RK4, one step)
      const Eigen::VectorXd k1 = f(x0, 0.0), k2 = f(x0 + 0.5 * h * k1, 0.5 * h), k3 = f(x0 + 0.5 * h * k2, 0.5 * h), k4 = f(x0 + h * k3, h);
      const Eigen::VectorXd x = x0 + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
      const Eigen::VectorXd u = input(h);
      const auto c = computeCentroidalQuantities<double>(*model, Eigen::Vector3d(x.segment<3>(IDX_C_EULER)),
                                                         Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>(x.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q)));
      Eigen::Matrix<double, 6, 1> w;
      Eigen::Vector3d omega, v;
      baseVelocityFromMomentum<double>(c, Eigen::Vector3d(x.segment<3>(IDX_C_VCOM)), Eigen::Vector3d(x.segment<3>(IDX_C_ANG)),
                                       Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>(u.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ)), omega, v);
      w << omega, v;
      return w;
    };
    const Eigen::Matrix<double, 6, 1> fd = (twist(delta) - twist(-delta)) / (2.0 * delta);

    Eigen::Vector3d omega, v, domega, acc, domega0, acc0;
    centroidalBaseAcceleration<double>(*model, x0, u0, ddq, contactOffset, gravity, omega, v, domega, acc);
    centroidalBaseAcceleration<double>(*model, x0, u0, Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>::Zero(), contactOffset, gravity,
                                       omega, v, domega0, acc0);
    worstDomega = std::max(worstDomega, (domega - fd.head<3>()).cwiseAbs().maxCoeff());
    worstAcc = std::max(worstAcc, (acc - fd.tail<3>()).cwiseAbs().maxCoeff());
    largestAcc = std::max(largestAcc, acc.norm());
    largestJointTerm = std::max(largestJointTerm, (acc - acc0).norm());
  }
  std::cout << "[baseAccelerationMatchesFiniteDifference] largest difference: linear " << worstAcc << " m/s^2, angular " << worstDomega
            << " rad/s^2 (accelerations up to " << largestAcc << " m/s^2, joint acceleration term up to " << largestJointTerm << " m/s^2)"
            << std::endl;
  EXPECT_LT(worstAcc, 1e-4);
  EXPECT_LT(worstDomega, 1e-4);
  EXPECT_GT(largestJointTerm, 0.1);  // the joint acceleration term is exercised
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
