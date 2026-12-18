// Foot kinematics and foot constraints of the centroidal model: base velocity from the momentum, foot velocities against
// the time derivative of the foot positions, constraint values and derivatives against finite differences.
#include <gtest/gtest.h>

#include <chrono>
#include <random>

#include <ocs2_robotic_tools/common/RotationTransforms.h>

#include "legged_mpc/CentroidalFootConstraints.h"
#include "legged_mpc/CentroidalModel.h"
#include "legged_mpc/CentroidalPreComputation.h"
#include "legged_mpc/SrbModelParams.h"

using namespace legged_mpc;
using ocs2::vector_t;

namespace {
const ocs2::RequestSet REQUEST_VALUE = ocs2::Request::Constraint;
const ocs2::RequestSet REQUEST_ALL = ocs2::Request::Constraint + ocs2::Request::Approximation;
constexpr double GAIN = 20.0;  // swing height position gain [1/s]

class CentroidalFootTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    static RigidBodyModel<double> modelInstance(GO2_URDF_FILE, ReferenceFrame::GLOBAL);
    model = &modelInstance;
    nominal = computeSrbModelParams(GO2_URDF_FILE, 0.30);
    preComp.reset(new CentroidalPreComputation(GO2_URDF_FILE, "/tmp/legged_mpc/test_centroidal", true, false));

    // trot support: RF and LH in contact, LF and RH swinging over [0, 0.3] s on inclined ground
    FootholdPlan plan;
    plan.terrainNormal = Eigen::Vector3d(0.1, -0.05, 1.0).normalized();
    for (size_t i = 0; i < NUM_LEGS; i++) plan.swings[i].push_back({0.0, 0.3, 0.02, 0.08, 0.03});
    contact_flag_t flags = {true, false, false, true};
    ocs2::ModeSchedule modeSchedule({}, {contactFlagsToMode(flags)});
    ocs2::TargetTrajectories target({0.0}, {vector_t::Zero(CENTROIDAL_STATE_DIM)}, {vector_t::Zero(CENTROIDAL_INPUT_DIM)});
    referenceManager.reset(new SrbReferenceManager(target, modeSchedule, plan));
  }
  static void TearDownTestSuite() { preComp.reset(); referenceManager.reset(); }

  double uniform() { return std::uniform_real_distribution<double>(-1.0, 1.0)(rng); }

  vector_t randomState() {
    vector_t x(CENTROIDAL_STATE_DIM);
    x << 0.5 * uniform(), 0.5 * uniform(), 0.3 * uniform(),      // CoM velocity
        0.05 * uniform(), 0.05 * uniform(), 0.05 * uniform(),    // k / m
        uniform(), uniform(), 0.3 + 0.05 * uniform(),            // base position
        3.0 * uniform(), 0.4 * uniform(), 0.4 * uniform(),       // yaw, pitch, roll
        nominal.nominalJointPos;
    for (int i = 0; i < CENTROIDAL_NUM_JOINTS; i++) x(IDX_C_Q + i) += 0.4 * uniform();
    return x;
  }
  vector_t randomInput() {
    vector_t u(CENTROIDAL_INPUT_DIM);
    for (int i = 0; i < 12; i++) u(i) = 50.0 * uniform();
    for (int i = 0; i < CENTROIDAL_NUM_JOINTS; i++) u(IDX_C_DQ + i) = 3.0 * uniform();
    return u;
  }

  // Base velocity (equation 5) in double
  static void baseVelocity(const vector_t& x, const vector_t& u, Eigen::Vector3d& omega, Eigen::Vector3d& vBase) {
    const auto c = computeCentroidalQuantities<double>(*model, Eigen::Vector3d(x.segment<3>(IDX_C_EULER)),
                                                       Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>(x.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q)));
    baseVelocityFromMomentum<double>(c, Eigen::Vector3d(x.segment<3>(IDX_C_VCOM)), Eigen::Vector3d(x.segment<3>(IDX_C_ANG)),
                                     Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>(u.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ)), omega, vBase);
  }

  // Pose part of the state after moving for dt with the model's own velocities (momentum part unchanged)
  static vector_t movePose(const vector_t& x, const vector_t& u, double dt) {
    Eigen::Vector3d omega, vBase;
    baseVelocity(x, u, omega, vBase);
    const Eigen::Matrix3d R0 = ocs2::getRotationMatrixFromZyxEulerAngles<double>(Eigen::Vector3d(x.segment<3>(IDX_C_EULER)));
    const Eigen::Matrix3d R = Eigen::AngleAxisd(omega.norm() * dt, omega.normalized()).toRotationMatrix() * R0;
    vector_t xNew = x;
    xNew.segment<3>(IDX_C_POS) += dt * vBase;
    xNew.segment<3>(IDX_C_EULER) << std::atan2(R(1, 0), R(0, 0)), -std::asin(R(2, 0)), std::atan2(R(2, 1), R(2, 2));
    xNew.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q) += dt * u.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ);
    return xNew;
  }

  static RigidBodyModel<double>* model;
  static SrbModelParams nominal;
  static std::unique_ptr<CentroidalPreComputation> preComp;
  static std::shared_ptr<SrbReferenceManager> referenceManager;
  std::mt19937 rng{7};
};
RigidBodyModel<double>* CentroidalFootTest::model = nullptr;
SrbModelParams CentroidalFootTest::nominal;
std::unique_ptr<CentroidalPreComputation> CentroidalFootTest::preComp;
std::shared_ptr<SrbReferenceManager> CentroidalFootTest::referenceManager;
}  // namespace

// Base velocity -> momentum (A u) -> base velocity
TEST_F(CentroidalFootTest, baseVelocityRoundTrip) {
  double worst = 0.0;
  for (int k = 0; k < 100; k++) {
    vector_t x = randomState();
    const vector_t u = randomInput();
    Eigen::Matrix<double, CENTROIDAL_GEN_VEL_DIM, 1> genVel;
    genVel << uniform(), uniform(), uniform(), uniform(), uniform(), uniform(), u.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ);
    const auto c = computeCentroidalQuantities<double>(*model, Eigen::Vector3d(x.segment<3>(IDX_C_EULER)),
                                                       Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>(x.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q)));
    const Eigen::Matrix<double, 6, 1> h = c.A * genVel;  // [k; l]
    x.segment<3>(IDX_C_VCOM) = h.tail<3>() / c.mass;
    x.segment<3>(IDX_C_ANG) = h.head<3>() / c.mass;
    Eigen::Vector3d omega, vBase;
    baseVelocity(x, u, omega, vBase);
    worst = std::max({worst, (omega - genVel.head<3>()).cwiseAbs().maxCoeff(), (vBase - genVel.segment<3>(3)).cwiseAbs().maxCoeff()});
  }
  std::cout << "[baseVelocityRoundTrip] largest difference " << worst << std::endl;
  EXPECT_LT(worst, 1e-10);
}

// Pure translation: no angular momentum, joints at rest -> every foot moves with the CoM velocity
TEST_F(CentroidalFootTest, pureTranslation) {
  vector_t x = randomState();
  x.segment<3>(IDX_C_ANG).setZero();
  vector_t u = vector_t::Zero(CENTROIDAL_INPUT_DIM);
  preComp->request(REQUEST_VALUE, 0.0, x, u);
  for (size_t i = 0; i < NUM_LEGS; i++) {
    EXPECT_LT((preComp->getFootVelocity(i) - x.segment<3>(IDX_C_VCOM)).cwiseAbs().maxCoeff(), 1e-10);
  }
}

// Foot velocity = time derivative of the foot position along the motion given by the model's base and joint velocities
TEST_F(CentroidalFootTest, footVelocityIsPositionDerivative) {
  const double dt = 1e-6;
  double worst = 0.0;
  for (int k = 0; k < 50; k++) {
    const vector_t x = randomState(), u = randomInput();
    std::array<Eigen::Vector3d, NUM_LEGS> plus, minus;
    preComp->request(REQUEST_VALUE, 0.0, movePose(x, u, dt), u);
    for (size_t i = 0; i < NUM_LEGS; i++) plus[i] = preComp->getFootPosition(i);
    preComp->request(REQUEST_VALUE, 0.0, movePose(x, u, -dt), u);
    for (size_t i = 0; i < NUM_LEGS; i++) minus[i] = preComp->getFootPosition(i);
    preComp->request(REQUEST_VALUE, 0.0, x, u);
    for (size_t i = 0; i < NUM_LEGS; i++) {
      worst = std::max(worst, (preComp->getFootVelocity(i) - (plus[i] - minus[i]) / (2.0 * dt)).cwiseAbs().maxCoeff());
    }
  }
  std::cout << "[footVelocityIsPositionDerivative] largest difference " << worst << " m/s" << std::endl;
  EXPECT_LT(worst, 1e-6);
}

// Generated foot positions = project leg kinematics in double, placed with the base pose
TEST_F(CentroidalFootTest, footPositionMatchesLegKinematics) {
  double worst = 0.0;
  for (int k = 0; k < 50; k++) {
    const vector_t x = randomState(), u = randomInput();
    preComp->request(REQUEST_VALUE, 0.0, x, u);
    const Eigen::Matrix3d R = ocs2::getRotationMatrixFromZyxEulerAngles<double>(Eigen::Vector3d(x.segment<3>(IDX_C_EULER)));
    for (size_t i = 0; i < NUM_LEGS; i++) {
      const Eigen::Vector3d s = x.segment<3>(IDX_C_POS) + R * makeLeg<double>(i).calcFootPos(Eigen::Vector3d(x.segment<3>(IDX_C_Q + 3 * i)), FrameType::BASE);
      worst = std::max(worst, (preComp->getFootPosition(i) - s).cwiseAbs().maxCoeff());
    }
  }
  EXPECT_LT(worst, 1e-12);
}

// Active legs follow the mode schedule; values and linear approximations against finite differences
TEST_F(CentroidalFootTest, constraintsMatchFiniteDifferences) {
  const double eps = 1e-6, time = 0.1;
  double worst = 0.0;
  for (size_t leg = 0; leg < NUM_LEGS; leg++) {
    const bool inContact = (leg == 0 || leg == 3);
    CentroidalStanceFootConstraint stance(referenceManager, leg);
    CentroidalSwingHeightConstraint swing(referenceManager, leg, GAIN);
    EXPECT_EQ(stance.isActive(time), inContact);
    EXPECT_EQ(swing.isActive(time), !inContact);

    const ocs2::StateInputConstraint* constraints[2] = {&stance, &swing};
    for (const auto* constraint : constraints) {
      for (int k = 0; k < 10; k++) {
        const vector_t x = randomState(), u = randomInput();
        preComp->request(REQUEST_ALL, time, x, u);
        const auto approx = constraint->getLinearApproximation(time, x, u, *preComp);
        ASSERT_EQ(approx.dfdx.cols(), CENTROIDAL_STATE_DIM);
        ASSERT_EQ(approx.dfdu.cols(), CENTROIDAL_INPUT_DIM);
        ASSERT_EQ(approx.f.size(), constraint->getNumConstraints(time));
        EXPECT_LT((approx.f - constraint->getValue(time, x, u, *preComp)).cwiseAbs().maxCoeff(), 1e-12);

        auto value = [&](const vector_t& xx, const vector_t& uu) {
          preComp->request(REQUEST_VALUE, time, xx, uu);
          return vector_t(constraint->getValue(time, xx, uu, *preComp));
        };
        for (int i = 0; i < x.size(); i++) {
          vector_t xp = x, xm = x;
          xp(i) += eps;
          xm(i) -= eps;
          worst = std::max(worst, (approx.dfdx.col(i) - (value(xp, u) - value(xm, u)) / (2.0 * eps)).cwiseAbs().maxCoeff());
        }
        for (int i = 0; i < u.size(); i++) {
          vector_t up = u, um = u;
          up(i) += eps;
          um(i) -= eps;
          worst = std::max(worst, (approx.dfdu.col(i) - (value(x, up) - value(x, um)) / (2.0 * eps)).cwiseAbs().maxCoeff());
        }
      }
    }
  }
  std::cout << "[constraintsMatchFiniteDifferences] largest difference " << worst << std::endl;
  EXPECT_LT(worst, 1e-5);
}

// Swing shape cost: active in swing only, gradient against finite differences, Gauss-Newton Hessian, phase weight
TEST_F(CentroidalFootTest, swingShapeCost) {
  const double eps = 1e-6, time = 0.1, weight = 3.0, ratio = 20.0;
  const ocs2::TargetTrajectories noTargets;
  const ocs2::RequestSet requestCost = ocs2::Request::Cost, requestCostApprox = ocs2::Request::Cost + ocs2::Request::Approximation;
  double worst = 0.0;
  for (size_t leg = 0; leg < NUM_LEGS; leg++) {
    CentroidalSwingShapeCost cost(referenceManager, leg, weight, ratio);
    EXPECT_EQ(cost.isActive(time), !(leg == 0 || leg == 3));
    for (int k = 0; k < 10; k++) {
      const vector_t x = randomState(), u = randomInput();
      preComp->request(requestCostApprox, time, x, u);
      const auto approx = cost.getQuadraticApproximation(time, x, u, noTargets, *preComp);
      const Eigen::Vector3d n = referenceManager->getFootholdPlan().terrainNormal.normalized();
      const Eigen::Vector3d v = preComp->getFootVelocity(leg);
      const double expected = 0.5 * weight * CentroidalSwingShapeCost::phaseWeight(time / 0.3, ratio) * (v - n * n.dot(v)).squaredNorm();
      EXPECT_NEAR(approx.f, expected, 1e-12);
      EXPECT_NEAR(cost.getValue(time, x, u, noTargets, *preComp), expected, 1e-12);
      EXPECT_GE(Eigen::SelfAdjointEigenSolver<ocs2::matrix_t>(approx.dfduu).eigenvalues().minCoeff(), -1e-9);

      auto value = [&](const vector_t& xx, const vector_t& uu) {
        preComp->request(requestCost, time, xx, uu);
        return cost.getValue(time, xx, uu, noTargets, *preComp);
      };
      for (int i = 0; i < x.size(); i++) {
        vector_t xp = x, xm = x;
        xp(i) += eps;
        xm(i) -= eps;
        worst = std::max(worst, std::abs(approx.dfdx(i) - (value(xp, u) - value(xm, u)) / (2.0 * eps)));
      }
      for (int i = 0; i < u.size(); i++) {
        vector_t up = u, um = u;
        up(i) += eps;
        um(i) -= eps;
        worst = std::max(worst, std::abs(approx.dfdu(i) - (value(x, up) - value(x, um)) / (2.0 * eps)));
      }
    }
  }
  std::cout << "[swingShapeCost] largest gradient difference " << worst << std::endl;
  EXPECT_LT(worst, 1e-5);

  // 1 / w is the velocity profile of the trajectory layer's polynomial where the weight is not capped
  EXPECT_NEAR(CentroidalSwingShapeCost::phaseWeight(0.5, ratio), 1.0, 1e-12);
  EXPECT_NEAR(CentroidalSwingShapeCost::phaseWeight(0.0, ratio), ratio, 1e-12);
  EXPECT_NEAR(CentroidalSwingShapeCost::phaseWeight(1.0, ratio), ratio, 1e-12);
  for (double s : {0.2, 0.35, 0.5, 0.7, 0.8}) {
    EXPECT_NEAR(1.0 / CentroidalSwingShapeCost::phaseWeight(s, ratio), 30.0 * s * s * (1.0 - s) * (1.0 - s) / 1.875, 1e-12);
  }
}

// Swing height constraint is zero exactly when the foot follows the profile along the terrain normal
TEST_F(CentroidalFootTest, swingHeightValue) {
  const size_t leg = 1;  // LF swings
  const double time = 0.12;
  CentroidalSwingHeightConstraint swing(referenceManager, leg, GAIN);
  const FootholdPlan& plan = referenceManager->getFootholdPlan();
  const Eigen::Vector3d n = plan.terrainNormal.normalized();
  double height, heightRate;
  plan.getSwingHeight(leg, time, height, heightRate);
  for (int k = 0; k < 20; k++) {
    const vector_t x = randomState(), u = randomInput();
    preComp->request(REQUEST_VALUE, time, x, u);
    const double expected = n.dot(preComp->getFootVelocity(leg)) - heightRate - GAIN * (height - n.dot(preComp->getFootPosition(leg)));
    EXPECT_NEAR(swing.getValue(time, x, u, *preComp)(0), expected, 1e-12);
  }
  EXPECT_GT(std::abs(heightRate), 1e-3);  // the profile is moving at this time, so the reference is not trivially zero
}

// Cost of one evaluation in the solver: values, and values with the Jacobian
TEST_F(CentroidalFootTest, timing) {
  const int n = 2000;
  const vector_t x = randomState(), u = randomInput();
  auto run = [&](ocs2::RequestSet request) {
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < n; k++) preComp->request(request, 0.0, x, u);
    return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / n;
  };
  std::cout << "[timing] values " << run(REQUEST_VALUE) << " us, values + Jacobian " << run(REQUEST_ALL) << " us" << std::endl;
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
