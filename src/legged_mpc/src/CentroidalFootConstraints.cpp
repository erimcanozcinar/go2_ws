#include "legged_mpc/CentroidalFootConstraints.h"

#include <algorithm>

#include <Eigen/Geometry>

#include "legged_mpc/CentroidalPreComputation.h"

namespace legged_mpc {

/* ------------------------------------ CentroidalStanceFootConstraint ------------------------------------ */

CentroidalStanceFootConstraint::CentroidalStanceFootConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg)
    : ocs2::StateInputConstraint(ocs2::ConstraintOrder::Linear), referenceManagerPtr_(std::move(referenceManagerPtr)), leg_(leg) {}

ocs2::vector_t CentroidalStanceFootConstraint::getValue(ocs2::scalar_t /*time*/, const ocs2::vector_t& /*state*/,
                                                        const ocs2::vector_t& /*input*/, const ocs2::PreComputation& preComp) const {
  return ocs2::cast<CentroidalPreComputation>(preComp).getFootVelocity(leg_);
}

ocs2::VectorFunctionLinearApproximation CentroidalStanceFootConstraint::getLinearApproximation(ocs2::scalar_t /*time*/,
                                                                                               const ocs2::vector_t& /*state*/,
                                                                                               const ocs2::vector_t& /*input*/,
                                                                                               const ocs2::PreComputation& preComp) const {
  const auto& kin = ocs2::cast<CentroidalPreComputation>(preComp);
  ocs2::VectorFunctionLinearApproximation approx;
  approx.f = kin.getFootVelocity(leg_);
  approx.dfdx = kin.getFootVelocityDerivativeState(leg_);
  approx.dfdu = kin.getFootVelocityDerivativeInput(leg_);
  return approx;
}

/* ----------------------------------- CentroidalSwingHeightConstraint ------------------------------------ */

CentroidalSwingHeightConstraint::CentroidalSwingHeightConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg,
                                                                 double positionGain)
    : ocs2::StateInputConstraint(ocs2::ConstraintOrder::Linear),
      referenceManagerPtr_(std::move(referenceManagerPtr)),
      leg_(leg),
      positionGain_(positionGain) {}

ocs2::vector_t CentroidalSwingHeightConstraint::getValue(ocs2::scalar_t time, const ocs2::vector_t& /*state*/,
                                                         const ocs2::vector_t& /*input*/, const ocs2::PreComputation& preComp) const {
  const auto& kin = ocs2::cast<CentroidalPreComputation>(preComp);
  const FootholdPlan& plan = referenceManagerPtr_->getFootholdPlan();
  const Eigen::Vector3d n = plan.terrainNormal.normalized();
  double height, heightRate;
  plan.getSwingHeight(leg_, time, height, heightRate);
  ocs2::vector_t value(1);
  value(0) = n.dot(kin.getFootVelocity(leg_)) - heightRate - positionGain_ * (height - n.dot(kin.getFootPosition(leg_)));
  return value;
}

ocs2::VectorFunctionLinearApproximation CentroidalSwingHeightConstraint::getLinearApproximation(ocs2::scalar_t time,
                                                                                                const ocs2::vector_t& state,
                                                                                                const ocs2::vector_t& input,
                                                                                                const ocs2::PreComputation& preComp) const {
  const auto& kin = ocs2::cast<CentroidalPreComputation>(preComp);
  const Eigen::Vector3d n = referenceManagerPtr_->getFootholdPlan().terrainNormal.normalized();
  ocs2::VectorFunctionLinearApproximation approx;
  approx.f = getValue(time, state, input, preComp);
  approx.dfdx = n.transpose() * (kin.getFootVelocityDerivativeState(leg_) + positionGain_ * kin.getFootPositionDerivativeState(leg_));
  approx.dfdu = n.transpose() * kin.getFootVelocityDerivativeInput(leg_);
  return approx;
}

/* -------------------------------------- CentroidalSwingTrackingCost ------------------------------------- */

namespace {
/** Rows: the two unit vectors that span the terrain plane (x and y axis of the trajectory layer's ground frame). */
Eigen::Matrix<double, 2, 3> terrainPlaneBasis(const Eigen::Vector3d& terrainNormal) {
  const Eigen::Matrix3d rGround2World =
      Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), terrainNormal.normalized()).toRotationMatrix();
  return rGround2World.leftCols<2>().transpose();
}
}  // namespace

CentroidalSwingTrackingCost::CentroidalSwingTrackingCost(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg,
                                                         double positionWeight, double velocityWeight)
    : referenceManagerPtr_(std::move(referenceManagerPtr)), leg_(leg), positionWeight_(positionWeight), velocityWeight_(velocityWeight) {}

bool CentroidalSwingTrackingCost::isActive(ocs2::scalar_t time) const {
  if (referenceManagerPtr_->isInContact(leg_, time)) return false;
  Eigen::Vector3d point, pointRate;
  return referenceManagerPtr_->getFootholdPlan().getSwingPoint(leg_, time, point, pointRate);
}

ocs2::scalar_t CentroidalSwingTrackingCost::getValue(ocs2::scalar_t time, const ocs2::vector_t& /*state*/, const ocs2::vector_t& /*input*/,
                                                     const ocs2::TargetTrajectories& /*targetTrajectories*/,
                                                     const ocs2::PreComputation& preComp) const {
  const auto& kin = ocs2::cast<CentroidalPreComputation>(preComp);
  const FootholdPlan& plan = referenceManagerPtr_->getFootholdPlan();
  Eigen::Vector3d point, pointRate;
  if (!plan.getSwingPoint(leg_, time, point, pointRate)) return 0.0;
  const Eigen::Matrix<double, 2, 3> T = terrainPlaneBasis(plan.terrainNormal);
  const Eigen::Vector2d ep = T * (kin.getFootPosition(leg_) - point);
  const Eigen::Vector2d ev = T * (kin.getFootVelocity(leg_) - pointRate);
  return 0.5 * positionWeight_ * ep.squaredNorm() + 0.5 * velocityWeight_ * ev.squaredNorm();
}

ocs2::ScalarFunctionQuadraticApproximation CentroidalSwingTrackingCost::getQuadraticApproximation(
    ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input, const ocs2::TargetTrajectories& /*targetTrajectories*/,
    const ocs2::PreComputation& preComp) const {
  const auto& kin = ocs2::cast<CentroidalPreComputation>(preComp);
  const FootholdPlan& plan = referenceManagerPtr_->getFootholdPlan();
  auto approx = ocs2::ScalarFunctionQuadraticApproximation::Zero(state.size(), input.size());
  Eigen::Vector3d point, pointRate;
  if (!plan.getSwingPoint(leg_, time, point, pointRate)) return approx;
  const Eigen::Matrix<double, 2, 3> T = terrainPlaneBasis(plan.terrainNormal);

  const Eigen::Vector2d ep = T * (kin.getFootPosition(leg_) - point);
  const Eigen::Vector2d ev = T * (kin.getFootVelocity(leg_) - pointRate);
  const ocs2::matrix_t depdx = T * kin.getFootPositionDerivativeState(leg_);  // the foot point does not depend on the input
  const ocs2::matrix_t devdx = T * kin.getFootVelocityDerivativeState(leg_);
  const ocs2::matrix_t devdu = T * kin.getFootVelocityDerivativeInput(leg_);

  approx.f = 0.5 * positionWeight_ * ep.squaredNorm() + 0.5 * velocityWeight_ * ev.squaredNorm();
  approx.dfdx.noalias() = positionWeight_ * depdx.transpose() * ep + velocityWeight_ * devdx.transpose() * ev;
  approx.dfdu.noalias() = velocityWeight_ * devdu.transpose() * ev;
  approx.dfdxx.noalias() = positionWeight_ * depdx.transpose() * depdx + velocityWeight_ * devdx.transpose() * devdx;
  approx.dfdux.noalias() = velocityWeight_ * devdu.transpose() * devdx;
  approx.dfduu.noalias() = velocityWeight_ * devdu.transpose() * devdu;
  return approx;
}

}  // namespace legged_mpc
