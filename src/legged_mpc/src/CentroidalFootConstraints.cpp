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

/* ------------------------------------ CentroidalSwingPlaneConstraint ------------------------------------ */

CentroidalSwingPlaneConstraint::CentroidalSwingPlaneConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg,
                                                               double positionGain)
    : ocs2::StateInputConstraint(ocs2::ConstraintOrder::Linear),
      referenceManagerPtr_(std::move(referenceManagerPtr)),
      leg_(leg),
      positionGain_(positionGain) {}

bool CentroidalSwingPlaneConstraint::isActive(ocs2::scalar_t time) const {
  if (referenceManagerPtr_->isInContact(leg_, time)) return false;
  Eigen::Vector3d point, pointRate;
  return referenceManagerPtr_->getFootholdPlan().getSwingPoint(leg_, time, point, pointRate);
}

Eigen::Matrix<double, 2, 3> CentroidalSwingPlaneConstraint::planeBasis() const {
  const Eigen::Vector3d n = referenceManagerPtr_->getFootholdPlan().terrainNormal.normalized();
  const Eigen::Matrix3d rGround2World = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), n).toRotationMatrix();
  return rGround2World.leftCols<2>().transpose();
}

ocs2::vector_t CentroidalSwingPlaneConstraint::getValue(ocs2::scalar_t time, const ocs2::vector_t& /*state*/,
                                                        const ocs2::vector_t& /*input*/, const ocs2::PreComputation& preComp) const {
  const auto& kin = ocs2::cast<CentroidalPreComputation>(preComp);
  Eigen::Vector3d point, pointRate;
  if (!referenceManagerPtr_->getFootholdPlan().getSwingPoint(leg_, time, point, pointRate)) return ocs2::vector_t::Zero(2);
  const Eigen::Matrix<double, 2, 3> T = planeBasis();
  return T * (kin.getFootVelocity(leg_) - pointRate - positionGain_ * (point - kin.getFootPosition(leg_)));
}

ocs2::VectorFunctionLinearApproximation CentroidalSwingPlaneConstraint::getLinearApproximation(ocs2::scalar_t time,
                                                                                               const ocs2::vector_t& state,
                                                                                               const ocs2::vector_t& input,
                                                                                               const ocs2::PreComputation& preComp) const {
  const auto& kin = ocs2::cast<CentroidalPreComputation>(preComp);
  const Eigen::Matrix<double, 2, 3> T = planeBasis();
  ocs2::VectorFunctionLinearApproximation approx;
  approx.f = getValue(time, state, input, preComp);
  approx.dfdx = T * (kin.getFootVelocityDerivativeState(leg_) + positionGain_ * kin.getFootPositionDerivativeState(leg_));
  approx.dfdu = T * kin.getFootVelocityDerivativeInput(leg_);
  return approx;
}

/* --------------------------------------- CentroidalSwingShapeCost --------------------------------------- */

CentroidalSwingShapeCost::CentroidalSwingShapeCost(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg,
                                                   double weight, double endWeightRatio)
    : referenceManagerPtr_(std::move(referenceManagerPtr)), leg_(leg), weight_(weight), endWeightRatio_(endWeightRatio) {}

double CentroidalSwingShapeCost::phaseWeight(double phase, double endWeightRatio) {
  const double sigmaDot = 30.0 * phase * phase * (1.0 - phase) * (1.0 - phase);  // 1.875 at phase 1/2
  return 1.0 / std::max(sigmaDot / 1.875, 1.0 / endWeightRatio);
}

ocs2::scalar_t CentroidalSwingShapeCost::getValue(ocs2::scalar_t time, const ocs2::vector_t& /*state*/, const ocs2::vector_t& /*input*/,
                                                  const ocs2::TargetTrajectories& /*targetTrajectories*/,
                                                  const ocs2::PreComputation& preComp) const {
  const FootholdPlan& plan = referenceManagerPtr_->getFootholdPlan();
  const Eigen::Vector3d n = plan.terrainNormal.normalized();
  const Eigen::Vector3d v = ocs2::cast<CentroidalPreComputation>(preComp).getFootVelocity(leg_);
  const Eigen::Vector3d vPlane = v - n * n.dot(v);
  return 0.5 * weight_ * phaseWeight(plan.getSwingPhase(leg_, time), endWeightRatio_) * vPlane.squaredNorm();
}

ocs2::ScalarFunctionQuadraticApproximation CentroidalSwingShapeCost::getQuadraticApproximation(
    ocs2::scalar_t time, const ocs2::vector_t& /*state*/, const ocs2::vector_t& /*input*/,
    const ocs2::TargetTrajectories& /*targetTrajectories*/, const ocs2::PreComputation& preComp) const {
  const auto& kin = ocs2::cast<CentroidalPreComputation>(preComp);
  const FootholdPlan& plan = referenceManagerPtr_->getFootholdPlan();
  const Eigen::Vector3d n = plan.terrainNormal.normalized();
  const Eigen::Matrix3d P = Eigen::Matrix3d::Identity() - n * n.transpose();
  const double w = weight_ * phaseWeight(plan.getSwingPhase(leg_, time), endWeightRatio_);

  const Eigen::Vector3d f = P * kin.getFootVelocity(leg_);
  const ocs2::matrix_t dfdx = P * kin.getFootVelocityDerivativeState(leg_);
  const ocs2::matrix_t dfdu = P * kin.getFootVelocityDerivativeInput(leg_);

  ocs2::ScalarFunctionQuadraticApproximation approx;
  approx.f = 0.5 * w * f.squaredNorm();
  approx.dfdx.noalias() = w * dfdx.transpose() * f;
  approx.dfdu.noalias() = w * dfdu.transpose() * f;
  approx.dfdxx.noalias() = w * dfdx.transpose() * dfdx;
  approx.dfdux.noalias() = w * dfdu.transpose() * dfdx;
  approx.dfduu.noalias() = w * dfdu.transpose() * dfdu;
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

/* ---------------------------------------- CentroidalFootholdCost ---------------------------------------- */

CentroidalFootholdCost::CentroidalFootholdCost(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg, double weight)
    : referenceManagerPtr_(std::move(referenceManagerPtr)), leg_(leg), weight_(weight) {}

ocs2::scalar_t CentroidalFootholdCost::getValue(ocs2::scalar_t time, const ocs2::vector_t& /*state*/, const ocs2::vector_t& /*input*/,
                                                const ocs2::TargetTrajectories& /*targetTrajectories*/,
                                                const ocs2::PreComputation& preComp) const {
  const FootholdPlan& plan = referenceManagerPtr_->getFootholdPlan();
  const FootholdSegment* foothold = plan.getFoothold(leg_, time);
  if (foothold == nullptr) return 0.0;
  const Eigen::Vector3d n = plan.terrainNormal.normalized();
  const Eigen::Vector3d d = ocs2::cast<CentroidalPreComputation>(preComp).getFootPosition(leg_) - foothold->pos;
  return 0.5 * weight_ * (d - n * n.dot(d)).squaredNorm();
}

ocs2::ScalarFunctionQuadraticApproximation CentroidalFootholdCost::getQuadraticApproximation(
    ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input, const ocs2::TargetTrajectories& /*targetTrajectories*/,
    const ocs2::PreComputation& preComp) const {
  const auto& kin = ocs2::cast<CentroidalPreComputation>(preComp);
  const FootholdPlan& plan = referenceManagerPtr_->getFootholdPlan();
  const FootholdSegment* foothold = plan.getFoothold(leg_, time);
  auto approx = ocs2::ScalarFunctionQuadraticApproximation::Zero(state.size(), input.size());
  if (foothold == nullptr) return approx;
  const Eigen::Vector3d n = plan.terrainNormal.normalized();
  const Eigen::Matrix3d P = Eigen::Matrix3d::Identity() - n * n.transpose();

  const Eigen::Vector3d f = P * (kin.getFootPosition(leg_) - foothold->pos);
  const ocs2::matrix_t dfdx = P * kin.getFootPositionDerivativeState(leg_);   // the foot point does not depend on the input

  approx.f = 0.5 * weight_ * f.squaredNorm();
  approx.dfdx.noalias() = weight_ * dfdx.transpose() * f;
  approx.dfdxx.noalias() = weight_ * dfdx.transpose() * dfdx;
  return approx;
}

}  // namespace legged_mpc
