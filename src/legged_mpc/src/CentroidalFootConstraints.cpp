#include "legged_mpc/CentroidalFootConstraints.h"

#include <algorithm>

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

}  // namespace legged_mpc
