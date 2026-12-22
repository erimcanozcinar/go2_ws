#include "legged_mpc/ForceConstraints.h"

namespace legged_mpc {

/* ----------------------------------------- ZeroForceConstraint ----------------------------------------- */

ZeroForceConstraint::ZeroForceConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg)
    : ocs2::StateInputConstraint(ocs2::ConstraintOrder::Linear), referenceManagerPtr_(std::move(referenceManagerPtr)), leg_(leg) {}

bool ZeroForceConstraint::isActive(ocs2::scalar_t time) const {
  return !referenceManagerPtr_->isInContact(leg_, time);
}

ocs2::vector_t ZeroForceConstraint::getValue(ocs2::scalar_t /*time*/, const ocs2::vector_t& /*state*/, const ocs2::vector_t& input,
                                             const ocs2::PreComputation& /*preComp*/) const {
  return input.segment<3>(3 * leg_);
}

ocs2::VectorFunctionLinearApproximation ZeroForceConstraint::getLinearApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                                    const ocs2::vector_t& input,
                                                                                    const ocs2::PreComputation& preComp) const {
  auto approx = ocs2::VectorFunctionLinearApproximation::Zero(3, state.size(), input.size());
  approx.f = getValue(time, state, input, preComp);
  approx.dfdu.middleCols<3>(3 * leg_).setIdentity();
  return approx;
}

/* -------------------------------------- FrictionPyramidConstraint -------------------------------------- */

FrictionPyramidConstraint::FrictionPyramidConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg,
                                                     Config config)
    : ocs2::StateInputConstraint(ocs2::ConstraintOrder::Linear),
      referenceManagerPtr_(std::move(referenceManagerPtr)),
      leg_(leg),
      config_(config) {}

bool FrictionPyramidConstraint::isActive(ocs2::scalar_t time) const {
  return referenceManagerPtr_->isInContact(leg_, time);
}

void FrictionPyramidConstraint::computeCoefficients(Eigen::Matrix<double, 6, 3>& C, Eigen::Matrix<double, 6, 1>& d) const {
  // Terrain frame: same construction as the WBC friction cone (FrictionConeTask::updateConeMatrix)
  const Eigen::Vector3d n = referenceManagerPtr_->getFootholdPlan().terrainNormal.normalized();
  Eigen::Vector3d t1 = Eigen::Vector3d::UnitX() - n.x() * n;
  if (t1.norm() < 1e-6) t1 = Eigen::Vector3d::UnitY() - n.y() * n;
  t1.normalize();
  const Eigen::Vector3d t2 = n.cross(t1);
  const double mu = config_.frictionCoefficient;

  C.row(0) = (mu * n - t1).transpose();
  C.row(1) = (mu * n + t1).transpose();
  C.row(2) = (mu * n - t2).transpose();
  C.row(3) = (mu * n + t2).transpose();
  C.row(4) = n.transpose();
  C.row(5) = -n.transpose();
  d << 0.0, 0.0, 0.0, 0.0, -config_.fMin, config_.fMax;
}

ocs2::vector_t FrictionPyramidConstraint::getValue(ocs2::scalar_t /*time*/, const ocs2::vector_t& /*state*/, const ocs2::vector_t& input,
                                                   const ocs2::PreComputation& /*preComp*/) const {
  Eigen::Matrix<double, 6, 3> C;
  Eigen::Matrix<double, 6, 1> d;
  computeCoefficients(C, d);
  return C * input.segment<3>(3 * leg_) + d;
}

ocs2::VectorFunctionLinearApproximation FrictionPyramidConstraint::getLinearApproximation(ocs2::scalar_t /*time*/,
                                                                                          const ocs2::vector_t& state,
                                                                                          const ocs2::vector_t& input,
                                                                                          const ocs2::PreComputation& /*preComp*/) const {
  Eigen::Matrix<double, 6, 3> C;
  Eigen::Matrix<double, 6, 1> d;
  computeCoefficients(C, d);
  auto approx = ocs2::VectorFunctionLinearApproximation::Zero(6, state.size(), input.size());
  approx.f = C * input.segment<3>(3 * leg_) + d;
  approx.dfdu.middleCols<3>(3 * leg_) = C;
  return approx;
}

}  // namespace legged_mpc
