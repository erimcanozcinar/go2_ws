#include "legged_mpc/SrbCost.h"

namespace legged_mpc {

ocs2::vector_t nominalInput(size_t mode, double mass, double gravity, size_t inputDim) {
  ocs2::vector_t u = ocs2::vector_t::Zero(inputDim);
  const size_t n = numContacts(mode);
  if (n == 0) return u;
  const double fz = mass * gravity / static_cast<double>(n);
  for (size_t i = 0; i < NUM_LEGS; i++) {
    if ((mode >> i) & 1u) u(3 * i + 2) = fz;
  }
  return u;
}

/* ------------------------------------------- SrbTrackingCost ------------------------------------------- */

SrbTrackingCost::SrbTrackingCost(ocs2::matrix_t Q, ocs2::matrix_t R, std::shared_ptr<const SrbReferenceManager> referenceManagerPtr,
                                 double mass, double gravity)
    : Q_(std::move(Q)), R_(std::move(R)), referenceManagerPtr_(std::move(referenceManagerPtr)), mass_(mass), gravity_(gravity) {}

ocs2::scalar_t SrbTrackingCost::getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                                         const ocs2::TargetTrajectories& targetTrajectories,
                                         const ocs2::PreComputation& /*preComp*/) const {
  const ocs2::vector_t dx = state - targetTrajectories.getDesiredState(time);
  const ocs2::vector_t du = input - nominalInput(referenceManagerPtr_->getModeAtTime(time), mass_, gravity_, input.size());
  return 0.5 * dx.dot(Q_ * dx) + 0.5 * du.dot(R_ * du);
}

ocs2::ScalarFunctionQuadraticApproximation SrbTrackingCost::getQuadraticApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                                      const ocs2::vector_t& input,
                                                                                      const ocs2::TargetTrajectories& targetTrajectories,
                                                                                      const ocs2::PreComputation& /*preComp*/) const {
  const ocs2::vector_t dx = state - targetTrajectories.getDesiredState(time);
  const ocs2::vector_t du = input - nominalInput(referenceManagerPtr_->getModeAtTime(time), mass_, gravity_, input.size());

  ocs2::ScalarFunctionQuadraticApproximation L;
  L.dfdxx = Q_;
  L.dfduu = R_;
  L.dfdux = ocs2::matrix_t::Zero(input.size(), state.size());
  L.dfdx = Q_ * dx;
  L.dfdu = R_ * du;
  L.f = 0.5 * dx.dot(L.dfdx) + 0.5 * du.dot(L.dfdu);
  return L;
}

/* --------------------------------------------- SrbFinalCost -------------------------------------------- */

ocs2::scalar_t SrbFinalCost::getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::TargetTrajectories& targetTrajectories,
                                      const ocs2::PreComputation& /*preComp*/) const {
  const ocs2::vector_t dx = state - targetTrajectories.getDesiredState(time);
  return 0.5 * dx.dot(Qf_ * dx);
}

ocs2::ScalarFunctionQuadraticApproximation SrbFinalCost::getQuadraticApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                                   const ocs2::TargetTrajectories& targetTrajectories,
                                                                                   const ocs2::PreComputation& /*preComp*/) const {
  const ocs2::vector_t dx = state - targetTrajectories.getDesiredState(time);
  ocs2::ScalarFunctionQuadraticApproximation Phi;
  Phi.dfdxx = Qf_;
  Phi.dfdx = Qf_ * dx;
  Phi.f = 0.5 * dx.dot(Phi.dfdx);
  return Phi;
}

}  // namespace legged_mpc
