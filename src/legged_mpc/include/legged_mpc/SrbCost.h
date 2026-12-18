#pragma once

#include <memory>

#include <ocs2_core/cost/StateCost.h>
#include <ocs2_core/cost/StateInputCost.h>
#include <ocs2_core/initialization/Initializer.h>

#include "legged_mpc/SrbReferenceManager.h"

namespace legged_mpc {

/** Nominal input of a mode: stance legs share m g vertically, everything else (other forces, joint velocities) zero. */
ocs2::vector_t nominalInput(size_t mode, double mass, double gravity, size_t inputDim = INPUT_DIM);

/**
 * 0.5 (x - x_ref)' Q (x - x_ref) + 0.5 (u - u_nom(mode))' R (u - u_nom(mode))
 * x_ref from the target trajectories, u_nom from the mode at that time. Works for any state and input size whose
 * first inputs are the forces (sizes from Q and R).
 */
class SrbTrackingCost final : public ocs2::StateInputCost {
 public:
  SrbTrackingCost(ocs2::matrix_t Q, ocs2::matrix_t R, std::shared_ptr<const SrbReferenceManager> referenceManagerPtr, double mass,
                  double gravity);
  ~SrbTrackingCost() override = default;
  SrbTrackingCost* clone() const override { return new SrbTrackingCost(*this); }

  ocs2::scalar_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::TargetTrajectories& targetTrajectories, const ocs2::PreComputation& preComp) const override;
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                       const ocs2::vector_t& input,
                                                                       const ocs2::TargetTrajectories& targetTrajectories,
                                                                       const ocs2::PreComputation& preComp) const override;

 private:
  SrbTrackingCost(const SrbTrackingCost& rhs) = default;
  ocs2::matrix_t Q_, R_;
  std::shared_ptr<const SrbReferenceManager> referenceManagerPtr_;
  double mass_, gravity_;
};

/** Terminal cost 0.5 (x - x_ref)' Qf (x - x_ref). */
class SrbFinalCost final : public ocs2::StateCost {
 public:
  explicit SrbFinalCost(ocs2::matrix_t Qf) : Qf_(std::move(Qf)) {}
  ~SrbFinalCost() override = default;
  SrbFinalCost* clone() const override { return new SrbFinalCost(*this); }

  ocs2::scalar_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::TargetTrajectories& targetTrajectories,
                          const ocs2::PreComputation& preComp) const override;
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                       const ocs2::TargetTrajectories& targetTrajectories,
                                                                       const ocs2::PreComputation& preComp) const override;

 private:
  SrbFinalCost(const SrbFinalCost& rhs) = default;
  ocs2::matrix_t Qf_;
};

/** Initial guess: nominal input of the mode, state held constant. */
class SrbInitializer final : public ocs2::Initializer {
 public:
  SrbInitializer(std::shared_ptr<const SrbReferenceManager> referenceManagerPtr, double mass, double gravity,
                 size_t inputDim = INPUT_DIM)
      : referenceManagerPtr_(std::move(referenceManagerPtr)), mass_(mass), gravity_(gravity), inputDim_(inputDim) {}
  ~SrbInitializer() override = default;
  SrbInitializer* clone() const override { return new SrbInitializer(*this); }

  void compute(ocs2::scalar_t time, const ocs2::vector_t& state, ocs2::scalar_t /*nextTime*/, ocs2::vector_t& input,
               ocs2::vector_t& nextState) override {
    input = nominalInput(referenceManagerPtr_->getModeAtTime(time), mass_, gravity_, inputDim_);
    nextState = state;
  }

 private:
  SrbInitializer(const SrbInitializer& rhs) = default;
  std::shared_ptr<const SrbReferenceManager> referenceManagerPtr_;
  double mass_, gravity_;
  size_t inputDim_;
};

}  // namespace legged_mpc
