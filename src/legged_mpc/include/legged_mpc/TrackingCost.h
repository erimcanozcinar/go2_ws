#pragma once

#include <memory>

#include <ocs2_core/cost/StateCost.h>
#include <ocs2_core/cost/StateInputCost.h>
#include <ocs2_core/initialization/Initializer.h>

#include "legged_mpc/MpcReferenceManager.h"

namespace legged_mpc {

/** Nominal input of a mode: stance legs share m g vertically, everything else (other forces, joint velocities) zero. */
ocs2::vector_t nominalInput(size_t mode, double mass, double gravity, size_t inputDim = CENTROIDAL_INPUT_DIM);

/**
 * 0.5 (x - x_ref)' Q (x - x_ref) + 0.5 (u - u_nom(mode))' R (u - u_nom(mode))
 * x_ref from the target trajectories, u_nom from the mode at that time. Works for any state and input size whose
 * first inputs are the forces (sizes from Q and R).
 */
class TrackingCost final : public ocs2::StateInputCost {
 public:
  TrackingCost(ocs2::matrix_t Q, ocs2::matrix_t R, std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, double mass,
                  double gravity);
  ~TrackingCost() override = default;
  TrackingCost* clone() const override { return new TrackingCost(*this); }

  ocs2::scalar_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::TargetTrajectories& targetTrajectories, const ocs2::PreComputation& preComp) const override;
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                       const ocs2::vector_t& input,
                                                                       const ocs2::TargetTrajectories& targetTrajectories,
                                                                       const ocs2::PreComputation& preComp) const override;

 private:
  TrackingCost(const TrackingCost& rhs) = default;
  ocs2::matrix_t Q_, R_;
  std::shared_ptr<const MpcReferenceManager> referenceManagerPtr_;
  double mass_, gravity_;
};

/** Terminal cost 0.5 (x - x_ref)' Qf (x - x_ref). */
class FinalCost final : public ocs2::StateCost {
 public:
  explicit FinalCost(ocs2::matrix_t Qf) : Qf_(std::move(Qf)) {}
  ~FinalCost() override = default;
  FinalCost* clone() const override { return new FinalCost(*this); }

  ocs2::scalar_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::TargetTrajectories& targetTrajectories,
                          const ocs2::PreComputation& preComp) const override;
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                       const ocs2::TargetTrajectories& targetTrajectories,
                                                                       const ocs2::PreComputation& preComp) const override;

 private:
  FinalCost(const FinalCost& rhs) = default;
  ocs2::matrix_t Qf_;
};

/** Initial guess: nominal input of the mode, state held constant. */
class NominalInitializer final : public ocs2::Initializer {
 public:
  NominalInitializer(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, double mass, double gravity,
                 size_t inputDim = CENTROIDAL_INPUT_DIM)
      : referenceManagerPtr_(std::move(referenceManagerPtr)), mass_(mass), gravity_(gravity), inputDim_(inputDim) {}
  ~NominalInitializer() override = default;
  NominalInitializer* clone() const override { return new NominalInitializer(*this); }

  void compute(ocs2::scalar_t time, const ocs2::vector_t& state, ocs2::scalar_t /*nextTime*/, ocs2::vector_t& input,
               ocs2::vector_t& nextState) override {
    input = nominalInput(referenceManagerPtr_->getModeAtTime(time), mass_, gravity_, inputDim_);
    nextState = state;
  }

 private:
  NominalInitializer(const NominalInitializer& rhs) = default;
  std::shared_ptr<const MpcReferenceManager> referenceManagerPtr_;
  double mass_, gravity_;
  size_t inputDim_;
};

}  // namespace legged_mpc
