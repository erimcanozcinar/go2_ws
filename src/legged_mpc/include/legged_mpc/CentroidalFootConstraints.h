#pragma once

#include <memory>

#include <ocs2_core/constraint/StateInputConstraint.h>
#include <ocs2_core/cost/StateInputCost.h>

#include "legged_mpc/MpcReferenceManager.h"

namespace legged_mpc {

// Foot constraints of the centroidal model (Liu, Xiao, Li 2024, equation 7). Foot positions, velocities and their
// derivatives come from CentroidalPreComputation, which must be the problem's precomputation.

/** Stance leg: the foot does not move, s_dot = 0 (3 state-input equalities, active while the leg is in contact). */
class CentroidalStanceFootConstraint final : public ocs2::StateInputConstraint {
 public:
  CentroidalStanceFootConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg);
  ~CentroidalStanceFootConstraint() override = default;
  CentroidalStanceFootConstraint* clone() const override { return new CentroidalStanceFootConstraint(*this); }

  bool isActive(ocs2::scalar_t time) const override { return referenceManagerPtr_->isInContact(leg_, time); }
  size_t getNumConstraints(ocs2::scalar_t /*time*/) const override { return 3; }
  ocs2::vector_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::PreComputation& preComp) const override;
  ocs2::VectorFunctionLinearApproximation getLinearApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                 const ocs2::vector_t& input,
                                                                 const ocs2::PreComputation& preComp) const override;

 private:
  CentroidalStanceFootConstraint(const CentroidalStanceFootConstraint& rhs) = default;
  std::shared_ptr<const MpcReferenceManager> referenceManagerPtr_;
  size_t leg_;
};

/**
 * Swing leg: the foot point follows the height profile of the foothold plan along the terrain normal n (1 state-input
 * equality, active while the leg is not in contact):
 *   n.s_dot = z_ref_dot(t) + k (z_ref(t) - n.s)
 * The motion in the terrain plane is not constrained (the MPC chooses the foothold); CentroidalSwingTrackingCost pulls it
 * to the swing of the trajectory layer.
 */
class CentroidalSwingHeightConstraint final : public ocs2::StateInputConstraint {
 public:
  CentroidalSwingHeightConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg, double positionGain);
  ~CentroidalSwingHeightConstraint() override = default;
  CentroidalSwingHeightConstraint* clone() const override { return new CentroidalSwingHeightConstraint(*this); }

  bool isActive(ocs2::scalar_t time) const override { return !referenceManagerPtr_->isInContact(leg_, time); }
  size_t getNumConstraints(ocs2::scalar_t /*time*/) const override { return 1; }
  ocs2::vector_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::PreComputation& preComp) const override;
  ocs2::VectorFunctionLinearApproximation getLinearApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                 const ocs2::vector_t& input,
                                                                 const ocs2::PreComputation& preComp) const override;

 private:
  CentroidalSwingHeightConstraint(const CentroidalSwingHeightConstraint& rhs) = default;
  std::shared_ptr<const MpcReferenceManager> referenceManagerPtr_;
  size_t leg_;
  double positionGain_;  // k [1/s]
};

/**
 * Swing leg, motion in the terrain plane as a weak cost (Grandia et al. 2022,
 * foot position and velocity terms of the tracking cost): the foot is pulled to the swing of the trajectory layer
 * (FootholdPlan::getSwingPoint(), from the swing start to the foot end position of FootEndPos), but the MPC may leave
 * it if that pays off elsewhere:
 *   L = 1/2 w_p |T (s - p_ref)|^2 + 1/2 w_v |T (s_dot - p_ref_dot)|^2
 * with the rows of T spanning the terrain plane. Active only for swing segments that have a plane reference.
 * Gauss-Newton Hessian.
 */
class CentroidalSwingTrackingCost final : public ocs2::StateInputCost {
 public:
  CentroidalSwingTrackingCost(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg, double positionWeight,
                              double velocityWeight);
  ~CentroidalSwingTrackingCost() override = default;
  CentroidalSwingTrackingCost* clone() const override { return new CentroidalSwingTrackingCost(*this); }

  bool isActive(ocs2::scalar_t time) const override;
  ocs2::scalar_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::TargetTrajectories& targetTrajectories, const ocs2::PreComputation& preComp) const override;
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                       const ocs2::vector_t& input,
                                                                       const ocs2::TargetTrajectories& targetTrajectories,
                                                                       const ocs2::PreComputation& preComp) const override;

 private:
  CentroidalSwingTrackingCost(const CentroidalSwingTrackingCost& rhs) = default;
  std::shared_ptr<const MpcReferenceManager> referenceManagerPtr_;
  size_t leg_;
  double positionWeight_, velocityWeight_;
};

}  // namespace legged_mpc
