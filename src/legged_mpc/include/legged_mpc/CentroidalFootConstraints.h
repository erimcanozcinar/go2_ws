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
 * The motion in the terrain plane is free, so the MPC chooses the foothold.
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
 * Swing leg: shape of the foot motion in the terrain plane, without fixing the foothold. Cost
 *   L = 1/2 w(s) |P s_dot|^2,   P = I - n n^T,   w(s) = weight / max(sigma_dot(s) / sigma_dot(1/2), 1 / endWeightRatio)
 * with the swing phase s and sigma(s) = 10 s^3 - 15 s^4 + 6 s^5, the time scaling of the trajectory layer's swing
 * polynomial (zero velocity and acceleration at both ends). For a given displacement the integral of w |v|^2 is
 * smallest for v proportional to 1 / w: the foot moves on a straight line with the velocity profile sigma_dot, as in
 * the trajectory layer, and is (nearly) at rest in the plane at lift-off and touchdown. The displacement itself, the
 * foothold, stays a result of the optimization. Gauss-Newton Hessian.
 */
class CentroidalSwingShapeCost final : public ocs2::StateInputCost {
 public:
  CentroidalSwingShapeCost(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg, double weight, double endWeightRatio);
  ~CentroidalSwingShapeCost() override = default;
  CentroidalSwingShapeCost* clone() const override { return new CentroidalSwingShapeCost(*this); }

  bool isActive(ocs2::scalar_t time) const override { return !referenceManagerPtr_->isInContact(leg_, time); }
  ocs2::scalar_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::TargetTrajectories& targetTrajectories, const ocs2::PreComputation& preComp) const override;
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                       const ocs2::vector_t& input,
                                                                       const ocs2::TargetTrajectories& targetTrajectories,
                                                                       const ocs2::PreComputation& preComp) const override;

  /** w(s) for weight 1: 1 in the middle of the swing, endWeightRatio at both ends. */
  static double phaseWeight(double phase, double endWeightRatio);

 private:
  CentroidalSwingShapeCost(const CentroidalSwingShapeCost& rhs) = default;
  std::shared_ptr<const MpcReferenceManager> referenceManagerPtr_;
  size_t leg_;
  double weight_, endWeightRatio_;
};

}  // namespace legged_mpc
