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
 * The motion in the terrain plane is free (the MPC chooses the foothold) unless CentroidalSwingPlaneConstraint is added.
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
 * Swing leg, motion in the terrain plane (2 constraints): the foot follows the swing of the trajectory layer, from the
 * swing start to the foot end position of FootEndPos (FootholdPlan::getSwingPoint()):
 *   t_j . s_dot = t_j . p_ref_dot + k t_j . (p_ref - s),   j = 1, 2
 * with two unit vectors t_j that span the terrain plane. Together with CentroidalSwingHeightConstraint the whole swing
 * foot trajectory is given and the MPC finds the joint angles and velocities for it. Active only for swing segments
 * that have a plane reference.
 */
class CentroidalSwingPlaneConstraint final : public ocs2::StateInputConstraint {
 public:
  CentroidalSwingPlaneConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg, double positionGain);
  ~CentroidalSwingPlaneConstraint() override = default;
  CentroidalSwingPlaneConstraint* clone() const override { return new CentroidalSwingPlaneConstraint(*this); }

  bool isActive(ocs2::scalar_t time) const override;
  size_t getNumConstraints(ocs2::scalar_t /*time*/) const override { return 2; }
  ocs2::vector_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::PreComputation& preComp) const override;
  ocs2::VectorFunctionLinearApproximation getLinearApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                 const ocs2::vector_t& input,
                                                                 const ocs2::PreComputation& preComp) const override;

 private:
  CentroidalSwingPlaneConstraint(const CentroidalSwingPlaneConstraint& rhs) = default;
  /** Rows: the two unit vectors that span the terrain plane (x and y axis of the trajectory layer's ground frame). */
  Eigen::Matrix<double, 2, 3> planeBasis() const;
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

/**
 * Swing leg, motion in the terrain plane as a weak cost instead of CentroidalSwingPlaneConstraint (Grandia et al. 2022,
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

/**
 * Stance leg: keeps the foothold near the one of the trajectory layer (FootEndPos), without fixing it. Cost
 *   L = 1/2 w |P (s - s_ref)|^2,   P = I - n n^T
 * with the foot point s and the foothold reference s_ref of the stance phase (FootholdPlan::footholds). The foot of a
 * stance leg does not move (CentroidalStanceFootConstraint), so the cost over a predicted stance phase acts on where
 * the foot lands: the MPC leaves the reference only if that pays off elsewhere, the difference is its "offset".
 * Active only in stance phases that have a reference (those starting within the horizon). Gauss-Newton Hessian.
 */
class CentroidalFootholdCost final : public ocs2::StateInputCost {
 public:
  CentroidalFootholdCost(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg, double weight);
  ~CentroidalFootholdCost() override = default;
  CentroidalFootholdCost* clone() const override { return new CentroidalFootholdCost(*this); }

  bool isActive(ocs2::scalar_t time) const override {
    return referenceManagerPtr_->isInContact(leg_, time) && referenceManagerPtr_->getFootholdPlan().getFoothold(leg_, time) != nullptr;
  }
  ocs2::scalar_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::TargetTrajectories& targetTrajectories, const ocs2::PreComputation& preComp) const override;
  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                       const ocs2::vector_t& input,
                                                                       const ocs2::TargetTrajectories& targetTrajectories,
                                                                       const ocs2::PreComputation& preComp) const override;

 private:
  CentroidalFootholdCost(const CentroidalFootholdCost& rhs) = default;
  std::shared_ptr<const MpcReferenceManager> referenceManagerPtr_;
  size_t leg_;
  double weight_;
};

}  // namespace legged_mpc
