#pragma once

#include <memory>

#include <ocs2_core/constraint/StateInputConstraint.h>

#include "legged_mpc/MpcReferenceManager.h"

namespace legged_mpc {

/** Swing leg: f_i = 0 (state-input equality, active only while leg i is not in contact). */
class ZeroForceConstraint final : public ocs2::StateInputConstraint {
 public:
  ZeroForceConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg);
  ~ZeroForceConstraint() override = default;
  ZeroForceConstraint* clone() const override { return new ZeroForceConstraint(*this); }

  bool isActive(ocs2::scalar_t time) const override;
  size_t getNumConstraints(ocs2::scalar_t /*time*/) const override { return 3; }
  ocs2::vector_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::PreComputation& preComp) const override;
  ocs2::VectorFunctionLinearApproximation getLinearApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                 const ocs2::vector_t& input,
                                                                 const ocs2::PreComputation& preComp) const override;

 private:
  ZeroForceConstraint(const ZeroForceConstraint& rhs) = default;
  std::shared_ptr<const MpcReferenceManager> referenceManagerPtr_;
  size_t leg_;
};

/**
 * Stance leg: friction pyramid and normal force bounds in the terrain frame (normal n from the foothold plan,
 * tangents t1, t2). Convention h(u) >= 0:
 *   mu n.f - t1.f,  mu n.f + t1.f,  mu n.f - t2.f,  mu n.f + t2.f,  n.f - fMin,  fMax - n.f
 * Used as a soft constraint (relaxed barrier penalty).
 */
class FrictionPyramidConstraint final : public ocs2::StateInputConstraint {
 public:
  struct Config {
    double frictionCoefficient = 0.5;
    double fMin = 0.0;
    double fMax = 150.0;
  };

  FrictionPyramidConstraint(std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, size_t leg, Config config);
  ~FrictionPyramidConstraint() override = default;
  FrictionPyramidConstraint* clone() const override { return new FrictionPyramidConstraint(*this); }

  bool isActive(ocs2::scalar_t time) const override;
  size_t getNumConstraints(ocs2::scalar_t /*time*/) const override { return 6; }
  ocs2::vector_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
                          const ocs2::PreComputation& preComp) const override;
  ocs2::VectorFunctionLinearApproximation getLinearApproximation(ocs2::scalar_t time, const ocs2::vector_t& state,
                                                                 const ocs2::vector_t& input,
                                                                 const ocs2::PreComputation& preComp) const override;

 private:
  FrictionPyramidConstraint(const FrictionPyramidConstraint& rhs) = default;
  // h = C f + d
  void computeCoefficients(Eigen::Matrix<double, 6, 3>& C, Eigen::Matrix<double, 6, 1>& d) const;

  std::shared_ptr<const MpcReferenceManager> referenceManagerPtr_;
  size_t leg_;
  Config config_;
};

}  // namespace legged_mpc
