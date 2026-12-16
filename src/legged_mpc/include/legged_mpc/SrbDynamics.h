#pragma once

#include <memory>
#include <string>

#include <ocs2_core/dynamics/SystemDynamicsBaseAD.h>

#include "legged_mpc/SrbModelParams.h"
#include "legged_mpc/SrbReferenceManager.h"

namespace legged_mpc {

/**
 * SRB dynamics with auto-differentiated derivatives (CppAD code generation).
 * Foot positions are time-varying flow map parameters read from the reference manager's foothold plan;
 * mass and inertia are passed as (constant) parameters as well, so the generated library does not
 * have to be rebuilt when the URDF changes.
 */
class SrbDynamics final : public ocs2::SystemDynamicsBaseAD {
 public:
  SrbDynamics(const SrbModelParams& modelParams, std::shared_ptr<const SrbReferenceManager> referenceManagerPtr,
              const std::string& modelFolder, bool recompileLibraries, bool verbose);
  ~SrbDynamics() override = default;
  SrbDynamics* clone() const override { return new SrbDynamics(*this); }

  ocs2::ad_vector_t systemFlowMap(ocs2::ad_scalar_t time, const ocs2::ad_vector_t& state, const ocs2::ad_vector_t& input,
                                  const ocs2::ad_vector_t& parameters) const override;

  ocs2::vector_t getFlowMapParameters(ocs2::scalar_t time, const ocs2::PreComputation& preComputation) const override;
  size_t getNumFlowMapParameters() const override { return NUM_FLOW_MAP_PARAMS; }

 private:
  SrbDynamics(const SrbDynamics& rhs) = default;

  ocs2::vector_t constantParams_;  // full parameter vector with zero foot positions
  double gravity_;
  std::shared_ptr<const SrbReferenceManager> referenceManagerPtr_;
};

/** Builds the constant part of the parameter vector (mass, I_B, I_B^-1); foot entries are zero. */
ocs2::vector_t makeSrbConstantParams(const SrbModelParams& modelParams);

}  // namespace legged_mpc
