#pragma once

#include <memory>
#include <string>

#include <ocs2_core/dynamics/SystemDynamicsBaseAD.h>

#include "legged_mpc/CentroidalDefinitions.h"
#include "legged_mpc/SrbReferenceManager.h"

namespace legged_mpc {

/**
 * Dynamics of the centroidal model (CentroidalFlowMap.h) with auto-differentiated derivatives (CppAD code generation).
 * Parameter of the flow map: contact point -> foot point = foot radius * terrain normal of the foothold plan (3).
 */
class CentroidalDynamics final : public ocs2::SystemDynamicsBaseAD {
 public:
  CentroidalDynamics(const std::string& urdfFile, double gravity, double footRadius,
                     std::shared_ptr<const SrbReferenceManager> referenceManagerPtr, const std::string& modelFolder, bool recompileLibraries,
                     bool verbose);
  ~CentroidalDynamics() override = default;
  CentroidalDynamics* clone() const override { return new CentroidalDynamics(*this); }

  ocs2::ad_vector_t systemFlowMap(ocs2::ad_scalar_t time, const ocs2::ad_vector_t& state, const ocs2::ad_vector_t& input,
                                  const ocs2::ad_vector_t& parameters) const override;

  ocs2::vector_t getFlowMapParameters(ocs2::scalar_t time, const ocs2::PreComputation& preComputation) const override;
  size_t getNumFlowMapParameters() const override { return 3; }

 private:
  CentroidalDynamics(const CentroidalDynamics& rhs) = default;

  std::string urdfFile_;
  double gravity_;
  double footRadius_;
  std::shared_ptr<const SrbReferenceManager> referenceManagerPtr_;
};

}  // namespace legged_mpc
