#include "legged_mpc/CentroidalDynamics.h"

#include "legged_mpc/CentroidalFlowMap.h"

namespace legged_mpc {

CentroidalDynamics::CentroidalDynamics(const std::string& urdfFile, double gravity, double footRadius,
                                       std::shared_ptr<const MpcReferenceManager> referenceManagerPtr, const std::string& modelFolder,
                                       bool recompileLibraries, bool verbose)
    : ocs2::SystemDynamicsBaseAD(),
      urdfFile_(urdfFile),
      gravity_(gravity),
      footRadius_(footRadius),
      referenceManagerPtr_(std::move(referenceManagerPtr)) {
  initialize(CENTROIDAL_STATE_DIM, CENTROIDAL_INPUT_DIM, "go2_centroidal_dynamics", modelFolder, recompileLibraries, verbose);
}

ocs2::ad_vector_t CentroidalDynamics::systemFlowMap(ocs2::ad_scalar_t /*time*/, const ocs2::ad_vector_t& state,
                                                    const ocs2::ad_vector_t& input, const ocs2::ad_vector_t& parameters) const {
  // only runs while the function is recorded; rbdyn models cannot be created with new, so a local object
  RigidBodyModel<ocs2::ad_scalar_t> model(urdfFile_, ReferenceFrame::GLOBAL);
  const Eigen::Matrix<ocs2::ad_scalar_t, 3, 1> contactOffset = parameters;
  return centroidalFlowMap<ocs2::ad_scalar_t>(model, state, input, contactOffset, ocs2::ad_scalar_t(gravity_));
}

ocs2::vector_t CentroidalDynamics::getFlowMapParameters(ocs2::scalar_t /*time*/, const ocs2::PreComputation& /*preComputation*/) const {
  return footRadius_ * referenceManagerPtr_->getFootholdPlan().terrainNormal.normalized();
}

}  // namespace legged_mpc
