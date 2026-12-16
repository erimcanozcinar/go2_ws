#include "legged_mpc/SrbDynamics.h"

#include "legged_mpc/SrbFlowMap.h"

namespace legged_mpc {

ocs2::vector_t makeSrbConstantParams(const SrbModelParams& modelParams) {
  ocs2::vector_t params = ocs2::vector_t::Zero(NUM_FLOW_MAP_PARAMS);
  params(PARAM_MASS) = modelParams.mass;
  const Eigen::Matrix3d IBinv = modelParams.inertiaBody.inverse();
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      params(PARAM_INERTIA + 3 * r + c) = modelParams.inertiaBody(r, c);
      params(PARAM_INERTIA_INV + 3 * r + c) = IBinv(r, c);
    }
  }
  return params;
}

SrbDynamics::SrbDynamics(const SrbModelParams& modelParams, std::shared_ptr<const SrbReferenceManager> referenceManagerPtr,
                         const std::string& modelFolder, bool recompileLibraries, bool verbose)
    : ocs2::SystemDynamicsBaseAD(),
      constantParams_(makeSrbConstantParams(modelParams)),
      gravity_(modelParams.gravity),
      referenceManagerPtr_(std::move(referenceManagerPtr)) {
  initialize(STATE_DIM, INPUT_DIM, "go2_srb_dynamics", modelFolder, recompileLibraries, verbose);
}

ocs2::ad_vector_t SrbDynamics::systemFlowMap(ocs2::ad_scalar_t /*time*/, const ocs2::ad_vector_t& state, const ocs2::ad_vector_t& input,
                                             const ocs2::ad_vector_t& parameters) const {
  return srbFlowMap<ocs2::ad_scalar_t>(state, input, parameters, ocs2::ad_scalar_t(gravity_));
}

ocs2::vector_t SrbDynamics::getFlowMapParameters(ocs2::scalar_t time, const ocs2::PreComputation& /*preComputation*/) const {
  ocs2::vector_t params = constantParams_;
  const FootholdPlan& plan = referenceManagerPtr_->getFootholdPlan();
  for (size_t i = 0; i < NUM_LEGS; i++) {
    params.segment<3>(PARAM_FOOT + 3 * i) = plan.getFoothold(i, time);
  }
  return params;
}

}  // namespace legged_mpc
