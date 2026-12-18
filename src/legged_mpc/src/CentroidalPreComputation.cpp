#include "legged_mpc/CentroidalPreComputation.h"

#include "legged_mpc/CentroidalModel.h"

namespace legged_mpc {

CentroidalPreComputation::CentroidalPreComputation(const std::string& urdfFile, const std::string& modelFolder, bool recompileLibraries,
                                                   bool verbose)
    : xu_(ocs2::vector_t::Zero(CENTROIDAL_STATE_DIM + CENTROIDAL_INPUT_DIM)) {
  auto kinematics = [&urdfFile](const ocs2::ad_vector_t& xu, ocs2::ad_vector_t& y) {
    // only runs while the function is recorded; rbdyn models cannot be created with new, so a local object
    RigidBodyModel<ocs2::ad_scalar_t> model(urdfFile, ReferenceFrame::GLOBAL);
    const ocs2::ad_vector_t x = xu.head(CENTROIDAL_STATE_DIM);
    const ocs2::ad_vector_t u = xu.tail(CENTROIDAL_INPUT_DIM);
    Eigen::Matrix<ocs2::ad_scalar_t, 3 * NUM_LEGS, 1> footPos, footVel;
    centroidalFootKinematics<ocs2::ad_scalar_t>(model, x, u, footPos, footVel);
    y.resize(6 * NUM_LEGS);
    y << footPos, footVel;
  };
  kinematics_.reset(new ocs2::CppAdInterface(kinematics, CENTROIDAL_STATE_DIM + CENTROIDAL_INPUT_DIM, "go2_centroidal_foot_kinematics",
                                             modelFolder));
  if (recompileLibraries) {
    kinematics_->createModels(ocs2::CppAdInterface::ApproximationOrder::First, verbose);
  } else {
    kinematics_->loadModelsIfAvailable(ocs2::CppAdInterface::ApproximationOrder::First, verbose);
  }
}

CentroidalPreComputation::CentroidalPreComputation(const CentroidalPreComputation& rhs)
    : ocs2::PreComputation(rhs),
      kinematics_(new ocs2::CppAdInterface(*rhs.kinematics_)),
      xu_(rhs.xu_),
      values_(rhs.values_),
      jacobian_(rhs.jacobian_) {}

void CentroidalPreComputation::request(ocs2::RequestSet request, ocs2::scalar_t /*t*/, const ocs2::vector_t& x, const ocs2::vector_t& u) {
  if (!request.contains(ocs2::Request::Constraint) && !request.contains(ocs2::Request::Cost)) return;
  xu_ << x, u;
  values_ = kinematics_->getFunctionValue(xu_);
  if (request.contains(ocs2::Request::Approximation)) jacobian_ = kinematics_->getJacobian(xu_);
}

}  // namespace legged_mpc
