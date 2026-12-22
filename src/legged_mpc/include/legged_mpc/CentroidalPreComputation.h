#pragma once

#include <memory>
#include <string>

#include <ocs2_core/PreComputation.h>
#include <ocs2_core/automatic_differentiation/CppAdInterface.h>

#include "legged_mpc/CentroidalDefinitions.h"

namespace legged_mpc {

/**
 * Foot positions and velocities of the centroidal model, evaluated once per node and shared by all foot constraints.
 * One generated function y(x, u) = [foot positions (12); foot velocities (12)], world frame, legs RF, LF, RH, LH
 * (foot sphere centers), and its Jacobian with respect to [x; u].
 * Values are updated on Request::Constraint or Request::Cost, the Jacobian if Request::Approximation is requested too.
 */
class CentroidalPreComputation final : public ocs2::PreComputation {
 public:
  using kin_vector_t = Eigen::Matrix<double, 6 * NUM_LEGS, 1>;
  using kin_jacobian_t = Eigen::Matrix<double, 6 * NUM_LEGS, Eigen::Dynamic>;  // 24 x 48, columns [x; u]

  CentroidalPreComputation(const std::string& urdfFile, const std::string& modelFolder, bool recompileLibraries, bool verbose);
  ~CentroidalPreComputation() override = default;
  CentroidalPreComputation* clone() const override { return new CentroidalPreComputation(*this); }

  void request(ocs2::RequestSet request, ocs2::scalar_t t, const ocs2::vector_t& x, const ocs2::vector_t& u) override;

  Eigen::Vector3d getFootPosition(size_t leg) const { return values_.segment<3>(3 * leg); }
  Eigen::Vector3d getFootVelocity(size_t leg) const { return values_.segment<3>(3 * NUM_LEGS + 3 * leg); }
  /** Derivative of a foot position (3 x 24) with respect to the state; it does not depend on the input. */
  auto getFootPositionDerivativeState(size_t leg) const { return jacobian_.block(3 * leg, 0, 3, CENTROIDAL_STATE_DIM); }
  /** Derivatives of a foot velocity with respect to the state (3 x 24) and the input (3 x 24). */
  auto getFootVelocityDerivativeState(size_t leg) const { return jacobian_.block(3 * NUM_LEGS + 3 * leg, 0, 3, CENTROIDAL_STATE_DIM); }
  auto getFootVelocityDerivativeInput(size_t leg) const {
    return jacobian_.block(3 * NUM_LEGS + 3 * leg, CENTROIDAL_STATE_DIM, 3, CENTROIDAL_INPUT_DIM);
  }

 private:
  CentroidalPreComputation(const CentroidalPreComputation& rhs);

  std::unique_ptr<ocs2::CppAdInterface> kinematics_;  // one copy per clone (solver thread)
  ocs2::vector_t xu_;
  kin_vector_t values_ = kin_vector_t::Zero();
  kin_jacobian_t jacobian_ = kin_jacobian_t::Zero(6 * NUM_LEGS, CENTROIDAL_STATE_DIM + CENTROIDAL_INPUT_DIM);
};

}  // namespace legged_mpc
