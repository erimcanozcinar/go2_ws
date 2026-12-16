#pragma once

#include <Eigen/Dense>

#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>

#include "legged_mpc/SrbDefinitions.h"

namespace legged_mpc {

/**
 * Single rigid body flow map, templated on the scalar (double or CppAD). No value-dependent branches.
 *   p_dot     = v
 *   theta_dot = E(theta)^-1 omega                          (ZYX Euler rates from world angular velocity)
 *   v_dot     = (1/m) sum f_i + g
 *   omega_dot = I_W^-1 ( sum (s_i - p) x f_i - omega x (I_W omega) ),  I_W = R I_B R^T, I_W^-1 = R I_B^-1 R^T
 */
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> srbFlowMap(const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& x,
                                                      const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& u,
                                                      const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& params, SCALAR_T gravity) {
  using vec3_t = Eigen::Matrix<SCALAR_T, 3, 1>;
  using mat3_t = Eigen::Matrix<SCALAR_T, 3, 3>;

  const vec3_t p = x.template segment<3>(IDX_POS);
  const vec3_t theta = x.template segment<3>(IDX_EULER);
  const vec3_t v = x.template segment<3>(IDX_VEL);
  const vec3_t w = x.template segment<3>(IDX_OMEGA);

  const SCALAR_T mass = params(PARAM_MASS);
  mat3_t IB, IBinv;
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      IB(r, c) = params(PARAM_INERTIA + 3 * r + c);
      IBinv(r, c) = params(PARAM_INERTIA_INV + 3 * r + c);
    }
  }

  vec3_t force = vec3_t::Zero();
  vec3_t torque = vec3_t::Zero();
  for (size_t i = 0; i < NUM_LEGS; i++) {
    const vec3_t fi = u.template segment<3>(3 * i);
    const vec3_t si = params.template segment<3>(PARAM_FOOT + 3 * i);
    force += fi;
    torque += (si - p).cross(fi);
  }

  const mat3_t R = ocs2::getRotationMatrixFromZyxEulerAngles<SCALAR_T>(theta);
  const mat3_t IW = R * IB * R.transpose();
  const mat3_t IWinv = R * IBinv * R.transpose();

  Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> dx(STATE_DIM);
  dx.template segment<3>(IDX_POS) = v;
  dx.template segment<3>(IDX_EULER) = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<SCALAR_T>(theta, w);
  dx.template segment<3>(IDX_VEL) = force / mass + vec3_t(SCALAR_T(0.0), SCALAR_T(0.0), -gravity);
  dx.template segment<3>(IDX_OMEGA) = IWinv * (torque - w.cross(IW * w));
  return dx;
}

}  // namespace legged_mpc
