#pragma once

#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>

#include "legged_mpc/CentroidalModel.h"

namespace legged_mpc {

/**
 * Flow map of the centroidal model (Liu, Xiao, Li 2024, equations 3-5), templated on the scalar (double or CppAD).
 * State and input: CentroidalDefinitions.h. No value-dependent branches.
 *   d/dt (l / m) = (1/m) sum f_i + g
 *   d/dt (k / m) = (1/m) sum (c_i - com) x f_i          c_i = foot point - contactOffset (contact point), com = p_base + r(q)
 *   [omega_base; v_base] = A_b(q)^-1 (h - A_j(q) dq)
 *   p_base_dot = v_base,  euler_dot = E(euler)^-1 omega_base,  q_dot = dq
 * @param contactOffset : contact point -> foot point (sphere center), world frame = foot radius * terrain normal
 */
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> centroidalFlowMap(RigidBodyModel<SCALAR_T>& model,
                                                             const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& x,
                                                             const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& u,
                                                             const Eigen::Matrix<SCALAR_T, 3, 1>& contactOffset, SCALAR_T gravity) {
  using vec3_t = Eigen::Matrix<SCALAR_T, 3, 1>;
  using joints_t = Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1>;
  const vec3_t basePos = x.template segment<3>(IDX_C_POS);
  const vec3_t euler = x.template segment<3>(IDX_C_EULER);
  const joints_t q = x.template segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q);
  const joints_t dq = u.template segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ);

  const CentroidalQuantities<SCALAR_T> c = computeCentroidalQuantities<SCALAR_T>(model, euler, q);
  const vec3_t com = basePos + c.comOffsetWorld;

  const vec3_t zero = vec3_t::Zero();
  vec3_t force = vec3_t::Zero();
  vec3_t torque = vec3_t::Zero();
  for (size_t i = 0; i < NUM_LEGS; i++) {
    const vec3_t fi = u.template segment<3>(IDX_C_FORCE + 3 * i);
    const vec3_t qLeg = q.template segment<3>(3 * i);
    const vec3_t contact = footPositionWorld<SCALAR_T>(i, basePos, euler, qLeg, zero) - contactOffset;
    force += fi;
    torque += (contact - com).cross(fi);
  }

  vec3_t omegaBase, vBase;
  baseVelocityFromMomentum<SCALAR_T>(c, x.template segment<3>(IDX_C_VCOM), x.template segment<3>(IDX_C_ANG), dq, omegaBase, vBase);

  Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> dx(CENTROIDAL_STATE_DIM);
  dx.template segment<3>(IDX_C_VCOM) = force / c.mass + vec3_t(SCALAR_T(0.0), SCALAR_T(0.0), -gravity);
  dx.template segment<3>(IDX_C_ANG) = torque / c.mass;
  dx.template segment<3>(IDX_C_POS) = vBase;
  dx.template segment<3>(IDX_C_EULER) = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<SCALAR_T>(euler, omegaBase);
  dx.template segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q) = dq;
  return dx;
}

/**
 * Base twist and its time derivative for a state and input of the centroidal model, from h_dot = A u_dot + A_dot u:
 *   omega_dot  = I_G^-1 (k_dot - (A_dot u)_ang - A_j,ang ddq)
 *   v_base_dot = (l_dot - (A_dot u)_lin - A_j,lin ddq) / m + r x omega_dot
 * with h_dot from the flow map (equations 3-4) and u = [omega_base; v_base; dq].
 * @param jointAcc : joint accelerations (not part of the model: the joint velocities are inputs)
 */
template <typename SCALAR_T>
void centroidalBaseAcceleration(RigidBodyModel<SCALAR_T>& model, const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& x,
                                const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& u,
                                const Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1>& jointAcc,
                                const Eigen::Matrix<SCALAR_T, 3, 1>& contactOffset, SCALAR_T gravity,
                                Eigen::Matrix<SCALAR_T, 3, 1>& omegaBase, Eigen::Matrix<SCALAR_T, 3, 1>& vBase,
                                Eigen::Matrix<SCALAR_T, 3, 1>& omegaBaseDot, Eigen::Matrix<SCALAR_T, 3, 1>& vBaseDot) {
  using vec3_t = Eigen::Matrix<SCALAR_T, 3, 1>;
  using joints_t = Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1>;
  const vec3_t euler = x.template segment<3>(IDX_C_EULER);
  const joints_t q = x.template segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q);
  const joints_t dq = u.template segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ);

  const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> dx = centroidalFlowMap<SCALAR_T>(model, x, u, contactOffset, gravity);
  const CentroidalQuantities<SCALAR_T> c = computeCentroidalQuantities<SCALAR_T>(model, euler, q);
  baseVelocityFromMomentum<SCALAR_T>(c, x.template segment<3>(IDX_C_VCOM), x.template segment<3>(IDX_C_ANG), dq, omegaBase, vBase);

  Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> genCoord(7 + CENTROIDAL_NUM_JOINTS), genVel(CENTROIDAL_GEN_VEL_DIM);
  genCoord.template head<4>() = quaternionFromZyxEuler<SCALAR_T>(euler);
  genCoord.template segment<3>(4) = x.template segment<3>(IDX_C_POS);
  genCoord.template tail<CENTROIDAL_NUM_JOINTS>() = q;
  genVel << omegaBase, vBase, dq;
  const Eigen::Matrix<SCALAR_T, 6, 1> dAu = model.getCentroidalMomentumMatrixDot(genCoord, genVel) * genVel;

  const vec3_t kDot = c.mass * dx.template segment<3>(IDX_C_ANG) - dAu.template head<3>() -
                      c.A.template block<3, CENTROIDAL_NUM_JOINTS>(0, 6) * jointAcc;
  const vec3_t lDot = c.mass * dx.template segment<3>(IDX_C_VCOM) - dAu.template tail<3>() -
                      c.A.template block<3, CENTROIDAL_NUM_JOINTS>(3, 6) * jointAcc;
  omegaBaseDot = c.A.template block<3, 3>(0, 0).inverse() * kDot;
  vBaseDot = lDot / c.mass + c.comOffsetWorld.cross(omegaBaseDot);
}

}  // namespace legged_mpc
