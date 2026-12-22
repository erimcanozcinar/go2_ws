#pragma once

#include <Eigen/Dense>

#include <rbdyn/RigidBodyModel.hpp>

#include "legged_mpc/CentroidalDefinitions.h"
#include "legged_mpc/FootKinematics.h"

namespace legged_mpc {

/** Quaternion (w, x, y, z) of R = Rz(yaw) Ry(pitch) Rx(roll) from ZYX Euler angles (yaw, pitch, roll). No branches. */
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 4, 1> quaternionFromZyxEuler(const Eigen::Matrix<SCALAR_T, 3, 1>& eulerZyx) {
  const SCALAR_T half(0.5);
  const SCALAR_T cy = cos(half * eulerZyx(0)), sy = sin(half * eulerZyx(0));
  const SCALAR_T cp = cos(half * eulerZyx(1)), sp = sin(half * eulerZyx(1));
  const SCALAR_T cr = cos(half * eulerZyx(2)), sr = sin(half * eulerZyx(2));
  Eigen::Matrix<SCALAR_T, 4, 1> quat;
  quat << cy * cp * cr + sy * sp * sr,  // w
      cy * cp * sr - sy * sp * cr,      // x
      cy * sp * cr + sy * cp * sr,      // y
      sy * cp * cr - cy * sp * sr;      // z
  return quat;
}

/**
 * Centroidal quantities of the whole robot, templated on the scalar (double or CppAD) through rbdyn.
 *   h = A u,  h = [k (3): angular momentum about the CoM; l (3): linear momentum], world axes
 *   A = [A_b (6x6)  A_j (6x12)],  u = [omega_base; v_base; dq]
 * A does not depend on the base position. From its base columns:
 *   A(3:6, 3:6) = m I,   A(3:6, 0:3) = -m [r]x,   r = CoM - base frame origin (world axes)
 */
template <typename SCALAR_T>
struct CentroidalQuantities {
  Eigen::Matrix<SCALAR_T, 6, CENTROIDAL_GEN_VEL_DIM> A;  // centroidal momentum matrix
  SCALAR_T mass;                                         // total mass [kg]
  Eigen::Matrix<SCALAR_T, 3, 1> comOffsetWorld;          // r: base frame origin -> CoM, world axes [m]
};

/**
 * @param model : rbdyn model (ReferenceFrame::GLOBAL, floating base). Not const: rbdyn caches its state.
 * @param eulerZyx : base orientation (yaw, pitch, roll)
 * @param jointPos : joint angles (12), legs RF, LF, RH, LH
 */
template <typename SCALAR_T>
CentroidalQuantities<SCALAR_T> computeCentroidalQuantities(RigidBodyModel<SCALAR_T>& model, const Eigen::Matrix<SCALAR_T, 3, 1>& eulerZyx,
                                                           const Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1>& jointPos) {
  Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1> genCoord(7 + CENTROIDAL_NUM_JOINTS);  // [quat (w, x, y, z), base position, joints]
  genCoord.template head<4>() = quaternionFromZyxEuler<SCALAR_T>(eulerZyx);
  genCoord.template segment<3>(4).setZero();  // A is independent of the base position
  genCoord.template tail<CENTROIDAL_NUM_JOINTS>() = jointPos;

  CentroidalQuantities<SCALAR_T> c;
  c.A = model.getCentroidalMomentumMatrix(genCoord);
  c.mass = c.A(3, 3);
  // -A(3:6, 0:3) / m = [r]x
  c.comOffsetWorld << -c.A(5, 1) / c.mass, -c.A(3, 2) / c.mass, -c.A(4, 0) / c.mass;
  return c;
}

/**
 * Base velocity from the normalized momentum and the joint velocities (equation 5), using the structure of A_b:
 *   k = I_G omega + A_j,ang dq              ->  omega  = I_G^-1 (m k/m - A_j,ang dq)
 *   l = m v_base - m r x omega + A_j,lin dq ->  v_base = l/m - A_j,lin dq / m + r x omega
 * I_G = A(0:3, 0:3): composite inertia about the CoM, world axes. No branches (closed form 3x3 inverse).
 */
template <typename SCALAR_T>
void baseVelocityFromMomentum(const CentroidalQuantities<SCALAR_T>& c, const Eigen::Matrix<SCALAR_T, 3, 1>& comVelocity,
                              const Eigen::Matrix<SCALAR_T, 3, 1>& normalizedAngularMomentum,
                              const Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1>& jointVel, Eigen::Matrix<SCALAR_T, 3, 1>& omegaBase,
                              Eigen::Matrix<SCALAR_T, 3, 1>& vBase) {
  using vec3_t = Eigen::Matrix<SCALAR_T, 3, 1>;
  using mat3_t = Eigen::Matrix<SCALAR_T, 3, 3>;
  const mat3_t IG = c.A.template block<3, 3>(0, 0);
  const vec3_t kJoints = c.A.template block<3, CENTROIDAL_NUM_JOINTS>(0, 6) * jointVel;
  const vec3_t lJoints = c.A.template block<3, CENTROIDAL_NUM_JOINTS>(3, 6) * jointVel;
  omegaBase = IG.inverse() * (c.mass * normalizedAngularMomentum - kJoints);
  vBase = comVelocity - lJoints / c.mass + c.comOffsetWorld.cross(omegaBase);
}

/**
 * Centroidal state (24) from the base pose and twist and the joints: h = A(q) [omega_base; v_base; dq], inverse of
 * baseVelocityFromMomentum().
 * @param x : resized by the caller (CENTROIDAL_STATE_DIM)
 */
template <typename SCALAR_T>
void centroidalStateFromBase(RigidBodyModel<SCALAR_T>& model, const Eigen::Matrix<SCALAR_T, 3, 1>& basePos,
                             const Eigen::Matrix<SCALAR_T, 3, 1>& eulerZyx, const Eigen::Matrix<SCALAR_T, 3, 1>& omegaBase,
                             const Eigen::Matrix<SCALAR_T, 3, 1>& vBase, const Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1>& jointPos,
                             const Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1>& jointVel,
                             Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& x) {
  const CentroidalQuantities<SCALAR_T> c = computeCentroidalQuantities<SCALAR_T>(model, eulerZyx, jointPos);
  Eigen::Matrix<SCALAR_T, CENTROIDAL_GEN_VEL_DIM, 1> genVel;
  genVel << omegaBase, vBase, jointVel;
  const Eigen::Matrix<SCALAR_T, 6, 1> h = c.A * genVel;  // [k; l]
  x.template segment<3>(IDX_C_VCOM) = h.template tail<3>() / c.mass;
  x.template segment<3>(IDX_C_ANG) = h.template head<3>() / c.mass;
  x.template segment<3>(IDX_C_POS) = basePos;
  x.template segment<3>(IDX_C_EULER) = eulerZyx;
  x.template segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q) = jointPos;
}

/**
 * World position and velocity of the four foot points (foot sphere centers, as FootKinematics.h) for the centroidal
 * state and input: the base velocity comes from the momentum (equation 5), the feet from the project leg kinematics.
 * @param footPos, footVel : stacked per leg (12), leg i at 3 i
 */
template <typename SCALAR_T>
void centroidalFootKinematics(RigidBodyModel<SCALAR_T>& model, const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& x,
                              const Eigen::Matrix<SCALAR_T, Eigen::Dynamic, 1>& u, Eigen::Matrix<SCALAR_T, 3 * NUM_LEGS, 1>& footPos,
                              Eigen::Matrix<SCALAR_T, 3 * NUM_LEGS, 1>& footVel) {
  using vec3_t = Eigen::Matrix<SCALAR_T, 3, 1>;
  const vec3_t basePos = x.template segment<3>(IDX_C_POS);
  const vec3_t euler = x.template segment<3>(IDX_C_EULER);
  const Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1> q = x.template segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q);
  const Eigen::Matrix<SCALAR_T, CENTROIDAL_NUM_JOINTS, 1> dq = u.template segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ);

  const CentroidalQuantities<SCALAR_T> c = computeCentroidalQuantities<SCALAR_T>(model, euler, q);
  vec3_t omegaBase, vBase;
  baseVelocityFromMomentum<SCALAR_T>(c, x.template segment<3>(IDX_C_VCOM), x.template segment<3>(IDX_C_ANG), dq, omegaBase, vBase);

  const vec3_t zero = vec3_t::Zero();  // reference point of the foot kinematics: base frame origin
  for (size_t i = 0; i < NUM_LEGS; i++) {
    const vec3_t qLeg = q.template segment<3>(3 * i);
    const vec3_t dqLeg = dq.template segment<3>(3 * i);
    footPos.template segment<3>(3 * i) = footPositionWorld<SCALAR_T>(i, basePos, euler, qLeg, zero);
    footVel.template segment<3>(3 * i) = footVelocityWorld<SCALAR_T>(i, vBase, euler, omegaBase, qLeg, dqLeg, zero);
  }
}

}  // namespace legged_mpc
