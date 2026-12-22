#pragma once

#include <cstddef>

#include <Eigen/Dense>

#include "legged_common/kinematics.hpp"
#include "legged_common/matTools.hpp"
#include "legged_mpc/CentroidalDefinitions.h"

namespace legged_mpc {

/**
 * World frame foot position and velocity from the base motion and the joints, on top of the project kinematics
 * (legged_common Leg), templated on the scalar (double or CppAD). No value-dependent branches.
 *
 * Foot point: foot sphere center (as Leg::calcFootPos); the contact point lies one foot radius below it.
 * Leg index: project order, 0 RF, 1 LF, 2 RH, 3 LH.
 * The base motion is given at a reference point fixed to the base, refOffset = base origin -> reference point in the
 * body frame: zero for the base origin, ModelParams::comOffsetBody for the CoM (the MPC state).
 *
 * Leg::calcFootPos writes to a member, so every call works on its own Leg object. This makes the functions safe to
 * call from the MPC thread and the control loop. No heap allocation for double.
 */
template <typename SCALAR_T>
Leg<SCALAR_T> makeLeg(size_t leg) {
  constexpr int legId[NUM_LEGS] = {2, 1, 4, 3};  // Leg constructor: 1 LF, 2 RF, 3 LB, 4 RB
  return Leg<SCALAR_T>(legId[leg]);
}

/** Body to world rotation from the MPC state's Euler angles (yaw, pitch, roll) */
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 3, 3> bodyToWorldRotation(const Eigen::Matrix<SCALAR_T, 3, 1>& eulerZyx) {
  return RotateYaw<SCALAR_T>(eulerZyx(0)) * RotatePitch<SCALAR_T>(eulerZyx(1)) * RotateRoll<SCALAR_T>(eulerZyx(2));
}

/** s = p_ref + R (FK(q) - refOffset) */
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 3, 1> footPositionWorld(size_t leg, const Eigen::Matrix<SCALAR_T, 3, 1>& refPos,
                                                const Eigen::Matrix<SCALAR_T, 3, 1>& eulerZyx, const Eigen::Matrix<SCALAR_T, 3, 1>& q,
                                                const Eigen::Matrix<SCALAR_T, 3, 1>& refOffset) {
  using vec3_t = Eigen::Matrix<SCALAR_T, 3, 1>;
  using mat3_t = Eigen::Matrix<SCALAR_T, 3, 3>;
  const mat3_t R = bodyToWorldRotation<SCALAR_T>(eulerZyx);
  const vec3_t r = makeLeg<SCALAR_T>(leg).calcFootPos(q, FrameType::BASE) - refOffset;
  return refPos + R * r;
}

/** s_dot = v_ref + omega x R (FK(q) - refOffset) + R J(q) q_dot, omega in the world frame */
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 3, 1> footVelocityWorld(size_t leg, const Eigen::Matrix<SCALAR_T, 3, 1>& refVel,
                                                const Eigen::Matrix<SCALAR_T, 3, 1>& eulerZyx,
                                                const Eigen::Matrix<SCALAR_T, 3, 1>& omegaWorld, const Eigen::Matrix<SCALAR_T, 3, 1>& q,
                                                const Eigen::Matrix<SCALAR_T, 3, 1>& dq, const Eigen::Matrix<SCALAR_T, 3, 1>& refOffset) {
  using vec3_t = Eigen::Matrix<SCALAR_T, 3, 1>;
  using mat3_t = Eigen::Matrix<SCALAR_T, 3, 3>;
  Leg<SCALAR_T> legKin = makeLeg<SCALAR_T>(leg);
  const mat3_t R = bodyToWorldRotation<SCALAR_T>(eulerZyx);
  const vec3_t r = R * (legKin.calcFootPos(q, FrameType::BASE) - refOffset);
  const vec3_t vRel = R * legKin.calcFootVel(q, dq);
  return refVel + omegaWorld.cross(r) + vRel;
}

}  // namespace legged_mpc
