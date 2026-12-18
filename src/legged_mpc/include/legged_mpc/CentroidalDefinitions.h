#pragma once

#include <cstddef>

#include "legged_mpc/SrbDefinitions.h"

namespace legged_mpc {

// Centroidal model (Liu, Xiao, Li 2024, equations 3-5). Leg order as in SrbDefinitions.h: 0 RF, 1 LF, 2 RH, 3 LH;
// joints HAA, HFE, KFE within a leg.
//
// State x (24): [h / m (6), base pose (6), joint angles (12)]
//   h / m : normalized centroidal momentum, world axes: l / m = CoM velocity (3), k / m = angular momentum about the CoM / mass (3)
//   base pose : base frame origin (3, world), ZYX Euler angles (yaw, pitch, roll)
// Input u (24): [contact forces (12, world), joint velocities (12)]
constexpr int CENTROIDAL_NUM_JOINTS = 3 * NUM_LEGS;
constexpr size_t CENTROIDAL_STATE_DIM = 12 + CENTROIDAL_NUM_JOINTS;
constexpr size_t CENTROIDAL_INPUT_DIM = 3 * NUM_LEGS + CENTROIDAL_NUM_JOINTS;

constexpr int IDX_C_VCOM = 0;    // l / m
constexpr int IDX_C_ANG = 3;     // k / m
constexpr int IDX_C_POS = 6;     // base frame origin
constexpr int IDX_C_EULER = 9;   // yaw, pitch, roll
constexpr int IDX_C_Q = 12;      // joint angles

constexpr int IDX_C_FORCE = 0;   // contact forces
constexpr int IDX_C_DQ = 12;     // joint velocities

// Generalized velocity of the whole robot, same as the WBC (rbdyn, ReferenceFrame::GLOBAL):
//   [omega_base (3, world), v_base (3, world, base frame origin), joint velocities (12)]
constexpr int CENTROIDAL_GEN_VEL_DIM = 6 + CENTROIDAL_NUM_JOINTS;

}  // namespace legged_mpc
