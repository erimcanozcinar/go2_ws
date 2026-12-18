#pragma once

#include <array>
#include <cstddef>

namespace legged_mpc {

// Leg order follows the project: 0 RF, 1 LF, 2 RH (RB in code), 3 LH (LB in code)
constexpr size_t NUM_LEGS = 4;

// Mode = 4 bit contact mask, bit i set <=> leg i in contact (project leg order)
using contact_flag_t = std::array<bool, NUM_LEGS>;

constexpr size_t MODE_STANCE = 0b1111;  // 15
constexpr size_t MODE_FLY = 0b0000;      // 0

inline size_t contactFlagsToMode(const contact_flag_t& flags) {
  size_t mode = 0;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    if (flags[i]) mode |= (size_t(1) << i);
  }
  return mode;
}

inline contact_flag_t modeToContactFlags(size_t mode) {
  contact_flag_t flags;
  for (size_t i = 0; i < NUM_LEGS; i++) flags[i] = ((mode >> i) & 1u) != 0;
  return flags;
}

inline size_t numContacts(size_t mode) {
  size_t n = 0;
  for (size_t i = 0; i < NUM_LEGS; i++) n += (mode >> i) & 1u;
  return n;
}

// Centroidal model (Liu, Xiao, Li 2024, equations 3-5). Joints HAA, HFE, KFE within a leg.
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
