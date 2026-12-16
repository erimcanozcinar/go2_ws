#pragma once

#include <array>
#include <cstddef>

namespace legged_mpc {

// Leg order follows the project: 0 RF, 1 LF, 2 RH (RB in code), 3 LH (LB in code)
constexpr size_t NUM_LEGS = 4;

// State x (12): [p_com(3) world, theta(3) ZYX Euler (yaw, pitch, roll), v_com(3) world, omega(3) world]
// Input u (12): [f_RF, f_LF, f_RH, f_LH], world frame contact forces
constexpr size_t STATE_DIM = 12;
constexpr size_t INPUT_DIM = 3 * NUM_LEGS;

constexpr int IDX_POS = 0;
constexpr int IDX_EULER = 3;  // yaw, pitch, roll
constexpr int IDX_VEL = 6;
constexpr int IDX_OMEGA = 9;

// Flow map parameters: 4 foot positions (12), mass (1), body inertia I_B (9, row major), I_B^-1 (9, row major)
constexpr size_t PARAM_FOOT = 0;
constexpr size_t PARAM_MASS = 12;
constexpr size_t PARAM_INERTIA = 13;
constexpr size_t PARAM_INERTIA_INV = 22;
constexpr size_t NUM_FLOW_MAP_PARAMS = 31;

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

}  // namespace legged_mpc
