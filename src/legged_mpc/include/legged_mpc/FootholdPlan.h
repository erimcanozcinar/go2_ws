#pragma once

#include <array>
#include <vector>
#include <Eigen/Dense>

#include "legged_mpc/SrbDefinitions.h"

namespace legged_mpc {

// One stance phase of one leg: the foot stays at pos (world frame, contact point) during [tStart, tEnd]
struct StanceSegment {
  double tStart;
  double tEnd;
  Eigen::Vector3d pos;
};

// Foot positions over the horizon (time-varying parameter of the SRB dynamics, not optimized)
struct FootholdPlan {
  std::array<std::vector<StanceSegment>, NUM_LEGS> legs;  // per leg, sorted by time
  Eigen::Vector3d terrainNormal = Eigen::Vector3d::UnitZ(); // world frame

  /**
   * Foot position of a leg at time t. Inside a stance segment its position; in swing the position of the next
   * touchdown (irrelevant for the dynamics since the swing force is constrained to zero); after the last segment
   * the last position. Returns zero if the leg has no segment.
   */
  Eigen::Vector3d getFoothold(size_t leg, double t) const;
};

}  // namespace legged_mpc
