#pragma once

#include <array>
#include <vector>
#include <Eigen/Dense>

#include "legged_mpc/SrbDefinitions.h"
#include "legged_trajectory/TrajectoryPreview.hpp"

namespace legged_mpc {

// One stance phase of one leg: the foot stays at pos (world frame, contact point) during [tStart, tEnd]
struct StanceSegment {
  double tStart;
  double tEnd;
  Eigen::Vector3d pos;
};

// One swing phase of one leg: height of the foot point (foot sphere center) along the terrain normal, n.s [m].
// A swing restarted in the air by a gait switch starts before the end of the previous segment and replaces it.
struct SwingHeightSegment {
  double tStart;
  double tEnd;
  double liftOff;    // height at tStart
  double mid;        // height at the middle of the swing
  double touchDown;  // height at tEnd
};

// Foot references over the horizon, not optimized. Fixed foothold model: stance positions (time-varying parameter of the
// SRB dynamics). Joint kinematics model: swing height profiles (the stance positions are left empty).
struct FootholdPlan {
  std::array<std::vector<StanceSegment>, NUM_LEGS> legs;  // per leg, sorted by time
  std::array<std::vector<SwingHeightSegment>, NUM_LEGS> swings;  // per leg, sorted by time
  Eigen::Vector3d terrainNormal = Eigen::Vector3d::UnitZ(); // world frame

  /**
   * Foot position of a leg at time t. Inside a stance segment its position; in swing the position of the next
   * touchdown (irrelevant for the dynamics since the swing force is constrained to zero); after the last segment
   * the last position. Returns zero if the leg has no segment.
   */
  Eigen::Vector3d getFoothold(size_t leg, double t) const;

  /**
   * Swing height reference of a leg and its time derivative: vertical part of the trajectory layer's polynomial swing
   * (zero velocity and acceleration at both ends). The latest segment that started by t is used; between two swings the
   * height stays at the touchdown height of the earlier one, before the first swing at its lift-off height. Throws if the
   * leg has no swing segment.
   */
  void getSwingHeight(size_t leg, double t, double& height, double& heightRate) const;

  /** Phase in [0, 1] of the swing segment that getSwingHeight() uses at t. Throws if the leg has no swing segment. */
  double getSwingPhase(size_t leg, double t) const;
};

/**
 * Fills plan.swings (heights along plan.terrainNormal) from the preview and the snapshot it was built from:
 *   touchdown: ground = mean height of the feet now in stance (lowest swing start if no foot is down)
 *   lift-off:  running swing: the trajectory layer's swing start; foot now in stance: its measured height; later swings:
 *              ground; restarted swing: height of the previous profile at that time
 *   mid-swing: ground + clearance
 * Foot points as in the trajectory layer (sphere centers), so the foot radius is included in all heights.
 * Allocates (vectors): MPC thread only.
 */
void buildSwingHeights(const PreviewSnapshot& snapshot, const TrajectoryPreview& preview, double clearance, FootholdPlan& plan);

}  // namespace legged_mpc
