#pragma once

#include <array>
#include <vector>
#include <Eigen/Dense>

#include "legged_mpc/CentroidalDefinitions.h"
#include "legged_trajectory/TrajectoryPreview.hpp"

namespace legged_mpc {

// One swing phase of one leg: height of the foot point (foot sphere center) along the terrain normal, n.s [m].
struct SwingHeightSegment {
  double tStart;
  double tEnd;
  double liftOff;    // height at tStart
  double mid;        // height at the middle of the swing
  double touchDown;  // height at tEnd
};

// Foot references over the horizon, not optimized: swing height profiles and the terrain normal. The footholds
// themselves are chosen by the MPC.
struct FootholdPlan {
  std::array<std::vector<SwingHeightSegment>, NUM_LEGS> swings;  // per leg, sorted by time
  Eigen::Vector3d terrainNormal = Eigen::Vector3d::UnitZ(); // world frame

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
 * Fills plan.swings (heights along plan.terrainNormal) from the preview and the snapshot it was built from, with the
 * rules of Trajectory::run():
 *   touchdown: on the estimated ground plane of the snapshot (plan.terrainNormal must be its normal)
 *   lift-off:  running swing: the trajectory layer's swing start; foot now in stance: its measured height; later swings:
 *              the ground plane
 *   mid-swing: clearance above the ground plane, or above the lift-off height if that is higher
 * Foot points as in the trajectory layer (sphere centers; the plane goes through them), so the foot radius is included
 * in all heights.
 * Allocates (vectors): MPC thread only.
 */
void buildSwingHeights(const PreviewSnapshot& snapshot, const TrajectoryPreview& preview, double clearance, FootholdPlan& plan);

}  // namespace legged_mpc
