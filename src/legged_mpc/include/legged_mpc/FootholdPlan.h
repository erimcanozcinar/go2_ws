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
  // Motion in the terrain plane (optional, only the components in the plane are used): from start to target with the
  // time scaling of the trajectory layer's swing polynomial. hasPlaneReference false: the motion in the plane is free.
  bool hasPlaneReference = false;
  Eigen::Vector3d start = Eigen::Vector3d::Zero();    // foot point at tStart, world
  Eigen::Vector3d target = Eigen::Vector3d::Zero();   // foot point at tEnd, world (foot end position of FootEndPos)
};

// One predicted stance phase of one leg: where the trajectory layer (FootEndPos) would put the foot.
struct FootholdSegment {
  double tStart;
  double tEnd;
  Eigen::Vector3d pos;  // foot point (sphere center), world frame
};

// Foot references over the horizon, not optimized: swing height profiles and the terrain normal. The footholds
// themselves are chosen by the MPC.
struct FootholdPlan {
  std::array<std::vector<SwingHeightSegment>, NUM_LEGS> swings;  // per leg, sorted by time
  // Foothold references of the stance phases that start within the horizon, per leg, sorted by time. Only a reference
  // for CentroidalFootholdCost: the foothold itself is chosen by the MPC. A leg that is in stance now has no entry for
  // that stance (its foot cannot move any more).
  std::array<std::vector<FootholdSegment>, NUM_LEGS> footholds;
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

  /**
   * Swing reference of a leg in the terrain plane and its time derivative: point = start + sigma(s) (target - start)
   * with the swing phase s and sigma(s) = 10 s^3 - 15 s^4 + 6 s^5 (the trajectory layer's 5th order polynomial with
   * zero velocity and acceleration at both ends). Same segment as getSwingHeight(). Returns false if the leg has no
   * swing segment or the segment has no plane reference.
   */
  bool getSwingPoint(size_t leg, double t, Eigen::Vector3d& point, Eigen::Vector3d& pointRate) const;

  /** Foothold reference of the stance phase the leg is in at t, nullptr if there is none. */
  const FootholdSegment* getFoothold(size_t leg, double t) const;
};

/**
 * Fills plan.swings (heights along plan.terrainNormal) from the preview and the snapshot it was built from, with the
 * rules of Trajectory::run():
 *   touchdown: on the estimated ground plane of the snapshot (plan.terrainNormal must be its normal)
 *   lift-off:  running swing: the trajectory layer's swing start; foot now in stance: its measured height; later swings:
 *              the ground plane
 *   mid-swing: clearance above the ground plane, or above the lift-off height if that is higher
 *   plane:     from the swing start to the foot end position of FootEndPos (SwingPreview::start / target)
 * Foot points as in the trajectory layer (sphere centers; the plane goes through them), so the foot radius is included
 * in all heights.
 * Allocates (vectors): MPC thread only.
 */
void buildSwingHeights(const PreviewSnapshot& snapshot, const TrajectoryPreview& preview, double clearance, FootholdPlan& plan);

/**
 * Fills plan.footholds from the predicted touchdowns of the preview (TrajectoryPreview::stances that are not measured):
 * the foot end positions of the trajectory layer's FootEndPos for the commanded motion. Allocates: MPC thread only.
 */
void buildFootholds(const TrajectoryPreview& preview, FootholdPlan& plan);

}  // namespace legged_mpc
