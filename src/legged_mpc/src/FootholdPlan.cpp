#include "legged_mpc/FootholdPlan.h"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>

#include "legged_trajectory/FootSwingTrajectory.hpp"

namespace legged_mpc {

Eigen::Vector3d FootholdPlan::getFoothold(size_t leg, double t) const {
  const auto& segments = legs[leg];
  if (segments.empty()) return Eigen::Vector3d::Zero();
  for (const auto& s : segments) {
    if (t <= s.tEnd) return s.pos;  // inside this segment, or in the swing before it
  }
  return segments.back().pos;
}

void FootholdPlan::getSwingHeight(size_t leg, double t, double& height, double& heightRate) const {
  const auto& segments = swings[leg];
  if (segments.empty()) throw std::runtime_error("[FootholdPlan] no swing height for leg " + std::to_string(leg));
  auto it = std::upper_bound(segments.begin(), segments.end(), t, [](double time, const SwingHeightSegment& s) { return time < s.tStart; });
  if (it != segments.begin()) --it;

  const double duration = it->tEnd - it->tStart;
  const double phase = std::min(std::max((t - it->tStart) / duration, 0.0), 1.0);
  PolynomialSwingTrajectory trajectory;  // local object: called from several solver threads
  trajectory.setSwingTime(duration);
  trajectory.footStepPlanner(phase, Eigen::Vector3d(0.0, 0.0, it->liftOff), Eigen::Vector3d(0.0, 0.0, it->touchDown), it->mid);
  height = trajectory.getFootPos()(2);
  heightRate = trajectory.getFootVel()(2);
}

double FootholdPlan::getSwingPhase(size_t leg, double t) const {
  const auto& segments = swings[leg];
  if (segments.empty()) throw std::runtime_error("[FootholdPlan] no swing segment for leg " + std::to_string(leg));
  auto it = std::upper_bound(segments.begin(), segments.end(), t, [](double time, const SwingHeightSegment& s) { return time < s.tStart; });
  if (it != segments.begin()) --it;
  return std::min(std::max((t - it->tStart) / (it->tEnd - it->tStart), 0.0), 1.0);
}

void buildSwingHeights(const PreviewSnapshot& snapshot, const TrajectoryPreview& preview, double clearance, FootholdPlan& plan) {
  const Eigen::Vector3d n = plan.terrainNormal.normalized();
  double sum = 0.0, lowest = std::numeric_limits<double>::max();
  int numStance = 0;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    if (snapshot.contact[i] == 1) {
      sum += n.dot(snapshot.pFootMeasured[i]);
      numStance++;
    } else {
      lowest = std::min(lowest, n.dot(snapshot.p0[i]));
    }
  }
  const double ground = numStance > 0 ? sum / numStance : lowest;

  for (size_t i = 0; i < NUM_LEGS; i++) {
    plan.swings[i].clear();
    for (const SwingPreview& sw : preview.swings[i]) {
      double liftOff = ground;
      if (plan.swings[i].empty()) {
        liftOff = n.dot(snapshot.contact[i] == 1 ? snapshot.pFootMeasured[i] : snapshot.p0[i]);
      } else if (sw.restarted) {
        double rate;
        plan.getSwingHeight(i, sw.tStart, liftOff, rate);
      }
      plan.swings[i].push_back({sw.tStart, sw.tEnd, liftOff, ground + clearance, ground});
    }
  }
}

}  // namespace legged_mpc
