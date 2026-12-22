#include "legged_mpc/FootholdPlan.h"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>

#include "legged_trajectory/FootSwingTrajectory.hpp"

namespace legged_mpc {

void FootholdPlan::getSwingHeight(size_t leg, double t, double& height, double& heightRate) const {
  const auto& segments = swings[leg];
  if (segments.empty()) throw std::runtime_error("[FootholdPlan] no swing height for leg " + std::to_string(leg));
  auto it = std::upper_bound(segments.begin(), segments.end(), t, [](double time, const SwingHeightSegment& s) { return time < s.tStart; });
  if (it != segments.begin()) --it;

  const double duration = it->tEnd - it->tStart;
  const double phase = std::min(std::max((t - it->tStart) / duration, 0.0), 1.0);
  // height polynomial of the trajectory layer's swing (static function: called from several solver threads)
  const Eigen::Vector3d z =
      PolynomialSwingTrajectory::FuncPoly6th(phase * duration, 0.0, duration, it->liftOff, 0.0, 0.0, it->touchDown, 0.0, 0.0, it->mid);
  height = z(0);
  heightRate = z(1);
}

double FootholdPlan::getSwingPhase(size_t leg, double t) const {
  const auto& segments = swings[leg];
  if (segments.empty()) throw std::runtime_error("[FootholdPlan] no swing segment for leg " + std::to_string(leg));
  auto it = std::upper_bound(segments.begin(), segments.end(), t, [](double time, const SwingHeightSegment& s) { return time < s.tStart; });
  if (it != segments.begin()) --it;
  return std::min(std::max((t - it->tStart) / (it->tEnd - it->tStart), 0.0), 1.0);
}

bool FootholdPlan::getSwingPoint(size_t leg, double t, Eigen::Vector3d& point, Eigen::Vector3d& pointRate) const {
  const auto& segments = swings[leg];
  if (segments.empty()) return false;
  auto it = std::upper_bound(segments.begin(), segments.end(), t, [](double time, const SwingHeightSegment& s) { return time < s.tStart; });
  if (it != segments.begin()) --it;
  if (!it->hasPlaneReference) return false;

  const double duration = it->tEnd - it->tStart;
  const double s = std::min(std::max((t - it->tStart) / duration, 0.0), 1.0);
  const double sigma = s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
  const double sigmaDot = 30.0 * s * s * (1.0 - s) * (1.0 - s) / duration;
  point = it->start + sigma * (it->target - it->start);
  pointRate = sigmaDot * (it->target - it->start);
  return true;
}

const FootholdSegment* FootholdPlan::getFoothold(size_t leg, double t) const {
  // the contact changes half a control period before the tick of the touchdown (see buildModeSchedule())
  constexpr double kTol = 0.002;
  const auto& segments = footholds[leg];
  auto it = std::upper_bound(segments.begin(), segments.end(), t + kTol, [](double time, const FootholdSegment& s) { return time < s.tStart; });
  if (it == segments.begin()) return nullptr;
  --it;
  return t <= it->tEnd ? &(*it) : nullptr;
}

void buildFootholds(const TrajectoryPreview& preview, FootholdPlan& plan) {
  for (size_t i = 0; i < NUM_LEGS; i++) {
    plan.footholds[i].clear();
    for (const StancePreview& st : preview.stances[i]) {
      if (!st.measured) plan.footholds[i].push_back({st.tStart, st.tEnd, st.pos});
    }
  }
}

void buildSwingHeights(const PreviewSnapshot& snapshot, const TrajectoryPreview& preview, double clearance, FootholdPlan& plan) {
  const Eigen::Vector3d n = plan.terrainNormal.normalized();
  // the estimated ground plane goes through the foot points of the feet in contact: n.p = groundOffset on it
  const double ground = snapshot.groundOffset;

  for (size_t i = 0; i < NUM_LEGS; i++) {
    plan.swings[i].clear();
    for (const SwingPreview& sw : preview.swings[i]) {
      double liftOff = ground;
      if (plan.swings[i].empty()) {
        liftOff = n.dot(snapshot.contact[i] == 1 ? snapshot.pFootMeasured[i] : snapshot.p0[i]);
      }
      // as Trajectory::run(): the top is the clearance above the ground plane, or above the swing start if that is higher
      plan.swings[i].push_back({sw.tStart, sw.tEnd, liftOff, std::max(liftOff, ground) + clearance, ground, true, sw.start, sw.target});
    }
  }
}

}  // namespace legged_mpc
