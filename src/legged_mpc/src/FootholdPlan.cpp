#include "legged_mpc/FootholdPlan.h"

namespace legged_mpc {

Eigen::Vector3d FootholdPlan::getFoothold(size_t leg, double t) const {
  const auto& segments = legs[leg];
  if (segments.empty()) return Eigen::Vector3d::Zero();
  for (const auto& s : segments) {
    if (t <= s.tEnd) return s.pos;  // inside this segment, or in the swing before it
  }
  return segments.back().pos;
}

}  // namespace legged_mpc
