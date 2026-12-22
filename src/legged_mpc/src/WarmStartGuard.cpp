#include "legged_mpc/WarmStartGuard.h"

#include <algorithm>

namespace legged_mpc {

bool isWarmStartCompatible(const ocs2::ModeSchedule& previous, double previousInitTime, double previousFinalTime,
                           const ocs2::ModeSchedule& next) {
  // same convention as TrajectorySpreading::set: an event at the query time has already happened
  const auto modeAt = [](const ocs2::ModeSchedule& schedule, double time) {
    return schedule.modeSequence.begin() +
           (std::upper_bound(schedule.eventTimes.begin(), schedule.eventTimes.end(), time) - schedule.eventTimes.begin());
  };
  const auto previousEnd = modeAt(previous, previousFinalTime) + 1;
  const auto nextBegin = modeAt(next, previousInitTime), nextEnd = modeAt(next, previousFinalTime) + 1;
  const auto match = std::find(modeAt(previous, previousInitTime), previousEnd, *nextBegin);
  return std::equal(match, previousEnd, nextBegin, nextEnd);
}

void WarmStartGuard::preSolverRun(ocs2::scalar_t /*initTime*/, ocs2::scalar_t /*finalTime*/, const ocs2::vector_t& /*initState*/,
                                  const ocs2::ReferenceManagerInterface& referenceManager) {
  if (started_ && (!finished_ || !isWarmStartCompatible(previous_, previousInitTime_, previousFinalTime_, referenceManager.getModeSchedule()))) {
    solver_.reset();
  }
  started_ = true;
  finished_ = false;
}

void WarmStartGuard::postSolverRun(const ocs2::PrimalSolution& primalSolution) {
  previous_ = primalSolution.modeSchedule_;
  previousInitTime_ = primalSolution.timeTrajectory_.front();
  previousFinalTime_ = primalSolution.timeTrajectory_.back();
  finished_ = true;
}

}  // namespace legged_mpc
