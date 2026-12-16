#include "legged_mpc/SrbReferenceManager.h"

namespace legged_mpc {

SrbReferenceManager::SrbReferenceManager(ocs2::TargetTrajectories initialTargetTrajectories, ocs2::ModeSchedule initialModeSchedule,
                                         FootholdPlan initialFootholdPlan)
    : ocs2::ReferenceManager(std::move(initialTargetTrajectories), std::move(initialModeSchedule)),
      footholdPlan_(std::move(initialFootholdPlan)) {}

void SrbReferenceManager::modifyReferences(ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState,
                                           ocs2::TargetTrajectories& targetTrajectories, ocs2::ModeSchedule& modeSchedule) {
  footholdPlan_.updateFromBuffer();
  if (updateCallback_) {
    updateCallback_(initTime, finalTime, initState, targetTrajectories, modeSchedule, footholdPlan_.get());
  }
}

}  // namespace legged_mpc
