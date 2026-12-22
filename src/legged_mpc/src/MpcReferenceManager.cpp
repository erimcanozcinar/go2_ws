#include "legged_mpc/MpcReferenceManager.h"

namespace legged_mpc {

void buildModeSchedule(const PreviewSnapshot& snapshot, const TrajectoryPreview& preview, ocs2::ModeSchedule& modeSchedule) {
  modeSchedule.eventTimes = preview.eventTimes;
  for (auto& te : modeSchedule.eventTimes) te -= 0.5 * snapshot.dT;
  modeSchedule.modeSequence.resize(preview.contactSequence.size());
  for (size_t k = 0; k < preview.contactSequence.size(); k++) {
    contact_flag_t flags;
    for (size_t i = 0; i < NUM_LEGS; i++) flags[i] = preview.contactSequence[k][i] == 1;
    modeSchedule.modeSequence[k] = contactFlagsToMode(flags);
  }
}

MpcReferenceManager::MpcReferenceManager(ocs2::TargetTrajectories initialTargetTrajectories, ocs2::ModeSchedule initialModeSchedule,
                                         FootholdPlan initialFootholdPlan)
    : ocs2::ReferenceManager(std::move(initialTargetTrajectories), std::move(initialModeSchedule)),
      footholdPlan_(std::move(initialFootholdPlan)) {}

void MpcReferenceManager::modifyReferences(ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState,
                                           ocs2::TargetTrajectories& targetTrajectories, ocs2::ModeSchedule& modeSchedule) {
  footholdPlan_.updateFromBuffer();
  if (updateCallback_) {
    updateCallback_(initTime, finalTime, initState, targetTrajectories, modeSchedule, footholdPlan_.get());
  }
}

}  // namespace legged_mpc
