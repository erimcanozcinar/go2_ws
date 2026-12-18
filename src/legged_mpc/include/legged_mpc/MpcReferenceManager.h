#pragma once

#include <functional>

#include <ocs2_core/thread_support/BufferedValue.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>

#include "legged_mpc/FootholdPlan.h"
#include "legged_mpc/CentroidalDefinitions.h"

namespace legged_mpc {

/**
 * Mode schedule = contact schedule of the gait scheduler (preview built from this snapshot). The contact change predicted
 * for a control tick already holds at that tick, while OCS2's modeAtTime(eventTime) returns the mode before the event: the
 * events are shifted by half a control period, so that the mode at every tick equals the scheduler's contact state.
 */
void buildModeSchedule(const PreviewSnapshot& snapshot, const TrajectoryPreview& preview, ocs2::ModeSchedule& modeSchedule);

/**
 * Reference manager holding the three solver-synchronized references: target trajectories, mode schedule
 * (contact schedule, mode = contact mask) and the foothold plan. All three are buffered: setters may be called
 * from any thread, the solver swaps them in preSolverRun() so they never change during a solve.
 *
 * An optional callback runs inside preSolverRun() (MPC thread), after the buffers are swapped; it may overwrite
 * the three references in place (used later to build the horizon preview from a control-thread snapshot).
 */
class MpcReferenceManager : public ocs2::ReferenceManager {
 public:
  using UpdateCallback = std::function<void(ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState,
                                            ocs2::TargetTrajectories& targetTrajectories, ocs2::ModeSchedule& modeSchedule,
                                            FootholdPlan& footholdPlan)>;

  MpcReferenceManager(ocs2::TargetTrajectories initialTargetTrajectories, ocs2::ModeSchedule initialModeSchedule,
                      FootholdPlan initialFootholdPlan);
  ~MpcReferenceManager() override = default;

  void setFootholdPlan(const FootholdPlan& plan) { footholdPlan_.setBuffer(plan); }
  void setFootholdPlan(FootholdPlan&& plan) { footholdPlan_.setBuffer(std::move(plan)); }
  const FootholdPlan& getFootholdPlan() const { return footholdPlan_.get(); }

  void setUpdateCallback(UpdateCallback callback) { updateCallback_ = std::move(callback); }

  size_t getModeAtTime(ocs2::scalar_t time) const { return getModeSchedule().modeAtTime(time); }
  bool isInContact(size_t leg, ocs2::scalar_t time) const { return ((getModeAtTime(time) >> leg) & 1u) != 0; }

 protected:
  void modifyReferences(ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState,
                        ocs2::TargetTrajectories& targetTrajectories, ocs2::ModeSchedule& modeSchedule) override;

 private:
  ocs2::BufferedValue<FootholdPlan> footholdPlan_;
  UpdateCallback updateCallback_;
};

}  // namespace legged_mpc
