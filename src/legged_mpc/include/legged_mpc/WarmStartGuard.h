#pragma once

#include <ocs2_core/reference/ModeSchedule.h>
#include <ocs2_oc/oc_solver/SolverBase.h>
#include <ocs2_oc/synchronized_module/SolverSynchronizedModule.h>

namespace legged_mpc {

/**
 * True if the previous solution (mode schedule, start and end time) can be fitted to the new mode schedule without cutting
 * it: over the time of the previous solution both have the same mode sequence, apart from leading modes that are over.
 */
bool isWarmStartCompatible(const ocs2::ModeSchedule& previous, double previousInitTime, double previousFinalTime,
                           const ocs2::ModeSchedule& next);

/**
 * Drops the solver's previous solution when the mode schedule changed in a way that it cannot be fitted to (a gait switch
 * by the user) or when the last solve failed; that solve then starts from the initializer (constant state, nominal input).
 *
 * Reason: in this case OCS2's TrajectorySpreading (used by SqpSolver for the warm start) has memory errors: without a
 * common mode it indexes outside its arrays, and after cutting the trajectories it still reads and writes cut elements.
 * The solver calls preSolverRun() after the reference manager and before it touches the previous solution.
 */
class WarmStartGuard final : public ocs2::SolverSynchronizedModule {
 public:
  explicit WarmStartGuard(ocs2::SolverBase& solver) : solver_(solver) {}  // the solver owns this module

  void preSolverRun(ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState,
                    const ocs2::ReferenceManagerInterface& referenceManager) override;
  void postSolverRun(const ocs2::PrimalSolution& primalSolution) override;

 private:
  ocs2::SolverBase& solver_;
  ocs2::ModeSchedule previous_;
  double previousInitTime_ = 0.0, previousFinalTime_ = 0.0;
  bool started_ = false, finished_ = false;
};

}  // namespace legged_mpc
