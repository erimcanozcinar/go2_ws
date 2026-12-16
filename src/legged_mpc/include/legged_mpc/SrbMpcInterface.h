#pragma once

#include <memory>
#include <string>

#include <ocs2_core/initialization/Initializer.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_oc/oc_problem/OptimalControlProblem.h>
#include <ocs2_sqp/SqpMpc.h>
#include <ocs2_sqp/SqpSettings.h>

#include "legged_mpc/SrbConstraints.h"
#include "legged_mpc/SrbModelParams.h"
#include "legged_mpc/SrbReferenceManager.h"

namespace legged_mpc {

/**
 * Builds the SRB optimal control problem from a task file (all weights and solver settings there) and the URDF
 * (mass, inertia, CoM offset via rbdyn).
 */
class SrbMpcInterface {
 public:
  SrbMpcInterface(const std::string& taskFile, const std::string& urdfFile, bool verbose = true);

  const SrbModelParams& getModelParams() const { return modelParams_; }
  const ocs2::OptimalControlProblem& getOptimalControlProblem() const { return *problemPtr_; }
  const ocs2::Initializer& getInitializer() const { return *initializerPtr_; }
  std::shared_ptr<SrbReferenceManager> getReferenceManagerPtr() const { return referenceManagerPtr_; }
  const ocs2::mpc::Settings& mpcSettings() const { return mpcSettings_; }
  const ocs2::sqp::Settings& sqpSettings() const { return sqpSettings_; }
  const FrictionPyramidConstraint::Config& frictionConfig() const { return frictionConfig_; }

  /** New SQP-MPC on this problem, connected to the shared reference manager. */
  std::unique_ptr<ocs2::SqpMpc> makeMpc() const;

  /** Nominal (gravity compensating) input for a mode. */
  ocs2::vector_t getNominalInput(size_t mode) const;

  /** Nominal state: CoM above the origin at the nominal base height, zero orientation and velocities. */
  ocs2::vector_t getNominalState() const;

 private:
  SrbModelParams modelParams_;
  ocs2::mpc::Settings mpcSettings_;
  ocs2::sqp::Settings sqpSettings_;
  FrictionPyramidConstraint::Config frictionConfig_;

  std::shared_ptr<SrbReferenceManager> referenceManagerPtr_;
  std::unique_ptr<ocs2::OptimalControlProblem> problemPtr_;
  std::unique_ptr<ocs2::Initializer> initializerPtr_;
};

}  // namespace legged_mpc
