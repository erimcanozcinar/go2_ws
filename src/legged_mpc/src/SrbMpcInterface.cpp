#include "legged_mpc/SrbMpcInterface.h"

#include <iostream>
#include <stdexcept>

#include <boost/filesystem.hpp>

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>

#include "legged_mpc/SrbCost.h"
#include "legged_mpc/SrbDynamics.h"

namespace legged_mpc {

namespace {
ocs2::matrix_t loadDiagonal(const std::string& file, const std::string& name, size_t size) {
  ocs2::vector_t diag(size);
  ocs2::loadData::loadEigenMatrix(file, name, diag);
  return diag.asDiagonal();
}
}  // namespace

SrbMpcInterface::SrbMpcInterface(const std::string& taskFile, const std::string& urdfFile, bool verbose) {
  if (!boost::filesystem::exists(taskFile)) throw std::runtime_error("[SrbMpcInterface] task file not found: " + taskFile);
  if (!boost::filesystem::exists(urdfFile)) throw std::runtime_error("[SrbMpcInterface] URDF not found: " + urdfFile);

  // Model
  double nominalBaseHeight = 0.3;
  std::string modelFolder = "/tmp/legged_mpc";
  bool recompileLibraries = true;
  bool modelVerbose = false;
  ocs2::loadData::loadCppDataType(taskFile, "model.nominalBaseHeight", nominalBaseHeight);
  ocs2::loadData::loadCppDataType(taskFile, "model.modelFolder", modelFolder);
  ocs2::loadData::loadCppDataType(taskFile, "model.recompileLibraries", recompileLibraries);
  ocs2::loadData::loadCppDataType(taskFile, "model.verbose", modelVerbose);
  modelParams_ = computeSrbModelParams(urdfFile, nominalBaseHeight);
  if (verbose) {
    std::cerr << "[SrbMpcInterface] mass " << modelParams_.mass << " kg\n"
              << "  CoM offset (body) " << modelParams_.comOffsetBody.transpose() << "\n"
              << "  inertia (body, about CoM)\n"
              << modelParams_.inertiaBody << "\n";
  }

  // Solver settings
  mpcSettings_ = ocs2::mpc::loadSettings(taskFile, "mpc", verbose);
  sqpSettings_ = ocs2::sqp::loadSettings(taskFile, "sqp", verbose);

  // Friction / normal force bounds
  ocs2::loadData::loadCppDataType(taskFile, "frictionConstraint.frictionCoefficient", frictionConfig_.frictionCoefficient);
  ocs2::loadData::loadCppDataType(taskFile, "frictionConstraint.fMin", frictionConfig_.fMin);
  ocs2::loadData::loadCppDataType(taskFile, "frictionConstraint.fMax", frictionConfig_.fMax);
  double barrierMu = 0.1, barrierDelta = 5.0;
  ocs2::loadData::loadCppDataType(taskFile, "frictionConstraint.barrierMu", barrierMu);
  ocs2::loadData::loadCppDataType(taskFile, "frictionConstraint.barrierDelta", barrierDelta);

  // Reference manager: start standing at the nominal state
  const ocs2::vector_t x0 = getNominalState();
  ocs2::TargetTrajectories initTargets({0.0}, {x0}, {getNominalInput(MODE_STANCE)});
  ocs2::ModeSchedule initModeSchedule({}, {MODE_STANCE});
  referenceManagerPtr_ = std::make_shared<SrbReferenceManager>(std::move(initTargets), std::move(initModeSchedule), FootholdPlan());

  // Optimal control problem
  problemPtr_ = std::make_unique<ocs2::OptimalControlProblem>();
  problemPtr_->dynamicsPtr =
      std::make_unique<SrbDynamics>(modelParams_, referenceManagerPtr_, modelFolder, recompileLibraries, modelVerbose);

  const ocs2::matrix_t Q = loadDiagonal(taskFile, "Q_diag", STATE_DIM);
  const ocs2::matrix_t Qf = loadDiagonal(taskFile, "Qf_diag", STATE_DIM);
  ocs2::vector_t Rleg(3);
  ocs2::loadData::loadEigenMatrix(taskFile, "R_leg_diag", Rleg);
  ocs2::vector_t Rdiag(INPUT_DIM);
  for (size_t i = 0; i < NUM_LEGS; i++) Rdiag.segment<3>(3 * i) = Rleg;
  const ocs2::matrix_t R = Rdiag.asDiagonal();
  if (verbose) {
    std::cerr << "[SrbMpcInterface] Q diag " << Q.diagonal().transpose() << "\n  Qf diag " << Qf.diagonal().transpose()
              << "\n  R leg diag " << Rleg.transpose() << "\n";
  }

  problemPtr_->costPtr->add("tracking", std::make_unique<SrbTrackingCost>(Q, R, referenceManagerPtr_, modelParams_.mass, modelParams_.gravity));
  problemPtr_->finalCostPtr->add("final", std::make_unique<SrbFinalCost>(Qf));

  for (size_t i = 0; i < NUM_LEGS; i++) {
    const std::string leg = std::to_string(i);
    problemPtr_->equalityConstraintPtr->add("zeroForce_" + leg, std::make_unique<ZeroForceConstraint>(referenceManagerPtr_, i));

    std::unique_ptr<ocs2::StateInputConstraint> friction(new FrictionPyramidConstraint(referenceManagerPtr_, i, frictionConfig_));
    std::unique_ptr<ocs2::PenaltyBase> penalty(new ocs2::RelaxedBarrierPenalty({barrierMu, barrierDelta}));
    problemPtr_->softConstraintPtr->add("friction_" + leg,
                                        std::make_unique<ocs2::StateInputSoftConstraint>(std::move(friction), std::move(penalty)));
  }

  initializerPtr_ = std::make_unique<SrbInitializer>(referenceManagerPtr_, modelParams_.mass, modelParams_.gravity);
}

std::unique_ptr<ocs2::SqpMpc> SrbMpcInterface::makeMpc() const {
  auto mpc = std::make_unique<ocs2::SqpMpc>(mpcSettings_, sqpSettings_, *problemPtr_, *initializerPtr_);
  mpc->getSolverPtr()->setReferenceManager(referenceManagerPtr_);
  return mpc;
}

ocs2::vector_t SrbMpcInterface::getNominalInput(size_t mode) const {
  return nominalInput(mode, modelParams_.mass, modelParams_.gravity);
}

ocs2::vector_t SrbMpcInterface::getNominalState() const {
  ocs2::vector_t x = ocs2::vector_t::Zero(STATE_DIM);
  x.segment<3>(IDX_POS) = Eigen::Vector3d(0.0, 0.0, modelParams_.nominalBaseHeight) + modelParams_.comOffsetBody;
  return x;
}

}  // namespace legged_mpc
