#include "legged_mpc/SrbMpcInterface.h"

#include <iostream>
#include <stdexcept>

#include <boost/filesystem.hpp>

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>

#include "legged_mpc/SrbCost.h"
#include "legged_mpc/SrbDynamics.h"
#include "legged_mpc/WarmStartGuard.h"

namespace legged_mpc {

ocs2::matrix_t SrbMpcInterface::loadDiagonal(const std::string& file, const std::string& name, size_t size) {
  ocs2::vector_t diag(size);
  ocs2::loadData::loadEigenMatrix(file, name, diag);
  return diag.asDiagonal();
}

ocs2::vector_t SrbMpcInterface::loadLegDiagonal(const std::string& file, const std::string& name) {
  ocs2::vector_t leg(3);
  ocs2::loadData::loadEigenMatrix(file, name, leg);
  ocs2::vector_t diag(3 * NUM_LEGS);
  for (size_t i = 0; i < NUM_LEGS; i++) diag.segment<3>(3 * i) = leg;
  return diag;
}

SrbMpcInterface::SrbMpcInterface(CommonOnly, const std::string& taskFile, const std::string& urdfFile, bool verbose) {
  if (!boost::filesystem::exists(taskFile)) throw std::runtime_error("[SrbMpcInterface] task file not found: " + taskFile);
  if (!boost::filesystem::exists(urdfFile)) throw std::runtime_error("[SrbMpcInterface] URDF not found: " + urdfFile);

  // Model
  double nominalBaseHeight = 0.3;
  ocs2::loadData::loadCppDataType(taskFile, "model.nominalBaseHeight", nominalBaseHeight);
  ocs2::loadData::loadCppDataType(taskFile, "model.modelFolder", modelFolder_);
  ocs2::loadData::loadCppDataType(taskFile, "model.recompileLibraries", recompileLibraries_);
  ocs2::loadData::loadCppDataType(taskFile, "model.verbose", modelVerbose_);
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
  ocs2::loadData::loadCppDataType(taskFile, "frictionConstraint.barrierMu", barrierMu_);
  ocs2::loadData::loadCppDataType(taskFile, "frictionConstraint.barrierDelta", barrierDelta_);

  problemPtr_ = std::make_unique<ocs2::OptimalControlProblem>();
}

void SrbMpcInterface::createReferenceManager() {
  ocs2::TargetTrajectories initTargets({0.0}, {getNominalState()}, {getNominalInput(MODE_STANCE)});
  ocs2::ModeSchedule initModeSchedule({}, {MODE_STANCE});
  referenceManagerPtr_ = std::make_shared<SrbReferenceManager>(std::move(initTargets), std::move(initModeSchedule), FootholdPlan());
}

void SrbMpcInterface::addForceConstraints() {
  for (size_t i = 0; i < NUM_LEGS; i++) {
    const std::string leg = std::to_string(i);
    problemPtr_->equalityConstraintPtr->add("zeroForce_" + leg, std::make_unique<ZeroForceConstraint>(referenceManagerPtr_, i));

    std::unique_ptr<ocs2::StateInputConstraint> friction(new FrictionPyramidConstraint(referenceManagerPtr_, i, frictionConfig_));
    std::unique_ptr<ocs2::PenaltyBase> penalty(new ocs2::RelaxedBarrierPenalty({barrierMu_, barrierDelta_}));
    problemPtr_->softConstraintPtr->add("friction_" + leg,
                                        std::make_unique<ocs2::StateInputSoftConstraint>(std::move(friction), std::move(penalty)));
  }
}

SrbMpcInterface::SrbMpcInterface(const std::string& taskFile, const std::string& urdfFile, bool verbose)
    : SrbMpcInterface(CommonOnly(), taskFile, urdfFile, verbose) {
  createReferenceManager();

  // Optimal control problem
  problemPtr_->dynamicsPtr =
      std::make_unique<SrbDynamics>(modelParams_, referenceManagerPtr_, modelFolder_, recompileLibraries_, modelVerbose_);

  const ocs2::matrix_t Q = loadDiagonal(taskFile, "Q_diag", STATE_DIM);
  const ocs2::matrix_t Qf = loadDiagonal(taskFile, "Qf_diag", STATE_DIM);
  const ocs2::matrix_t R = loadLegDiagonal(taskFile, "R_leg_diag").asDiagonal();
  if (verbose) {
    std::cerr << "[SrbMpcInterface] Q diag " << Q.diagonal().transpose() << "\n  Qf diag " << Qf.diagonal().transpose()
              << "\n  R leg diag " << R.diagonal().head<3>().transpose() << "\n";
  }

  problemPtr_->costPtr->add("tracking", std::make_unique<SrbTrackingCost>(Q, R, referenceManagerPtr_, modelParams_.mass, modelParams_.gravity));
  problemPtr_->finalCostPtr->add("final", std::make_unique<SrbFinalCost>(Qf));
  addForceConstraints();

  initializerPtr_ = std::make_unique<SrbInitializer>(referenceManagerPtr_, modelParams_.mass, modelParams_.gravity);
}

std::unique_ptr<ocs2::SqpMpc> SrbMpcInterface::makeMpc() const {
  auto mpc = std::make_unique<ocs2::SqpMpc>(mpcSettings_, sqpSettings_, *problemPtr_, *initializerPtr_);
  mpc->getSolverPtr()->setReferenceManager(referenceManagerPtr_);
  mpc->getSolverPtr()->addSynchronizedModule(std::make_shared<WarmStartGuard>(*mpc->getSolverPtr()));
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
