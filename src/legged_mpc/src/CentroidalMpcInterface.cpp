#include "legged_mpc/CentroidalMpcInterface.h"

#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include <boost/filesystem.hpp>
#include <urdf/model.h>

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>
#include <ocs2_core/soft_constraint/StateInputSoftBoxConstraint.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>

#include "legged_mpc/CentroidalDynamics.h"
#include "legged_mpc/CentroidalFootConstraints.h"
#include "legged_mpc/CentroidalPreComputation.h"
#include "legged_mpc/FootKinematics.h"
#include "legged_mpc/TrackingCost.h"
#include "legged_mpc/WarmStartGuard.h"

namespace legged_mpc {

namespace {
// Order of the body weights in the task file (Q_diag, Qf_diag)
constexpr int NUM_BODY_WEIGHTS = 12;
constexpr int W_POS = 0, W_EULER = 3, W_VEL = 6, W_OMEGA = 9;

ocs2::vector_t loadDiagonal(const std::string& file, const std::string& name, size_t size) {
  ocs2::vector_t diag(size);
  ocs2::loadData::loadEigenMatrix(file, name, diag);
  return diag;
}

// Diagonal built by repeating the 3 elements of one leg for all legs
ocs2::vector_t loadLegDiagonal(const std::string& file, const std::string& name) {
  ocs2::vector_t leg(3);
  ocs2::loadData::loadEigenMatrix(file, name, leg);
  ocs2::vector_t diag(3 * NUM_LEGS);
  for (size_t i = 0; i < NUM_LEGS; i++) diag.segment<3>(3 * i) = leg;
  return diag;
}
}  // namespace

CentroidalMpcInterface::JointLimits loadJointLimits(const std::string& urdfFile) {
  urdf::Model model;
  if (!model.initFile(urdfFile)) throw std::runtime_error("[loadJointLimits] cannot parse " + urdfFile);
  const char* legs[NUM_LEGS] = {"RF", "LF", "RH", "LH"};
  const char* joints[3] = {"HAA", "HFE", "KFE"};
  CentroidalMpcInterface::JointLimits limits;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    for (int j = 0; j < 3; j++) {
      const std::string name = std::string(legs[i]) + "_" + joints[j];
      const auto joint = model.getJoint(name);
      if (!joint || !joint->limits) throw std::runtime_error("[loadJointLimits] no limits for joint " + name);
      limits.qMin(3 * i + j) = joint->limits->lower;
      limits.qMax(3 * i + j) = joint->limits->upper;
      limits.dqMax(3 * i + j) = joint->limits->velocity;
    }
  }
  return limits;
}

CentroidalMpcInterface::CentroidalMpcInterface(const std::string& taskFile, const std::string& urdfFile, bool verbose)
    : urdfFile_(urdfFile) {
  if (!boost::filesystem::exists(taskFile)) throw std::runtime_error("[CentroidalMpcInterface] task file not found: " + taskFile);
  if (!boost::filesystem::exists(urdfFile)) throw std::runtime_error("[CentroidalMpcInterface] URDF not found: " + urdfFile);

  // Model
  double nominalBaseHeight = 0.3;
  ocs2::loadData::loadCppDataType(taskFile, "model.nominalBaseHeight", nominalBaseHeight);
  ocs2::loadData::loadCppDataType(taskFile, "model.modelFolder", modelFolder_);
  // "~/" at the start is replaced by the home directory of the user, so the same file is valid on every computer
  if (modelFolder_.rfind("~/", 0) == 0) {
    const char* home = std::getenv("HOME");
    if (home == nullptr) throw std::runtime_error("[CentroidalMpcInterface] HOME is not set, give model.modelFolder without ~");
    modelFolder_ = std::string(home) + modelFolder_.substr(1);
  }
  ocs2::loadData::loadCppDataType(taskFile, "model.recompileLibraries", recompileLibraries_);
  ocs2::loadData::loadCppDataType(taskFile, "model.verbose", modelVerbose_);
  ocs2::loadData::loadCppDataType(taskFile, "model.footRadius", footRadius_);
  ocs2::loadData::loadCppDataType(taskFile, "swingHeight.clearance", swingClearance_);
  modelParams_ = computeModelParams(urdfFile, nominalBaseHeight);
  jointLimits_ = loadJointLimits(urdfFile);
  if (verbose) {
    std::cerr << "[CentroidalMpcInterface] mass " << modelParams_.mass << " kg\n"
              << "  CoM offset (body, nominal stance) " << modelParams_.comOffsetBody.transpose() << "\n"
              << "  inertia (body, about CoM, nominal stance)\n"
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

  // Nominal stance: the foot point (sphere center) is one foot radius above the ground
  for (size_t i = 0; i < NUM_LEGS; i++) {
    Leg<double> leg = makeLeg<double>(i);
    Eigen::Vector3d foot = leg.footPosNormalStand;  // relative to the hip
    foot.z() = -(modelParams_.nominalBaseHeight - footRadius_);
    nominalJointPos_.segment<3>(3 * i) = leg.calcJointPos(foot);
  }

  // Reference manager: starts standing at the nominal state
  referenceManagerPtr_ = std::make_shared<MpcReferenceManager>(
      ocs2::TargetTrajectories({0.0}, {getNominalState()}, {getNominalInput(MODE_STANCE)}), ocs2::ModeSchedule({}, {MODE_STANCE}),
      FootholdPlan());

  problemPtr_ = std::make_unique<ocs2::OptimalControlProblem>();

  problemPtr_->preComputationPtr.reset(new CentroidalPreComputation(urdfFile, modelFolder_, recompileLibraries_, modelVerbose_));
  problemPtr_->dynamicsPtr = std::make_unique<CentroidalDynamics>(urdfFile, modelParams_.gravity, footRadius_, referenceManagerPtr_,
                                                                  modelFolder_, recompileLibraries_, modelVerbose_);

  // Costs. Task file order [p, euler, v, omega] -> state order [v, k / m, p, euler]; k / m = (I_G / m) omega
  const ocs2::vector_t Qbody = loadDiagonal(taskFile, "Q_diag", NUM_BODY_WEIGHTS);
  const ocs2::vector_t Qfbody = loadDiagonal(taskFile, "Qf_diag", NUM_BODY_WEIGHTS);
  const Eigen::Vector3d inertiaOverMass = modelParams_.inertiaBody.diagonal() / modelParams_.mass;
  auto bodyWeights = [&](const ocs2::vector_t& w) {
    ocs2::vector_t out(12);
    out.segment<3>(IDX_C_VCOM) = w.segment<3>(W_VEL);
    out.segment<3>(IDX_C_ANG) = w.segment<3>(W_OMEGA).cwiseQuotient(inertiaOverMass.cwiseAbs2());
    out.segment<3>(IDX_C_POS) = w.segment<3>(W_POS);
    out.segment<3>(IDX_C_EULER) = w.segment<3>(W_EULER);
    return out;
  };
  ocs2::vector_t Q(CENTROIDAL_STATE_DIM), Qf(CENTROIDAL_STATE_DIM), R(CENTROIDAL_INPUT_DIM);
  Q << bodyWeights(Qbody), loadLegDiagonal(taskFile, "Q_joint_leg_diag");
  Qf << bodyWeights(Qfbody), loadLegDiagonal(taskFile, "Qf_joint_leg_diag");
  R << loadLegDiagonal(taskFile, "R_leg_diag"), loadLegDiagonal(taskFile, "R_joint_vel_leg_diag");
  problemPtr_->costPtr->add("tracking", std::make_unique<TrackingCost>(Q.asDiagonal(), R.asDiagonal(), referenceManagerPtr_,
                                                                          modelParams_.mass, modelParams_.gravity));
  problemPtr_->finalCostPtr->add("final", std::make_unique<FinalCost>(Qf.asDiagonal()));

  // Constraints (equations 7-8): stance 3 (foot velocity), swing 3 (force) + 1 (height), friction pyramid (soft)
  double swingHeightGain = 10.0;
  ocs2::loadData::loadCppDataType(taskFile, "swingHeight.positionGain", swingHeightGain);
  addForceConstraints();
  for (size_t i = 0; i < NUM_LEGS; i++) {
    const std::string leg = std::to_string(i);
    problemPtr_->equalityConstraintPtr->add("stanceFoot_" + leg, std::make_unique<CentroidalStanceFootConstraint>(referenceManagerPtr_, i));
    problemPtr_->equalityConstraintPtr->add("swingHeight_" + leg,
                                            std::make_unique<CentroidalSwingHeightConstraint>(referenceManagerPtr_, i, swingHeightGain));
  }
  // Swing foot motion in the terrain plane as the trajectory layer plans it (optional): foothold from FootEndPos
  bool swingPlaneEnabled = false;
  double swingPlaneGain = 10.0;
  try {  // a task file without the section leaves the motion in the plane (and so the foothold) to the MPC
    ocs2::loadData::loadCppDataType(taskFile, "swingPlane.enabled", swingPlaneEnabled);
    ocs2::loadData::loadCppDataType(taskFile, "swingPlane.positionGain", swingPlaneGain);
  } catch (const std::exception&) {
    swingPlaneEnabled = false;
  }
  if (swingPlaneEnabled) {
    for (size_t i = 0; i < NUM_LEGS; i++) {
      problemPtr_->equalityConstraintPtr->add("swingPlane_" + std::to_string(i),
                                              std::make_unique<CentroidalSwingPlaneConstraint>(referenceManagerPtr_, i, swingPlaneGain));
    }
  }
  addJointLimits(taskFile);

  // Swing shape (optional): horizontal foot motion as the trajectory layer's swing polynomial, foothold left free
  double swingShapeWeight = 0.0, swingShapeEndRatio = 20.0;
  try {  // a task file without the section keeps the cost off
    ocs2::loadData::loadCppDataType(taskFile, "swingShape.weight", swingShapeWeight);
    ocs2::loadData::loadCppDataType(taskFile, "swingShape.endWeightRatio", swingShapeEndRatio);
  } catch (const std::exception&) {
    swingShapeWeight = 0.0;
  }
  if (swingShapeWeight > 0.0) {
    for (size_t i = 0; i < NUM_LEGS; i++) {
      problemPtr_->costPtr->add("swingShape_" + std::to_string(i), std::make_unique<CentroidalSwingShapeCost>(
                                                                         referenceManagerPtr_, i, swingShapeWeight, swingShapeEndRatio));
    }
  }

  // Swing tracking (optional): the swing foot is pulled to the trajectory layer's swing in the terrain plane by a weak
  // cost, the MPC may leave it (the cost version of the swing plane constraint)
  double swingTrackPos = 0.0, swingTrackVel = 0.0;
  try {  // a task file without the section keeps the cost off
    ocs2::loadData::loadCppDataType(taskFile, "swingTracking.positionWeight", swingTrackPos);
    ocs2::loadData::loadCppDataType(taskFile, "swingTracking.velocityWeight", swingTrackVel);
  } catch (const std::exception&) {
    swingTrackPos = swingTrackVel = 0.0;
  }
  if (swingTrackPos > 0.0 || swingTrackVel > 0.0) {
    for (size_t i = 0; i < NUM_LEGS; i++) {
      problemPtr_->costPtr->add("swingTracking_" + std::to_string(i), std::make_unique<CentroidalSwingTrackingCost>(
                                                                            referenceManagerPtr_, i, swingTrackPos, swingTrackVel));
    }
  }

  // Foothold tracking (optional): footholds near the ones of the trajectory layer's FootEndPos, the MPC may leave them
  double footholdWeight = 0.0;
  try {  // a task file without the section keeps the cost off
    ocs2::loadData::loadCppDataType(taskFile, "footholdTracking.weight", footholdWeight);
  } catch (const std::exception&) {
    footholdWeight = 0.0;
  }
  if (footholdWeight > 0.0) {
    for (size_t i = 0; i < NUM_LEGS; i++) {
      problemPtr_->costPtr->add("foothold_" + std::to_string(i),
                                std::make_unique<CentroidalFootholdCost>(referenceManagerPtr_, i, footholdWeight));
    }
  }

  initializerPtr_ = std::make_unique<NominalInitializer>(referenceManagerPtr_, modelParams_.mass, modelParams_.gravity, CENTROIDAL_INPUT_DIM);

  if (verbose) {
    std::cerr << "[CentroidalMpcInterface] Q diag " << Q.transpose() << "\n  Qf diag " << Qf.transpose() << "\n  R diag " << R.transpose()
              << "\n  I_G / m (nominal) " << inertiaOverMass.transpose() << "\n  nominal joints (RF) "
              << nominalJointPos_.head<3>().transpose() << ", swing height gain " << swingHeightGain << ", swing shape weight "
              << swingShapeWeight << " (end ratio " << swingShapeEndRatio << "), foothold weight " << footholdWeight << ", swing plane constraint "
              << (swingPlaneEnabled ? "on" : "off") << ", swing tracking weights " << swingTrackPos << " / " << swingTrackVel
              << "\n  joint limits (RF) q min "
              << jointLimits_.qMin.head<3>().transpose() << ", q max " << jointLimits_.qMax.head<3>().transpose() << ", dq max "
              << jointLimits_.dqMax.head<3>().transpose() << "\n";
  }
}

void CentroidalMpcInterface::addForceConstraints() {
  for (size_t i = 0; i < NUM_LEGS; i++) {
    const std::string leg = std::to_string(i);
    problemPtr_->equalityConstraintPtr->add("zeroForce_" + leg, std::make_unique<ZeroForceConstraint>(referenceManagerPtr_, i));

    std::unique_ptr<ocs2::StateInputConstraint> friction(new FrictionPyramidConstraint(referenceManagerPtr_, i, frictionConfig_));
    std::unique_ptr<ocs2::PenaltyBase> penalty(new ocs2::RelaxedBarrierPenalty({barrierMu_, barrierDelta_}));
    problemPtr_->softConstraintPtr->add("friction_" + leg,
                                        std::make_unique<ocs2::StateInputSoftConstraint>(std::move(friction), std::move(penalty)));
  }
}

std::unique_ptr<ocs2::SqpMpc> CentroidalMpcInterface::makeMpc() const {
  auto mpc = std::make_unique<ocs2::SqpMpc>(mpcSettings_, sqpSettings_, *problemPtr_, *initializerPtr_);
  mpc->getSolverPtr()->setReferenceManager(referenceManagerPtr_);
  mpc->getSolverPtr()->addSynchronizedModule(std::make_shared<WarmStartGuard>(*mpc->getSolverPtr()));
  return mpc;
}

void CentroidalMpcInterface::addJointLimits(const std::string& taskFile) {
  double positionMargin = 0.1, velocityMargin = 0.0;
  ocs2::RelaxedBarrierPenalty::Config positionPenalty(0.1, 0.05), velocityPenalty(0.1, 0.5);
  ocs2::loadData::loadCppDataType(taskFile, "jointLimits.positionMargin", positionMargin);
  ocs2::loadData::loadCppDataType(taskFile, "jointLimits.velocityMargin", velocityMargin);
  ocs2::loadData::loadCppDataType(taskFile, "jointLimits.positionBarrierMu", positionPenalty.mu);
  ocs2::loadData::loadCppDataType(taskFile, "jointLimits.positionBarrierDelta", positionPenalty.delta);
  ocs2::loadData::loadCppDataType(taskFile, "jointLimits.velocityBarrierMu", velocityPenalty.mu);
  ocs2::loadData::loadCppDataType(taskFile, "jointLimits.velocityBarrierDelta", velocityPenalty.delta);

  using Box = ocs2::StateInputSoftBoxConstraint::BoxConstraint;
  std::vector<Box> position(3 * NUM_LEGS), velocity(3 * NUM_LEGS);
  for (size_t j = 0; j < 3 * NUM_LEGS; j++) {
    position[j].index = IDX_C_Q + j;
    position[j].lowerBound = jointLimits_.qMin(j) + positionMargin;
    position[j].upperBound = jointLimits_.qMax(j) - positionMargin;
    position[j].penaltyPtr = std::make_unique<ocs2::RelaxedBarrierPenalty>(positionPenalty);
    velocity[j].index = IDX_C_DQ + j;
    velocity[j].lowerBound = -(jointLimits_.dqMax(j) - velocityMargin);
    velocity[j].upperBound = jointLimits_.dqMax(j) - velocityMargin;
    velocity[j].penaltyPtr = std::make_unique<ocs2::RelaxedBarrierPenalty>(velocityPenalty);
  }
  auto limits = std::make_unique<ocs2::StateInputSoftBoxConstraint>(std::move(position), std::move(velocity));
  limits->initializeOffset(0.0, getNominalState(), getNominalInput(MODE_STANCE));
  problemPtr_->softConstraintPtr->add("jointLimits", std::move(limits));
}

ocs2::vector_t CentroidalMpcInterface::getNominalInput(size_t mode) const {
  return nominalInput(mode, modelParams_.mass, modelParams_.gravity, CENTROIDAL_INPUT_DIM);
}

ocs2::vector_t CentroidalMpcInterface::getNominalState() const {
  ocs2::vector_t x = ocs2::vector_t::Zero(CENTROIDAL_STATE_DIM);
  x(IDX_C_POS + 2) = modelParams_.nominalBaseHeight;
  x.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_Q) = nominalJointPos_;
  return x;
}

}  // namespace legged_mpc
