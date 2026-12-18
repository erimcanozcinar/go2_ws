#include "legged_mpc/CentroidalMpcInterface.h"

#include <iostream>
#include <stdexcept>

#include <urdf/model.h>

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>
#include <ocs2_core/soft_constraint/StateInputSoftBoxConstraint.h>

#include "legged_mpc/CentroidalDynamics.h"
#include "legged_mpc/CentroidalFootConstraints.h"
#include "legged_mpc/CentroidalPreComputation.h"
#include "legged_mpc/FootKinematics.h"
#include "legged_mpc/SrbCost.h"

namespace legged_mpc {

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
    : SrbMpcInterface(CommonOnly(), taskFile, urdfFile, verbose), urdfFile_(urdfFile) {
  ocs2::loadData::loadCppDataType(taskFile, "model.footRadius", footRadius_);
  ocs2::loadData::loadCppDataType(taskFile, "swingHeight.clearance", swingClearance_);
  jointLimits_ = loadJointLimits(urdfFile);

  // Nominal stance: the foot point (sphere center) is one foot radius above the ground
  for (size_t i = 0; i < NUM_LEGS; i++) {
    Leg<double> leg = makeLeg<double>(i);
    Eigen::Vector3d foot = leg.footPosNormalStand;  // relative to the hip
    foot.z() = -(modelParams_.nominalBaseHeight - footRadius_);
    nominalJointPos_.segment<3>(3 * i) = leg.calcJointPos(foot);
  }

  createReferenceManager();

  problemPtr_->preComputationPtr.reset(new CentroidalPreComputation(urdfFile, modelFolder_, recompileLibraries_, modelVerbose_));
  problemPtr_->dynamicsPtr = std::make_unique<CentroidalDynamics>(urdfFile, modelParams_.gravity, footRadius_, referenceManagerPtr_,
                                                                  modelFolder_, recompileLibraries_, modelVerbose_);

  // Costs. Task file order [p, euler, v, omega] -> state order [v, k / m, p, euler]; k / m = (I_G / m) omega
  const ocs2::vector_t Qbody = loadDiagonal(taskFile, "Q_diag", STATE_DIM).diagonal();
  const ocs2::vector_t Qfbody = loadDiagonal(taskFile, "Qf_diag", STATE_DIM).diagonal();
  const Eigen::Vector3d inertiaOverMass = modelParams_.inertiaBody.diagonal() / modelParams_.mass;
  auto bodyWeights = [&](const ocs2::vector_t& w) {
    ocs2::vector_t out(12);
    out.segment<3>(IDX_C_VCOM) = w.segment<3>(IDX_VEL);
    out.segment<3>(IDX_C_ANG) = w.segment<3>(IDX_OMEGA).cwiseQuotient(inertiaOverMass.cwiseAbs2());
    out.segment<3>(IDX_C_POS) = w.segment<3>(IDX_POS);
    out.segment<3>(IDX_C_EULER) = w.segment<3>(IDX_EULER);
    return out;
  };
  ocs2::vector_t Q(CENTROIDAL_STATE_DIM), Qf(CENTROIDAL_STATE_DIM), R(CENTROIDAL_INPUT_DIM);
  Q << bodyWeights(Qbody), loadLegDiagonal(taskFile, "Q_joint_leg_diag");
  Qf << bodyWeights(Qfbody), loadLegDiagonal(taskFile, "Qf_joint_leg_diag");
  R << loadLegDiagonal(taskFile, "R_leg_diag"), loadLegDiagonal(taskFile, "R_joint_vel_leg_diag");
  problemPtr_->costPtr->add("tracking", std::make_unique<SrbTrackingCost>(Q.asDiagonal(), R.asDiagonal(), referenceManagerPtr_,
                                                                          modelParams_.mass, modelParams_.gravity));
  problemPtr_->finalCostPtr->add("final", std::make_unique<SrbFinalCost>(Qf.asDiagonal()));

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

  initializerPtr_ = std::make_unique<SrbInitializer>(referenceManagerPtr_, modelParams_.mass, modelParams_.gravity, CENTROIDAL_INPUT_DIM);

  if (verbose) {
    std::cerr << "[CentroidalMpcInterface] Q diag " << Q.transpose() << "\n  Qf diag " << Qf.transpose() << "\n  R diag " << R.transpose()
              << "\n  I_G / m (nominal) " << inertiaOverMass.transpose() << "\n  nominal joints (RF) "
              << nominalJointPos_.head<3>().transpose() << ", swing height gain " << swingHeightGain << ", swing shape weight "
              << swingShapeWeight << " (end ratio " << swingShapeEndRatio << ")" << "\n  joint limits (RF) q min "
              << jointLimits_.qMin.head<3>().transpose() << ", q max " << jointLimits_.qMax.head<3>().transpose() << ", dq max "
              << jointLimits_.dqMax.head<3>().transpose() << "\n";
  }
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
