#pragma once

#include <memory>
#include <string>

#include <ocs2_core/initialization/Initializer.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_oc/oc_problem/OptimalControlProblem.h>
#include <ocs2_sqp/SqpMpc.h>
#include <ocs2_sqp/SqpSettings.h>

#include "legged_mpc/CentroidalDefinitions.h"
#include "legged_mpc/ForceConstraints.h"
#include "legged_mpc/ModelParams.h"
#include "legged_mpc/MpcReferenceManager.h"

namespace legged_mpc {

/**
 * Optimal control problem of the centroidal model (Liu, Xiao, Li 2024), built from a task file (all weights and solver
 * settings there) and the URDF (mass, inertia via rbdyn; joint limits): 24 states, 24 inputs (CentroidalDefinitions.h),
 * dynamics from equations 3-5, constraints from equations 7-8. The footholds are not given but follow from the leg
 * kinematics.
 * References: mode schedule, swing heights (FootholdPlan::swings), 24 dimensional target trajectories.
 *
 * Body weights of the task file are given for [base position, Euler angles, CoM velocity, angular velocity]; the
 * angular velocity weights are converted to k / m with the nominal composite inertia.
 */
class CentroidalMpcInterface {
 public:
  using legs_vector_t = Eigen::Matrix<double, 3 * NUM_LEGS, 1>;

  struct JointLimits {
    legs_vector_t qMin, qMax;  // URDF limits [rad]
    legs_vector_t dqMax;       // URDF limits [rad/s]
  };

  CentroidalMpcInterface(const std::string& taskFile, const std::string& urdfFile, bool verbose = true);

  const ModelParams& getModelParams() const { return modelParams_; }
  const ocs2::OptimalControlProblem& getOptimalControlProblem() const { return *problemPtr_; }
  const ocs2::Initializer& getInitializer() const { return *initializerPtr_; }
  std::shared_ptr<MpcReferenceManager> getReferenceManagerPtr() const { return referenceManagerPtr_; }
  const ocs2::mpc::Settings& mpcSettings() const { return mpcSettings_; }
  const ocs2::sqp::Settings& sqpSettings() const { return sqpSettings_; }
  const FrictionPyramidConstraint::Config& frictionConfig() const { return frictionConfig_; }
  double swingClearance() const { return swingClearance_; }  // for buildSwingHeights()

  /** New SQP-MPC on this problem, connected to the shared reference manager. */
  std::unique_ptr<ocs2::SqpMpc> makeMpc() const;

  /** Nominal input of a mode: stance legs share the weight, zero joint velocities (24). */
  ocs2::vector_t getNominalInput(size_t mode) const;

  /** Nominal state: at rest, base frame origin at the nominal base height, level, nominal stance joints (24). */
  ocs2::vector_t getNominalState() const;

  /** Joint angles with the feet on the ground below the hips at the nominal base height. */
  const legs_vector_t& nominalJointPos() const { return nominalJointPos_; }
  const JointLimits& jointLimits() const { return jointLimits_; }
  double footRadius() const { return footRadius_; }
  const std::string& urdfFile() const { return urdfFile_; }

 private:
  /** Zero force of swing legs (equality) and friction pyramid of stance legs (soft constraint). */
  void addForceConstraints();
  void addJointLimits(const std::string& taskFile);

  ModelParams modelParams_;
  ocs2::mpc::Settings mpcSettings_;
  ocs2::sqp::Settings sqpSettings_;
  FrictionPyramidConstraint::Config frictionConfig_;
  double swingClearance_ = 0.06;
  double barrierMu_ = 0.1, barrierDelta_ = 5.0;  // friction penalty

  std::string modelFolder_ = "~/.cache/legged_mpc/auto_generated_centroidal";  // CppAD code generation, "~/" = home directory
  bool recompileLibraries_ = true;
  bool modelVerbose_ = false;

  std::string urdfFile_;
  double footRadius_ = 0.02;
  legs_vector_t nominalJointPos_;
  JointLimits jointLimits_;

  std::shared_ptr<MpcReferenceManager> referenceManagerPtr_;
  std::unique_ptr<ocs2::OptimalControlProblem> problemPtr_;
  std::unique_ptr<ocs2::Initializer> initializerPtr_;
};

/** Reads the joint position and velocity limits (order RF, LF, RH, LH; HAA, HFE, KFE). */
CentroidalMpcInterface::JointLimits loadJointLimits(const std::string& urdfFile);

}  // namespace legged_mpc
