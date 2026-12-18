#pragma once

#include <string>

#include "legged_mpc/CentroidalDefinitions.h"
#include "legged_mpc/SrbMpcInterface.h"

namespace legged_mpc {

/**
 * Optimal control problem of the centroidal model (Liu, Xiao, Li 2024): 24 states, 24 inputs (CentroidalDefinitions.h),
 * dynamics from equations 3-5, constraints from equations 7-8. The footholds are not given but follow from the leg
 * kinematics. The force constraints, settings and solver creation come from SrbMpcInterface.
 * References: mode schedule, swing heights (FootholdPlan::swings), 24 dimensional target trajectories.
 *
 * Weights of the task file are given for [base position, Euler angles, CoM velocity, angular velocity] as in the
 * single rigid body model; the angular velocity weights are converted to k / m with the nominal composite inertia.
 */
class CentroidalMpcInterface final : public SrbMpcInterface {
 public:
  using legs_vector_t = Eigen::Matrix<double, 3 * NUM_LEGS, 1>;

  struct JointLimits {
    legs_vector_t qMin, qMax;  // URDF limits [rad]
    legs_vector_t dqMax;       // URDF limits [rad/s]
  };

  CentroidalMpcInterface(const std::string& taskFile, const std::string& urdfFile, bool verbose = true);
  ~CentroidalMpcInterface() override = default;

  /** Nominal input of a mode: shared weight, zero joint velocities (24). */
  ocs2::vector_t getNominalInput(size_t mode) const override;

  /** Nominal state: at rest, base frame origin at the nominal base height, level, nominal stance joints (24). */
  ocs2::vector_t getNominalState() const override;

  /** Joint angles with the feet on the ground below the hips at the nominal base height. */
  const legs_vector_t& nominalJointPos() const { return nominalJointPos_; }
  const JointLimits& jointLimits() const { return jointLimits_; }
  double footRadius() const { return footRadius_; }
  const std::string& urdfFile() const { return urdfFile_; }

 private:
  void addJointLimits(const std::string& taskFile);

  std::string urdfFile_;
  double footRadius_ = 0.02;
  legs_vector_t nominalJointPos_;
  JointLimits jointLimits_;
};

/** Reads the joint position and velocity limits (order RF, LF, RH, LH; HAA, HFE, KFE). */
CentroidalMpcInterface::JointLimits loadJointLimits(const std::string& urdfFile);

}  // namespace legged_mpc
