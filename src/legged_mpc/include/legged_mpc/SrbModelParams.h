#pragma once

#include <string>
#include <Eigen/Dense>

namespace legged_mpc {

// Constant single rigid body parameters, computed once from rbdyn at the nominal standing pose
struct SrbModelParams {
  double mass = 0.0;                                    // total mass [kg]
  Eigen::Matrix3d inertiaBody = Eigen::Matrix3d::Zero(); // composite inertia about the CoM, body frame [kg m^2]
  Eigen::Vector3d comOffsetBody = Eigen::Vector3d::Zero(); // base frame origin -> CoM, body frame [m]
  double nominalBaseHeight = 0.3;                       // base frame height used for the nominal pose [m]
  double gravity = 9.81;                                // [m/s^2]
  Eigen::Matrix<double, 12, 1> nominalJointPos = Eigen::Matrix<double, 12, 1>::Zero(); // RF, LF, RH, LH
};

/**
 * Builds the nominal standing configuration (identity orientation, base at nominalBaseHeight, feet at the
 * kinematics "normal stand" positions) and reads mass, CoM offset and locked composite inertia from the
 * centroidal momentum matrix of rbdyn:
 *   A_G(3:6,3:6) = m I,  A_G(3:6,0:3) = -m [r]x,  A_G(0:3,0:3) = I_G (about the CoM, world = body axes here)
 */
SrbModelParams computeSrbModelParams(const std::string& urdfFile, double nominalBaseHeight);

}  // namespace legged_mpc
