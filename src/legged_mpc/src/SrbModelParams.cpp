#include "legged_mpc/SrbModelParams.h"

#include <stdexcept>

#include <rbdyn/RigidBodyModel.hpp>
#include "legged_common/kinematics.hpp"

namespace legged_mpc {

SrbModelParams computeSrbModelParams(const std::string& urdfFile, double nominalBaseHeight) {
  SrbModelParams params;
  params.nominalBaseHeight = nominalBaseHeight;

  // Nominal joint angles from the project kinematics (same as the trajectory layer's initial stance)
  Robot<double> robot;
  Leg<double>* legs[4] = {&robot._RF, &robot._LF, &robot._RB, &robot._LB};
  for (int i = 0; i < 4; i++) {
    params.nominalJointPos.segment<3>(3 * i) = legs[i]->calcJointPos(legs[i]->footPosNormalStand);
  }

  RigidBodyModel<double> model(urdfFile, ReferenceFrame::GLOBAL);
  Eigen::VectorXd genCoord(19);
  genCoord << 1.0, 0.0, 0.0, 0.0,   // quaternion (w, x, y, z)
      0.0, 0.0, nominalBaseHeight,  // base position
      params.nominalJointPos;
  const Eigen::MatrixXd AG = model.getCentroidalMomentumMatrix(genCoord);

  params.mass = AG(3, 3);
  if (!(params.mass > 0.0)) throw std::runtime_error("[computeSrbModelParams] invalid mass from rbdyn");
  const Eigen::Matrix3d S = -AG.block<3, 3>(3, 0) / params.mass;  // [r]x
  params.comOffsetBody << S(2, 1), S(0, 2), S(1, 0);
  params.inertiaBody = AG.block<3, 3>(0, 0);
  params.inertiaBody = 0.5 * (params.inertiaBody + params.inertiaBody.transpose()).eval();
  return params;
}

}  // namespace legged_mpc
