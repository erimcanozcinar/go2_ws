#ifndef OPERATIONAL_SPACE_CONTROL_HPP
#define OPERATIONAL_SPACE_CONTROL_HPP

#include <iostream>
#include <vector>
#include "Eigen/Dense"
#include "legged_common/DataTypes.hpp"
#include "legged_common/kinematics.hpp"
#include "rbdyn/RigidBodyModel.hpp"

class OperationalSpaceControl {
public:
    OperationalSpaceControl(Robot* _model, RigidBodyModel* _rbModel, RobotStates* _lowStates, EstimatorData* _estData);
    ~OperationalSpaceControl();
    void run();
    void setDesiredStates(DesiredStates* _desStates);
    std::vector<Eigen::Vector3d> getJointTorques() {return tauJoints;}
private:
    Robot* model;
    RigidBodyModel* rbModel;
    RobotStates* lowStates;
    EstimatorData* estData;
    
    Eigen::Vector3d aFoot_des[4];

    Eigen::VectorXd genCoord, genVel;
    Eigen::MatrixXd M;
    Eigen::VectorXd C, G;
    Eigen::Matrix3d M_leg[4], Lambda_leg[4], J_leg[4], dJ_leg[4];

    Eigen::Vector3d tauFF[4];
    std::vector<Eigen::Vector3d> tauJoints;
    
};

#endif