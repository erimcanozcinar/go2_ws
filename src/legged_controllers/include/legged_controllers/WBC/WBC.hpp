#ifndef WHOLE_BODY_CONTROLLER_HPP
#define WHOLE_BODY_CONTROLLER_HPP

#include <ros/ros.h>
#include <string>
#include <vector>
#include <cstdio>

#include "Eigen/Dense"
#include "legged_common/DataTypes.hpp"
#include "legged_common/kinematics.hpp"
#include "rbdyn/RigidBodyModel.hpp"

#include "legged_controllers/WBC/QP/HierarchicalQP.hpp"
#include "legged_controllers/WBC/QP/WeightedQP.hpp"
#include "legged_controllers/WBC/TaskSet/DynamicsTask.hpp"
#include "legged_controllers/WBC/TaskSet/ContactTask.hpp"
#include "legged_controllers/WBC/TaskSet/JointTorqueTask.hpp"
#include "legged_controllers/WBC/TaskSet/FrictionConeTask.hpp"
#include "legged_controllers/WBC/TaskSet/BaseAccelTask.hpp"
#include "legged_controllers/WBC/TaskSet/BasePosTask.hpp"
#include "legged_controllers/WBC/TaskSet/BaseOriTask.hpp"
#include "legged_controllers/WBC/TaskSet/FootSwingTask.hpp"
#include "legged_controllers/WBC/TaskSet/ContactForceTask.hpp"

class WBC {
    public:
    WBC(Robot* _model, RigidBodyModel<double>* _rigidBodyModel, DesiredStates* _desiredStates, EstimatorData* _estData, RobotStates* _lowStates);
    ~WBC();
    void run(const Eigen::VectorXd& genCoord, const Eigen::VectorXd& genVel);
    std::vector<Eigen::Vector3d> getJointTorques() { return tauJoint; }
    std::vector<Eigen::Vector3d> getJointVelDes() { return dqDes; }

    private:
    void setReferenceStates();
    void reportSlacks();

    Robot* model;
    RigidBodyModel<double>* rbModel;
    DesiredStates* desStates;
    EstimatorData* estData;
    RobotStates* lowStates;
    ContactModel* _contacts;

    HierarchicalQP* hqp;
    WeightedQP* wqp;

    DynamicsTask* _dynamicsTask;
    Task* _contactTask;
    Task* _jointTorqueTask;
    Task* _frictionConeTask;
    Task* _baseAccelTask;
    Task* _basePosTask;
    Task* _baseOriTask;
    Task* _footSwingTask;
    Task* _contactForceTask;
    std::vector<Task*> _tasks;

    Eigen::VectorXd xRef, dxRef, ddxRef;
    Eigen::VectorXd tauQP, duQP;
    std::vector<Eigen::Vector3d> tauJoint, dqDes, ddqDes;

    double slackWarnTol = 1e-3;     // bu değerin üstündeki slack normu loglanır
};

#endif