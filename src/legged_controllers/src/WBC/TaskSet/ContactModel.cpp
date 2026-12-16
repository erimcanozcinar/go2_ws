#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"
#include "legged_common/matTools.hpp"

ContactModel::ContactModel(Robot<double>* _model, RobotStates* _lowStates, EstimatorData* _estData)
    : lowStates(_lowStates), est(_estData), legs{&_model->_RF, &_model->_LF, &_model->_RB, &_model->_LB} {
    for(int i = 0; i < nLeg; i++) {
        JcLeg[i] = Eigen::MatrixXd::Zero(3, nu);
        dJcLeg[i] = Eigen::MatrixXd::Zero(3, nu);
    }
    stance.reserve(nLeg);
    Jc.resize(0, nu);
    dJc.resize(0, nu);
}

void ContactModel::update(const std::array<int, 4>& contactStates) {

    stance.clear();
    for(int i = 0; i < nLeg; i++) {
        const Eigen::Matrix3d Jleg = legs[i]->calcLegJac(lowStates->qJoint[i]);
        const Eigen::Matrix3d dJleg = legs[i]->calcLegJacDot(lowStates->qJoint[i], lowStates->dqJoint[i]);

        JcLeg[i].setZero();
        JcLeg[i].block<3,3>(0, 0) = -vec2SkewSym<double>(est->rBody2World*est->pFootBody[i]);
        JcLeg[i].block<3,3>(0, 3) = Eigen::Matrix3d::Identity();
        JcLeg[i].block<3,3>(0, 6 + 3*i) = est->rBody2World*Jleg;

        dJcLeg[i].block<3,3>(0, 0) = -vec2SkewSym<double>(est->omegaWorld.cross(est->rBody2World*est->pFootBody[i]) + est->rBody2World*est->vFootBody[i]);
        dJcLeg[i].block<3,3>(0, 3) = Eigen::Matrix3d::Zero();
        dJcLeg[i].block<3,3>(0, 6 + 3*i) = est->rBody2World*dJleg + est->drBody2World*Jleg;

        contact[i] = (contactStates[i] > 0);
        if(contact[i]) stance.push_back(i);
    }

    const int nc = static_cast<int>(stance.size());
    Jc.resize(3*nc, nu);
    dJc.resize(3*nc, nu);
    for(int k = 0; k < nc; k++) {
        Jc.middleRows<3>(3*k) = JcLeg[stance[k]];
        dJc.middleRows<3>(3*k) = dJcLeg[stance[k]];
    }
}
