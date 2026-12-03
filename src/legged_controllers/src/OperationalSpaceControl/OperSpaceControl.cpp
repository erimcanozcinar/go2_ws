#include "legged_controllers/OperationalSpaceControl/OperSpaceControl.hpp"

OperationalSpaceControl::OperationalSpaceControl(Robot* _model, RigidBodyModel* _rbModel, RobotStates* _lowStates, EstimatorData* _estData) 
: model(_model), rbModel(_rbModel), lowStates(_lowStates), estData(_estData) {
    M = Eigen::MatrixXd::Zero(18, 18);
    C = Eigen::VectorXd::Zero(18);
    G = Eigen::VectorXd::Zero(18);
    genCoord = Eigen::VectorXd::Zero(18);
    genVel = Eigen::VectorXd::Zero(18);

    for (int i = 0; i < 4; i++) {
        M_leg[i] = Eigen::Matrix3d::Zero();
        Lambda_leg[i] = Eigen::Matrix3d::Zero();
        J_leg[i] = Eigen::Matrix3d::Zero();
        dJ_leg[i] = Eigen::Matrix3d::Zero();
        tauFF[i] = Eigen::Vector3d::Zero();
        tauJoints.push_back(Eigen::Vector3d::Zero());
    }
}

void OperationalSpaceControl::run() {
    genCoord << estData->orientation, estData->pos, lowStates->qJoint[0], lowStates->qJoint[1], lowStates->qJoint[2], lowStates->qJoint[3];
    genVel << estData->omegaBody, estData->vBody, lowStates->dqJoint[0], lowStates->dqJoint[1], lowStates->dqJoint[2], lowStates->dqJoint[3];

    M = rbModel->getMassMatrix(genCoord);
    C = rbModel->getCoriolisForces(genCoord, genVel).tail(12);
    G = rbModel->getGravityForces(genCoord).tail(12);

    J_leg[0] = model->_RF.calcLegJac(lowStates->qJoint[0]);
    J_leg[1] = model->_LF.calcLegJac(lowStates->qJoint[1]);
    J_leg[2] = model->_RB.calcLegJac(lowStates->qJoint[2]);
    J_leg[3] = model->_LB.calcLegJac(lowStates->qJoint[3]);

    dJ_leg[0] = model->_RF.calcLegJacDot(lowStates->qJoint[0], lowStates->dqJoint[0]);
    dJ_leg[1] = model->_LF.calcLegJacDot(lowStates->qJoint[1], lowStates->dqJoint[1]);
    dJ_leg[2] = model->_RB.calcLegJacDot(lowStates->qJoint[2], lowStates->dqJoint[2]);
    dJ_leg[3] = model->_LB.calcLegJacDot(lowStates->qJoint[3], lowStates->dqJoint[3]);

    for (int i = 0; i < 4; i++) {
        M_leg[i] = M.block(6+3*i, 6+3*i, 3, 3);
        Lambda_leg[i] = (J_leg[i]*M_leg[i].inverse()*J_leg[i].transpose()).inverse();

        // tauFF[i] = J_leg[i].transpose()*Lambda_leg[i]*(aFoot_des[i]-dJ_leg[i]*lowStates->dqJoint[i])*0 + C.segment(3*i, 3)*0 + G.segment(3*i, 3)*0;
        // tauJoints[i] = tauFF[i];
    }
}

void OperationalSpaceControl::setDesiredStates(DesiredStates* _desStates) {
    aFoot_des[0] = _desStates->aFoot_des[0];
    aFoot_des[1] = _desStates->aFoot_des[1];
    aFoot_des[2] = _desStates->aFoot_des[2];
    aFoot_des[3] = _desStates->aFoot_des[3];
}