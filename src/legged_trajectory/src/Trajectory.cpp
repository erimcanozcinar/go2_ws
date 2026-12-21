#include "legged_trajectory/Trajectory.hpp"

Trajectory::Trajectory(Robot<double>* _robot, EstimatorData* _estData) : robot(_robot), _est(_estData) {
    jStick = &GamePad::getInstance();
    gait = new Gait();
    footEndPos = new FootEndPos(robot, gait, _est);
    footSwingTraj = new PolynomialSwingTrajectory(gait);

    pHip[0] = robot->_RF.pHip2Body;
    pHip[1] = robot->_LF.pHip2Body;
    pHip[2] = robot->_RB.pHip2Body;
    pHip[3] = robot->_LB.pHip2Body;

    pfx.setZero();
    pfy.setZero();
    pfz.setZero();

    init();
}

void Trajectory::init() {
    jStick->init();

    contacts = {1, 1, 1, 1};
    phases = {0.0, 0.0, 0.0, 0.0};

    pFoot = _est->pFoot;
    for(int i = 0; i<4; i++) {
        pFootWorld[i] = _est->pos + _est->rBody2World*(pHip[i] + pFoot[i]);
    }
    p0 = pFootWorld;
    pf = pFootWorld;

    vFoot.fill(Eigen::Vector3d::Zero());
    vFootWorld.fill(Eigen::Vector3d::Zero());
    aFoot.fill(Eigen::Vector3d::Zero());
    aFootWorld.fill(Eigen::Vector3d::Zero());

    Pcom_des = _est->pos;
    Vcom_des.setZero();
    Acom_des.setZero();

    Vcmd.setZero();
    VcmdPrev.setZero();
}

void Trajectory::run(double _dT) {
    dT = _dT;

    gait->setGaitType(jStick->gait);
    gait->run(gaitTime, dT);
    gaitTime += dT;
    const std::array<int, 4> contactsPrev = contacts;
    contacts = gait->getContactStates();
    phases = gait->getPhase();

    Vcmd = _est->rBody2World*jStick->vBody;
    Vcmd(2) = jStick->wBody(2);

    Vcom_des << Vcmd(0), Vcmd(1), 0.0;
    Acom_des << Numdiff(Vcmd(0), VcmdPrev(0), dT), Numdiff(Vcmd(1), VcmdPrev(1), dT), 0.0;
    VcmdPrev = Vcmd;

    if(gait->getGaitType() != STAND) Pcom_des = _est->pos;
    Pcom_des(2) = jStick->zCom;

    for(int i = 0; i<4; i++) {
        if(contacts[i] == 1){
            // touchdown: a leg released into a new gait can land in the second half of that gait's stance
            if(phases[i] < 0.5 || contactsPrev[i] == 0) {
                p0[i] = _est->pos + _est->rBody2World*(pHip[i] + _est->pFoot[i]);
            }
            pFootWorld[i] = p0[i];
            vFootWorld[i].setZero();
            aFootWorld[i].setZero();
        } else {
            footEndPos->calcStride(i, Vcmd, phases[i]);
            pf[i] = _est->pos + footEndPos->getStrideLength();
            pf[i](2) = p0[i](2);
            footSwingTraj->footStepPlanner(i, phases[i], p0[i], pf[i], footEndPos->getFootHeight());
            pFootWorld[i] = footSwingTraj->getFootPos();
            vFootWorld[i] = footSwingTraj->getFootVel();
            aFootWorld[i] = footSwingTraj->getFootAcc();
        }        

        pFoot[i] = _est->rWorld2Body*(pFootWorld[i] - _est->pos) - pHip[i];
        vFoot[i] = _est->rWorld2Body*(vFootWorld[i] - _est->vWorld);
        aFoot[i] = _est->rWorld2Body*(aFootWorld[i] - Acom_des);
    }

    Eigen::Vector2d estRP = slopeEstimation();

    _desiredStates.pos_des = Pcom_des;
    _desiredStates.rpy_des = Eigen::Vector3d(estRP(0), estRP(1), _est->rpy(2)+ dT*jStick->wBody(2));

    _desiredStates.vWorld_des = Vcom_des;
    _desiredStates.aWorld_des = Acom_des;
    _desiredStates.omegaWorld_des = _est->rBody2World*Eigen::Vector3d(0, 0, jStick->wBody(2));
    _desiredStates.domegaWorld_des = Eigen::Vector3d::Zero();
    _desiredStates.pFootWorld_des = pFootWorld;
    _desiredStates.vFootWorld_des = vFootWorld;
    _desiredStates.aFootWorld_des = aFootWorld;

    _desiredStates.vBody_des = _est->rWorld2Body*Vcom_des;
    _desiredStates.aBody_des = _est->rWorld2Body*Acom_des;
    _desiredStates.omegaBody_des = Eigen::Vector3d(0, 0, jStick->wBody(2));
    _desiredStates.domegaBody_des = Eigen::Vector3d::Zero();
    _desiredStates.pFoot_des = pFoot;
    _desiredStates.vFoot_des = vFoot;
    _desiredStates.aFoot_des = aFoot;
    
    _desiredStates.contactStates = contacts;
}

Eigen::Vector2d Trajectory::slopeEstimation() {
    std::array<Eigen::Vector3d, 4> pf;       
    Eigen::MatrixXd W(4,3);
    Eigen::Vector3d a;
    for(int i = 0; i < 4; i++) {
        pf[i] = RotateYaw(_est->rpy(2)).transpose()*(_est->pos + _est->rBody2World*_est->pFootBody[i]);
        if(contacts[i] == 1) {
            pfx(i) = pf[i](0);
            pfy(i) = pf[i](1);
            pfz(i) = pf[i](2);
        }
    }
    W << Eigen::Vector4d::Ones(), pfx, pfy;
    a = (W.transpose()*W).inverse()*W.transpose()*pfz;
    // std::cout << "Roll: " << atan2(a(2),1) << " Pitch: " << atan2(-a(1),1) << std::endl;
    return Eigen::Vector2d(atan2(a(2),1), atan2(-a(1),1));
}

void Trajectory::getPreviewSnapshot(PreviewSnapshot& snapshot, double time) const {
    snapshot.time = time;
    snapshot.dT = dT;
    snapshot.gait = *gait;
    snapshot.gaitTime = gaitTime;        // time of the next gait->run()
    snapshot.pos = _est->pos;
    snapshot.vWorld = _est->vWorld;
    snapshot.rBody2World = _est->rBody2World;
    snapshot.yaw = _est->rpy(2);
    snapshot.posDes = _desiredStates.pos_des;
    snapshot.rpyDes = _desiredStates.rpy_des;
    snapshot.vBodyCmd = jStick->vBody;
    snapshot.wzCmd = jStick->wBody(2);
    snapshot.contact = contacts;
    for (int i = 0; i < 4; i++) {
        snapshot.pFootMeasured[i] = _est->pos + _est->rBody2World*(pHip[i] + _est->pFoot[i]);
        snapshot.p0[i] = p0[i];
        snapshot.pf[i] = pf[i];
    }
}
