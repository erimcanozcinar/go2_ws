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

    gaitCmdPrev = STAND;
}

void Trajectory::run(double _dT) {
    dT = _dT;

    jStick->gaitChangeAllowed = !(jStick->vBody.head<2>().norm() > 0.05 || std::abs(jStick->wBody(2)) > 0.05 || _est->vWorld.head<2>().norm() > 0.10);

    // The walk stops (command or push recovery ended): stand here, the distance left to the desired position is not a push
    if(jStick->gait == STAND && gaitCmdPrev != STAND) Pcom_des.head<2>() = _est->pos.head<2>();
    gaitCmdPrev = jStick->gait;

    const double speed = _est->vWorld.head<2>().norm();
    if(!jStick->pushActive) {
        if(jStick->gait == STAND && (speed > 0.3 || (Pcom_des - _est->pos).head<2>().norm() > 0.06)) {
            jStick->pushActive = true;
            pushStillTime = 0.0;
        }
    } else {
        pushStillTime = speed < 0.1 ? pushStillTime + dT : 0.0;
        if(pushStillTime > 1.0) jStick->pushActive = false;
    }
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

    // if(gait->getGaitType() != STAND) Pcom_des = _est->pos;
    if(gait->getGaitType() != STAND) {
        const double tau = 1.0;    // hedefin ölçüme yaklaşma süresi [s]
        const double dMax = 0.10;  // hedef ile ölçüm arasındaki en büyük mesafe [m]

        // hedef komut hızıyla ilerler ve yavaşça ölçülen konuma yaklaşır
        Pcom_des.head<2>() += Vcmd.head<2>()*dT + (_est->pos - Pcom_des).head<2>()*(dT/tau);

        // hedef ölçümden dMax'tan fazla uzaklaşamaz: sert bir itmede robot geri dönmeye zorlanmaz
        Eigen::Vector2d err = (Pcom_des - _est->pos).head<2>();
        if(err.norm() > dMax) Pcom_des.head<2>() = _est->pos.head<2>() + err*(dMax/err.norm());
    }
    Pcom_des(2) = footEndPos->getGroundHeight(_est->pos(0), _est->pos(1)) - footRadius + jStick->zCom;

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
            // target on the estimated ground plane
            pf[i](2) = footEndPos->getGroundHeight(pf[i](0), pf[i](1));

            // The swing is planned in the ground frame of the estimator and rotated back to the world, so the foot
            // is lifted along the ground normal (not along the body z axis, which moves with the body).
            const Eigen::Vector3d p0Ground = _est->rWorld2Ground*p0[i];
            const Eigen::Vector3d pfGround = _est->rWorld2Ground*pf[i];
            // highest point of the swing: foot height above the ground plane (pfGround lies on it), along the ground normal;
            // measured from the swing start point if that is higher than the plane
            const double zTop = std::max(p0Ground(2), pfGround(2)) + footEndPos->getFootHeight();
            footSwingTraj->footStepPlanner(i, phases[i], p0Ground, pfGround, zTop);
            pFootWorld[i] = _est->rGround2World*footSwingTraj->getFootPos();
            vFootWorld[i] = _est->rGround2World*footSwingTraj->getFootVel();
            aFootWorld[i] = _est->rGround2World*footSwingTraj->getFootAcc();
        }        

        pFoot[i] = _est->rWorld2Body*(pFootWorld[i] - _est->pos) - pHip[i];
        vFoot[i] = _est->rWorld2Body*(vFootWorld[i] - _est->vWorld);
        aFoot[i] = _est->rWorld2Body*(aFootWorld[i] - Acom_des);
    }

    // Body roll and pitch that keep the body parallel to the ground: body z axis = ground normal (ZYX Euler angles)
    const Eigen::Vector3d n = RotateYaw(_est->rpy(2)).transpose()*_est->groundNormal;   // normal in the yaw aligned frame

    _desiredStates.pos_des = Pcom_des;
    _desiredStates.rpy_des = Eigen::Vector3d(atan2(-n(1), sqrt(n(0)*n(0) + n(2)*n(2))), atan2(n(0), n(2)), _est->rpy(2)+ dT*jStick->wBody(2));
    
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

void Trajectory::getPreviewSnapshot(PreviewSnapshot& snapshot, double time) const {
    snapshot.time = time;
    snapshot.dT = dT;
    snapshot.gait = *gait;
    snapshot.gaitTime = gaitTime;        // time of the next gait->run()
    snapshot.pos = _est->pos;
    snapshot.vWorld = _est->vWorld;
    snapshot.rBody2World = _est->rBody2World;
    snapshot.yaw = _est->rpy(2);
    snapshot.groundNormal = _est->groundNormal;
    snapshot.groundOffset = _est->groundOffset;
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
