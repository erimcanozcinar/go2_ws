#include "legged_controllers/WBC/WBC.hpp"

WBC::WBC(Robot<double>* _model, RigidBodyModel<double>* _rigidBodyModel, DesiredStates* _desiredStates, EstimatorData* _estData, RobotStates* _lowStates)
    : model(_model), rbModel(_rigidBodyModel), desStates(_desiredStates), estData(_estData), lowStates(_lowStates) {
        _contacts = new ContactModel(model, lowStates, estData);
        _dynamicsTask = new DynamicsTask(rbModel, _contacts);
        _contactTask = new ContactTask(_contacts);
        _jointTorqueTask = new JointTorqueTask();
        _frictionConeTask = new FrictionConeTask(_contacts, 0.6);
        _baseAccelTask = new BaseAccelTask(rbModel, estData);
        _basePosTask = new BasePosTask(estData);
        _baseOriTask = new BaseOriTask(estData);
        _footSwingTask = new FootSwingTask(_contacts, estData);
        _contactForceTask = new ContactForceTask(_contacts);


        _tasks.push_back(_dynamicsTask);
        _tasks.push_back(_contactTask);
        _tasks.push_back(_jointTorqueTask);
        _tasks.push_back(_frictionConeTask);
        _tasks.push_back(_footSwingTask);
        _tasks.push_back(_baseAccelTask);
        _tasks.push_back(_basePosTask);
        _tasks.push_back(_baseOriTask);
        _tasks.push_back(_contactForceTask);

        hqp = new HierarchicalQP(42);
        wqp = new WeightedQP(42);
        tauQP = Eigen::VectorXd::Zero(12);
        duQP = Eigen::VectorXd::Zero(18);
        fQP = Eigen::VectorXd::Zero(12);
        for(auto& f : fCon) f.setZero();

        xRef = Eigen::VectorXd::Zero(18);
        dxRef = Eigen::VectorXd::Zero(18);
        ddxRef = Eigen::VectorXd::Zero(18);

        tauJoint.reserve(4);
        tauJoint.push_back(Eigen::Vector3d::Zero());
        tauJoint.push_back(Eigen::Vector3d::Zero());
        tauJoint.push_back(Eigen::Vector3d::Zero());
        tauJoint.push_back(Eigen::Vector3d::Zero());

        dqDes.reserve(4);
        dqDes.push_back(Eigen::Vector3d::Zero());
        dqDes.push_back(Eigen::Vector3d::Zero());
        dqDes.push_back(Eigen::Vector3d::Zero());
        dqDes.push_back(Eigen::Vector3d::Zero());

        ddqDes.reserve(4);
        ddqDes.push_back(Eigen::Vector3d::Zero());
        ddqDes.push_back(Eigen::Vector3d::Zero());
        ddqDes.push_back(Eigen::Vector3d::Zero());
        ddqDes.push_back(Eigen::Vector3d::Zero());
}

WBC::~WBC() {
    delete _contacts;
    delete _dynamicsTask;
    delete _contactTask;
    delete _jointTorqueTask;
    delete _frictionConeTask;
    delete _basePosTask;
    delete _baseOriTask;
    delete _footSwingTask;
    delete _contactForceTask;
    delete _baseAccelTask;
    delete hqp;
    delete wqp;
    _tasks.clear();
}

void WBC::setUseMpc(bool flag) {
    if (useMpc && !flag) {
        std::array<Eigen::Vector3d, 4> zero;
        for (auto& f : zero) f.setZero();
        static_cast<ContactForceTask*>(_contactForceTask)->setDesiredForces(zero);
        ddxRef.segment(0,6).setZero();
    }
    useMpc = flag;
}

void WBC::setDesiredContactForces(const std::array<Eigen::Vector3d, 4>& forces) {
    if (!useMpc) return;   // without MPC the contact force task keeps lambda_des = 0
    static_cast<ContactForceTask*>(_contactForceTask)->setDesiredForces(forces);
}

void WBC::run(const Eigen::VectorXd& genCoord, const Eigen::VectorXd& genVel) {
    setReferenceStates();
    _contacts->update(desStates->contactStates);
    // friction cone around the estimated ground normal (world z on flat ground)
    static_cast<FrictionConeTask*>(_frictionConeTask)->setTerrainNormal(estData->groundNormal);

    hqp->clearLevels();
    for(Task* task : _tasks) {
        task->setGenCoord(genCoord);
        task->setGenVel(genVel);
        task->updateTask(xRef, dxRef, ddxRef);
        // hqp->addLevel(*task);
    }

    hqp->addLevel(*_dynamicsTask + *_contactTask + *_jointTorqueTask + *_frictionConeTask);
    hqp->addLevel(*_footSwingTask*100 + *_basePosTask*1.0 + *_baseOriTask*Eigen::Vector3d(1.0,1.0,1.0));
    // hqp->addLevel(*_footSwingTask*1 + *_baseAccelTask*5);
    hqp->addLevel(*_contactForceTask);

    // wqp->setConstraints(*_dynamicsTask + *_contactTask + *_jointTorqueTask + *_frictionConeTask);
    // wqp->setCost(*_footSwingTask*100 + *_baseAccelTask*1 + *_contactForceTask*0.01);

    int qpstatus = hqp->solve();
    // int qpstatus = wqp->solve();
    if (qpstatus == -1) {
        tauQP = hqp->getSolution().segment(18,12);
        duQP = hqp->getSolution().head(18);
        fQP = hqp->getSolution().tail(12);
        // tauQP = wqp->getSolution().segment(18,12);
    } else {
        ROS_WARN("Hierarchical QP solver failed in %s", hqp->getLevelName(qpstatus).c_str());
        tauQP = hqp->getSolution().segment(18,12);
        duQP = hqp->getSolution().head(18);
        fQP = hqp->getSolution().tail(12);
        // tauQP = wqp->getSolution().segment(18,12);
    }
    reportSlacks();

    // Slack, tork limitinin alt seviyelerdeki bir çelişki yüzünden aşılmasına izin verebilir;
    // motora giden tork her durumda fiziksel limitle sınırlanır.
    // TorqueLimitTask'ta lbt/ubt'nin i. satırı i. eklemin tork limitidir (Dt = [0 I]).
    tauQP = tauQP.cwiseMax(_jointTorqueTask->getTaskLowerBound())
                 .cwiseMin(_jointTorqueTask->getTaskUpperBound());

    tauJoint[0] = tauQP.segment(0,3);
    tauJoint[1] = tauQP.segment(3,3);
    tauJoint[2] = tauQP.segment(6,3);
    tauJoint[3] = tauQP.segment(9,3);

    fCon[0] = fQP.segment(0,3);
    fCon[1] = fQP.segment(3,3);
    fCon[2] = fQP.segment(6,3);
    fCon[3] = fQP.segment(9,3);

    ddqDes[0] = duQP.segment(6,3);
    ddqDes[1] = duQP.segment(9,3);
    ddqDes[2] = duQP.segment(12,3);
    ddqDes[3] = duQP.segment(15,3);

    dqDes[0] = lowStates->dqJoint[0] + ddqDes[0]*0.002;
    dqDes[1] = lowStates->dqJoint[1] + ddqDes[1]*0.002;
    dqDes[2] = lowStates->dqJoint[2] + ddqDes[2]*0.002;
    dqDes[3] = lowStates->dqJoint[3] + ddqDes[3]*0.002; 
}

// Eşitsizliği ihlal edilen (slack > tol) seviyeleri raporlar
void WBC::reportSlacks() {
    std::string msg;
    for(size_t i = 0; i < hqp->getNumLevels(); i++) {
        const double s = hqp->getSlackNorm(i);   // eşitsizliği olmayan seviyede 0
        if(s > slackWarnTol) {
            char buf[128];
            std::snprintf(buf, sizeof(buf), " %s(%.4f)", hqp->getLevelName(i).c_str(), s);
            msg += buf;
        }
    }
    if(!msg.empty()) {
        ROS_WARN_THROTTLE(1.0, "Inequality slack:%s", msg.c_str());
    }
}

void WBC::setReferenceStates() {
    xRef.segment(0,3) = desStates->pos_des; // pos
    xRef.segment(3,3) << desStates->rpy_des(0), desStates->rpy_des(1), estData->rpy(2); // euler angles
    xRef.segment(6,3) = desStates->pFootWorld_des[0]; // Right Front leg pos in body frame
    xRef.segment(9,3) = desStates->pFootWorld_des[1]; // Left Front leg pos in body frame
    xRef.segment(12,3) = desStates->pFootWorld_des[2]; // Right Back leg pos in body frame
    xRef.segment(15,3) = desStates->pFootWorld_des[3]; // Left Back leg pos in body frame

    if (useMpc) {
        dxRef.segment(0,3) = desStates->vWorld_des; // vel (z kept: MPC plans the vertical motion)
    } else {
        dxRef.segment(0,3) << desStates->vWorld_des(0), desStates->vWorld_des(1), 0.0; // vel
    }
    dxRef.segment(3,3) = desStates->omegaWorld_des; // angular vel
    dxRef.segment(6,3) = desStates->vFootWorld_des[0]; // Right Front leg velocity in body frame
    dxRef.segment(9,3) = desStates->vFootWorld_des[1]; // Left Front leg velocity in body frame
    dxRef.segment(12,3) = desStates->vFootWorld_des[2]; // Right Back leg velocity in body frame
    dxRef.segment(15,3) = desStates->vFootWorld_des[3]; // Left Back leg velocity in body frame

    // Base acceleration feedforward, only in MPC mode (otherwise ddxRef(0:6) stays 0).
    // Order as xRef/dxRef: [linear (BasePosTask, world, base frame origin); angular (BaseOriTask, world)]
    if (useMpc) {
        ddxRef.segment(0,3) = desStates->aWorld_des;
        ddxRef.segment(3,3) = desStates->domegaWorld_des;
    }
    ddxRef.segment(6,3) = desStates->aFootWorld_des[0]; // Right Front leg acceleration in body frame
    ddxRef.segment(9,3) = desStates->aFootWorld_des[1]; // Left Front leg acceleration in body frame
    ddxRef.segment(12,3) = desStates->aFootWorld_des[2]; // Right Back leg acceleration in body frame
    ddxRef.segment(15,3) = desStates->aFootWorld_des[3]; // Left Back leg acceleration in body frame
}
