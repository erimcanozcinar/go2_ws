#include "legged_estimator/StateEstimator.hpp"

BasePosVelEstimator::BasePosVelEstimator(double dT) : dt(dT) {
    // Initialize state vector x
    x.setZero();
    x(2) = initZc;
    y_hat.setZero();

    // Initialize covariance matrix P
    P = Eigen::Matrix<double, 18, 18>::Identity() * 100.0;  // Initial uncertainty (legged_control: p_ = 100 I)

    // Initialize process noise covariance matrix Q
    // legged_control (LinearKalmanFilter.cpp): dt ile ölçeklenmiş temel değer x çarpan (task.info)
    const double imuProcessNoisePosition = 0.02;
    const double imuProcessNoiseVelocity = 0.02;
    const double footProcessNoisePosition = 0.002;
    Q = Eigen::Matrix<double, 18, 18>::Identity();
    Q_pos = Eigen::Matrix<double, 3, 3>::Identity() * (dt / 20.0) * imuProcessNoisePosition;          // Process noise for position
    Q_vel = Eigen::Matrix<double, 3, 3>::Identity() * (dt * 9.81 / 20.0) * imuProcessNoiseVelocity;   // Process noise for velocity
    Q_foot_pos = Eigen::Matrix<double, 3, 3>::Identity() * dt * footProcessNoisePosition;             // Process noise for foot positions
    
    Q.block<3, 3>(0, 0) = Q_pos;
    Q.block<3, 3>(3, 3) = Q_vel;

    // Initialize measurement noise covariance matrix Rn
    Rn = Eigen::Matrix<double, 28, 28>::Identity();
    // legged_control task.info: footSensorNoisePosition, footSensorNoiseVelocity, footHeightSensorNoise
    R_kin = Eigen::Matrix3d::Identity() * 0.005;  // Measurement noise for foot position
    R_kin_vel = Eigen::Matrix3d::Identity() * 0.1;  // Measurement noise for foot velocity
    R_height = 0.01;  // Measurement noise for foot height
    highScale = 100;


    // Initialize state transition matrix A
    A.setIdentity();
    A.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();  // Position to velocity

    // Initialize control input matrix B
    B.setZero();
    B.block<3, 3>(0, 0) = 0.5 * dt * dt * Eigen::Matrix3d::Identity();
    B.block<3, 3>(3, 0) = dt * Eigen::Matrix3d::Identity();
    gravity<<0,0,-9.81;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> C1(3, 6);
    C1 << Eigen::Matrix<double, 3, 3>::Identity(), Eigen::Matrix<double, 3, 3>::Zero();
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> C2(3, 6);
    C2 << Eigen::Matrix<double, 3, 3>::Zero(), Eigen::Matrix<double, 3, 3>::Identity();
    C.setZero();
    C.block(0, 0, 3, 6) = C1;
    C.block(3, 0, 3, 6) = C1;
    C.block(6, 0, 3, 6) = C1;
    C.block(9, 0, 3, 6) = C1;
    C.block(0, 6, 12, 12) = -1 * Eigen::Matrix<double, 12, 12>::Identity();
    C.block(12, 0, 3, 6) = C2;
    C.block(15, 0, 3, 6) = C2;
    C.block(18, 0, 3, 6) = C2;
    C.block(21, 0, 3, 6) = C2;
    C(27, 17) = 1;
    C(26, 14) = 1;
    C(25, 11) = 1;
    C(24, 8) = 1;
    Ctranspose=C.transpose();
    Atranspose=A.transpose();
    contact_prob.setZero();

    eta = 20;
}

// Tek adım: predict -> update (legged_control LinearKalmanFilter::update ile aynı sıra)
void BasePosVelEstimator::update(const Eigen::Vector3d& imu_acc,
                                 const Eigen::Matrix3d& imu_rWorld,
                                 const std::array<int, 4>& contact_states,
                                 const std::array<Eigen::Vector3d, 4>& foot_pos,
                                 const std::array<Eigen::Vector3d, 4>& foot_vel,
                                 const Eigen::Vector3d& groundNormal, double groundOffset) {
    // İkili temas ölçeklemesi (legged_control): temasta x1, havada x highScale (100)
    for (int i = 0; i < 4; ++i) {
        contact_prob(i) = (contact_states[i] > 0) ? 1.0 : 0.0;
        const double scale = (contact_states[i] > 0) ? 1.0 : highScale;
        Q.block<3, 3>(6 + 3 * i, 6 + 3 * i) = Q_foot_pos * scale;
        Rn.block<3, 3>(3 * i, 3 * i) = R_kin * scale;
        Rn.block<3, 3>(12 + 3 * i, 12 + 3 * i) = R_kin_vel * scale;
        Rn(24 + i, 24 + i) = R_height * scale;
    }

    // ---- Predict ----
    const Eigen::Vector3d u = imu_rWorld * imu_acc + gravity;
    x = A * x + B * u;
    P = A * P * Atranspose + Q;

    // ---- Update ----
    // Residual: y - C x
    for (int i = 0; i < 4; ++i) {
        y_hat.segment<3>(i * 3) << -foot_pos[i] - (x.segment<3>(0) - x.segment<3>(6 + i * 3));
        y_hat(i * 3 + 2) += footRadius;  // kinematik küre merkezini verir, temas noktası footRadius kadar aşağıda
        y_hat.segment<3>(12 + i * 3) << -foot_vel[i] - x.segment<3>(3);  // temas sadece R'yi ölçekler, ölçümü değil
        // ayak yüksekliği sözde ölçümü: temas noktası tahmin edilen zemin düzleminin üzerinde (düz zeminde sabit bir
        // yükseklik). Düzlem küre merkezlerine uydurulduğu için temas noktası footRadius kadar aşağıda.
        const double groundHeight = (groundOffset - groundNormal(0) * x(6 + 3 * i) - groundNormal(1) * x(7 + 3 * i)) / groundNormal(2) - footRadius;
        y_hat(24 + i) = groundHeight - x(8 + 3 * i);
    }

    // Innovation covariance
    const Eigen::Matrix<double, 28, 28> S = C * P * Ctranspose + Rn;
    const Eigen::PartialPivLU<Eigen::Matrix<double, 28, 28>> lu(S);

    // Update states
    x += P * Ctranspose * lu.solve(y_hat);

    // Update covariance
    P = (Eigen::Matrix<double, 18, 18>::Identity() - P * Ctranspose * lu.solve(C)) * P;

    // Do symmetric form
    P = 0.5 * (P + P.transpose()).eval();
}

BaseOrientationEstimator::BaseOrientationEstimator(double dT) : dt(dT) {
    
}

void BaseOrientationEstimator::predict(const Eigen::Vector3d& imu_gyro, const Quat& imu_orientation) {
    q = imu_orientation;
    rWorld2Body = quaternionToRotationMatrix(q);
    eulerAngles = quatToRPY(q);
    gyroBody = imu_gyro;
    gyroWorld = rWorld2Body.transpose()*gyroBody;

    // Unwrap euler angles
    for(int i = 0; i<3; i++) {
        dgyroBody(i) = Numdiff(gyroBody(i), prev_gyroBody(i), dt);
        eulerAngles_uw(i) = funUnwrap(eulerAngles(i), prev_eulerAngles(i), cumSumdeltaCorr[i]);
    }
    prev_eulerAngles = eulerAngles;
    prev_gyroBody = gyroBody;

    dgyroWorld = rWorld2Body.transpose()*dgyroBody;
}



Estimator::Estimator(Robot<double>* model, double dT) : dt(dT), _model(model) {
    std::cout << "Sampling rate of state estimator: " << 1/dt << " Hz" << std::endl;
    basePosVelEstimator = BasePosVelEstimator(dt);
    baseOrientationEstimator = BaseOrientationEstimator(dt);

    result.orientation << 1,0,0,0;
    result.rpy.setZero();
    result.rWorld2Body.setIdentity();
    result.rBody2World.setIdentity();
    result.drWorld2Body.setZero();
    result.drBody2World.setZero();
    result.pos << 0, 0, initZc;
    
    
    result.vWorld.setZero();
    result.aWorld.setZero();
    result.omegaWorld.setZero();
    result.domegaWorld.setZero();

    result.vBody.setZero();
    result.aBody.setZero();
    result.omegaBody.setZero();
    result.domegaBody.setZero();

    result.ddqJoint.fill(Eigen::Vector3d::Zero());
    
    result.pFoot.fill(Eigen::Vector3d::Zero());
    result.vFoot.fill(Eigen::Vector3d::Zero());
    result.pFootBody.fill(Eigen::Vector3d::Zero());
    result.vFootBody.fill(Eigen::Vector3d::Zero());

    result.groundNormal << 0, 0, 1;
    result.groundOffset = 0.02;   // plane of the foot sphere centers: foot radius above the ground
    result.rGround2World.setIdentity();
    result.rWorld2Ground.setIdentity();
}

Quat Estimator::orientationOffset(const Quat& q_imu) {
    if(first){
        Eigen::Vector3d rpy_ini = quatToRPY(q_imu);
        rpy_ini[0] = 0;
        rpy_ini[1] = 0;
        _ori_ini_inv = rpyToQuat<double>(-rpy_ini);
        first = false;
    }
    return quatProduct(_ori_ini_inv, q_imu);
}

void Estimator::run(const RobotStates& _lowStates, const std::array<int, 4> &contact_states) {
    calcForwardKinematics(_model, _lowStates);

    baseOrientationEstimator.predict(_lowStates.imu.gyro, _lowStates.imu.orientation);
    basePosVelEstimator.update(_lowStates.imu.acc,
                               _lowStates.imu.rotationMatrix.transpose(),
                               contact_states,
                               pFoot2Body_alignedWorldFrame,
                               vFoot2Body_alignedWorldFrame,
                               result.groundNormal, result.groundOffset);

    result.orientation = baseOrientationEstimator.getOrientation();
    result.rpy = baseOrientationEstimator.getRPY();
    result.rWorld2Body = baseOrientationEstimator.getRotMatrix();
    result.rBody2World = result.rWorld2Body.transpose();
    result.pos = basePosVelEstimator.getBasePosition();    
    
    result.vWorld = basePosVelEstimator.getBaseVelocity();
    result.aWorld = result.rBody2World * _lowStates.imu.acc;
    result.omegaWorld = baseOrientationEstimator.getAngularVelocityWorld();
    result.domegaWorld = baseOrientationEstimator.getAngularAccelerationWorld();

    result.vBody = result.rWorld2Body * result.vWorld;
    result.aBody = _lowStates.imu.acc;
    result.omegaBody = baseOrientationEstimator.getAngularVelocityBody();
    result.domegaBody = baseOrientationEstimator.getAngularAccelerationBody();

    result.drWorld2Body = -vec2SkewSym(result.omegaBody)*result.rWorld2Body; // or -result.rWorld2Body*vec2SkewSym(result.omegaWorld)
    result.drBody2World = vec2SkewSym(result.omegaWorld)*result.rBody2World; // or result.rBody2World*vec2SkewSym(result.omegaBody)

    result.ddqJoint = ddqJoint;
    
    result.pFoot = pFoot2Hip;
    result.vFoot = vFoot2Hip;
    result.pFootBody = pFoot2Body;
    result.vFootBody = vFoot2Body;

    estimateGround(contact_states);
}

void Estimator::estimateGround(const std::array<int, 4>& contact_states) {
    for(int i = 0; i < 4; i++) {
        // feet in contact are updated; at the first call all feet are taken (the robot starts standing)
        if(contact_states[i] == 1 || groundFirst) {
            const Eigen::Vector3d p = result.pos + result.rBody2World*result.pFootBody[i];
            pfx(i) = p(0);
            pfy(i) = p(1);
            pfz(i) = p(2);
        }
    }
    groundFirst = false;

    // least squares plane z = a(0) + a(1)*x + a(2)*y
    Eigen::Matrix<double, 4, 3> W;
    W << Eigen::Vector4d::Ones(), pfx, pfy;
    const Eigen::Vector3d a = (W.transpose()*W).inverse()*W.transpose()*pfz;

    const Eigen::Vector3d n(-a(1), -a(2), 1.0);
    result.groundNormal = n/n.norm();
    result.groundOffset = a(0)/n.norm();
    result.rGround2World = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), result.groundNormal).toRotationMatrix();
    result.rWorld2Ground = result.rGround2World.transpose();
}

void Estimator::calcForwardKinematics(Robot<double>* _model, const RobotStates& _lowStates) {
    for(int i = 0; i < 3; i++) {
        ddqJoint[0](i) = Numdiff(_lowStates.dqJoint[0](i), prev_dqJoint[0](i), dt);
        ddqJoint[1](i) = Numdiff(_lowStates.dqJoint[1](i), prev_dqJoint[1](i), dt);
        ddqJoint[2](i) = Numdiff(_lowStates.dqJoint[2](i), prev_dqJoint[2](i), dt);
        ddqJoint[3](i) = Numdiff(_lowStates.dqJoint[3](i), prev_dqJoint[3](i), dt);
    }
    prev_dqJoint[0] = _lowStates.dqJoint[0];
    prev_dqJoint[1] = _lowStates.dqJoint[1];
    prev_dqJoint[2] = _lowStates.dqJoint[2];
    prev_dqJoint[3] = _lowStates.dqJoint[3];


    pFoot2Hip[0] = _model->_RF.calcFootPos(_lowStates.qJoint[0], FrameType::HIP);
    pFoot2Hip[1] = _model->_LF.calcFootPos(_lowStates.qJoint[1], FrameType::HIP);
    pFoot2Hip[2] = _model->_RB.calcFootPos(_lowStates.qJoint[2], FrameType::HIP);
    pFoot2Hip[3] = _model->_LB.calcFootPos(_lowStates.qJoint[3], FrameType::HIP);
    vFoot2Hip[0] = _model->_RF.calcFootVel(_lowStates.qJoint[0], _lowStates.dqJoint[0]);
    vFoot2Hip[1] = _model->_LF.calcFootVel(_lowStates.qJoint[1], _lowStates.dqJoint[1]);
    vFoot2Hip[2] = _model->_RB.calcFootVel(_lowStates.qJoint[2], _lowStates.dqJoint[2]);
    vFoot2Hip[3] = _model->_LB.calcFootVel(_lowStates.qJoint[3], _lowStates.dqJoint[3]);

    pFoot2Body[0] = _model->_RF.calcFootPos(_lowStates.qJoint[0], FrameType::BASE);
    pFoot2Body[1] = _model->_LF.calcFootPos(_lowStates.qJoint[1], FrameType::BASE);
    pFoot2Body[2] = _model->_RB.calcFootPos(_lowStates.qJoint[2], FrameType::BASE);
    pFoot2Body[3] = _model->_LB.calcFootPos(_lowStates.qJoint[3], FrameType::BASE);
    vFoot2Body = vFoot2Hip;

    pFoot2Body_alignedWorldFrame[0] = _lowStates.imu.rotationMatrix.transpose()*pFoot2Body[0];
    pFoot2Body_alignedWorldFrame[1] = _lowStates.imu.rotationMatrix.transpose()*pFoot2Body[1];
    pFoot2Body_alignedWorldFrame[2] = _lowStates.imu.rotationMatrix.transpose()*pFoot2Body[2];
    pFoot2Body_alignedWorldFrame[3] = _lowStates.imu.rotationMatrix.transpose()*pFoot2Body[3];
    vFoot2Body_alignedWorldFrame[0] = _lowStates.imu.rotationMatrix.transpose()*(_lowStates.imu.gyro.cross(pFoot2Body[0]) + vFoot2Hip[0]);
    vFoot2Body_alignedWorldFrame[1] = _lowStates.imu.rotationMatrix.transpose()*(_lowStates.imu.gyro.cross(pFoot2Body[1]) + vFoot2Hip[1]);
    vFoot2Body_alignedWorldFrame[2] = _lowStates.imu.rotationMatrix.transpose()*(_lowStates.imu.gyro.cross(pFoot2Body[2]) + vFoot2Hip[2]);
    vFoot2Body_alignedWorldFrame[3] = _lowStates.imu.rotationMatrix.transpose()*(_lowStates.imu.gyro.cross(pFoot2Body[3]) + vFoot2Hip[3]);
}

Estimator::~Estimator() {
    // delete basePosVelEstimator;
}