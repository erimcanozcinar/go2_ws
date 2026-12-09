#include "legged_controllers/WBC/TaskSet/BaseAccelTask.hpp"
#include "legged_common/matTools.hpp"
#include <Eigen/LU>

BaseAccelTask::BaseAccelTask(RigidBodyModel<double>* _rigidBodyModel, EstimatorData* _estData)
    : Task({6, nVar}, "BaseAccelTask"), rbModel(_rigidBodyModel), est(_estData) {
    TK::At = Eigen::MatrixXd::Zero(6, nVar);
    TK::bt = Eigen::VectorXd::Zero(6);
    TK::Wt = Eigen::MatrixXd::Identity(6, 6);
    TK::dx_des = Eigen::VectorXd::Zero(6);
    TK::ddx_des = Eigen::VectorXd::Zero(6);
    AG = Eigen::MatrixXd::Zero(6, nu);
    dAG = Eigen::MatrixXd::Zero(6, nu);
    com.setZero(); dcom.setZero(); hdotDes.setZero();
}

void BaseAccelTask::setDesiredForces(const std::array<Eigen::Vector3d,4>& f,
                                     const std::array<Eigen::Vector3d,4>& pFootWorld) {
    fDes = f;
    pFoot = pFootWorld;
    forceMode = true;
}

void BaseAccelTask::calcTask(const Eigen::VectorXd& x_ref, const Eigen::VectorXd& dx_ref,
                             const Eigen::VectorXd& ddx_ref) {
    AG  = rbModel->getCentroidalMomentumMatrix(TK::genCoord);
    dAG = rbModel->getCentroidalMomentumMatrixDot(TK::genCoord, TK::genVel);

    // Kütle ve CoM, A_G'nin taban sütunlarından:
    //   l = m ṗ - m [r]x ω,  r = c - p_base   ->  A_G(3:6, 3:6) = m I,  A_G(3:6, 0:3) = -m [r]x
    mass = AG(3,3);
    const Eigen::Matrix3d S = -AG.block(3,0,3,3) / mass;   // [r]x
    const Eigen::Vector3d r(S(2,1), S(0,2), S(1,0));
    const Eigen::Vector3d pBase = TK::genCoord.segment(4,3);
    com  = pBase + r;
    dcom = AG.bottomRows(3) * TK::genVel / mass;

    if(forceMode) {
        const Eigen::Vector3d g(0.0, 0.0, -9.81);
        Eigen::Vector3d fSum = Eigen::Vector3d::Zero(), tau = Eigen::Vector3d::Zero();
        for(int i = 0; i < 4; i++) {
            fSum += fDes[i];
            tau  += (pFoot[i] - com).cross(fDes[i]);
        }
        hdotDes.head(3) = tau;
        hdotDes.tail(3) = fSum + mass*g;
        forceMode = false;   // her döngüde yeniden verilmeli
    } else {
        // Doğrusal: referans taban konumu verildiği için c_ref = p_ref + r (CoM ofseti aynı kabul edilir)
        const Eigen::Vector3d cRef  = x_ref.head(3) + r;
        const Eigen::Vector3d dcRef = dx_ref.head(3);
        const Eigen::Vector3d ddcRef = ddx_ref.head(3);
        hdotDes.tail(3) = mass*(ddcRef + KpLin.cwiseProduct(cRef - com) + KdLin.cwiseProduct(dcRef - dcom));

        // Açısal: BaseOriTask ile aynı hata, kilitli kompozit atalet I_G ile momentuma çevrilir
        const Eigen::Matrix3d IG = AG.block(0,0,3,3);
        const Eigen::Matrix3d R    = est->rBody2World;
        const Eigen::Matrix3d Rdes = RotateYaw(x_ref(5))*RotatePitch(x_ref(4))*RotateRoll(x_ref(3));
        const Eigen::AngleAxisd aa(Rdes*R.transpose());
        const Eigen::Vector3d eR = aa.angle()*aa.axis();
        const Eigen::Vector3d omegaRef = dx_ref.segment(3,3);
        const Eigen::Vector3d domegaRef = ddx_ref.segment(3,3);
        hdotDes.head(3) = IG*(domegaRef + KpAng.cwiseProduct(eR) + KdAng.cwiseProduct(omegaRef - est->omegaWorld));
    }
    TK::ddx_des = hdotDes;
}

void BaseAccelTask::calcTaskEquality() {
    // ḣ = A_G du + Ȧ_G u = A_b du_b + A_j q̈ + Ȧ_G u
    // Satırlar A_b^{-1} ile ölçeklenir (legged_control'deki AbInv): birim ivme olur, ağırlık ayarı
    // BasePos/BaseOri ile aynı ölçekte kalır. q̈ katkısı (A_b^{-1} A_j) QP'ye bırakılır.
    const Eigen::Matrix<double,6,6> Ab = AG.leftCols(6);
    const Eigen::PartialPivLU<Eigen::Matrix<double,6,6>> lu(Ab);
    TK::At.leftCols(nu) = lu.solve(AG);
    TK::bt = lu.solve(hdotDes - dAG*TK::genVel);
}
