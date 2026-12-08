#include "legged_controllers/WBC/TaskSet/BaseOriTask.hpp"
#include "legged_common/matTools.hpp"

BaseOriTask::BaseOriTask(EstimatorData* _estData) : Task({3, nVar}, "BaseOriTask"), est(_estData) {
    TK::Jt = Eigen::MatrixXd::Zero(3, nu);
    TK::Jt.block(0,0,3,3).setIdentity();        // ω_W = u.segment(0,3)
    TK::dJt = Eigen::MatrixXd::Zero(3, nu);

    TK::At = Eigen::MatrixXd::Zero(3, nVar);
    TK::bt = Eigen::VectorXd::Zero(3);

    TK::Wt = Eigen::MatrixXd::Identity(3, 3);
    TK::dx_des = Eigen::VectorXd::Zero(3);
    TK::ddx_des = Eigen::VectorXd::Zero(3);
}

void BaseOriTask::calcTask(const Eigen::VectorXd& x_ref, const Eigen::VectorXd& dx_ref,
                           const Eigen::VectorXd& ddx_ref) {
    const Eigen::Vector3d omegaRef = dx_ref.segment(3,3);
    const Eigen::Vector3d domegaRef = ddx_ref.segment(3,3);

    const Eigen::Matrix3d R    = est->rBody2World;
    const Eigen::Matrix3d Rdes = RotateYaw(x_ref(5))*RotatePitch(x_ref(4))*RotateRoll(x_ref(3));

    // e_R = log(R_des R^T): dünya çerçevesinde, R'yi R_des'e götüren dönme vektörü
    const Eigen::AngleAxisd aa(Rdes*R.transpose());
    const Eigen::Vector3d eR = aa.angle()*aa.axis();

    TK::dx_des  = omegaRef;
    TK::ddx_des = domegaRef + Kp.cwiseProduct(eR) + Kd.cwiseProduct(omegaRef - est->omegaWorld);
}

void BaseOriTask::calcTaskEquality() {
    TK::At.leftCols(nu) = TK::Jt;
    TK::bt = TK::ddx_des - TK::dJt*TK::genVel;  // ω̇_des = J du + J̇ u = J du + 0
}
