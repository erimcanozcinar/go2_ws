#include "legged_controllers/WBC/TaskSet/BasePosTask.hpp"

#include <cassert>

BasePosTask::BasePosTask(EstimatorData* _estData) : Task({3, nVar}, "BasePosTask"), est(_estData) {
    TK::Jt = Eigen::MatrixXd::Zero(3, nu);
    TK::Jt.block(0,3,3,3).setIdentity();        // ṗ_W = u.segment(3,3)
    TK::dJt = Eigen::MatrixXd::Zero(3, nu);

    TK::At = Eigen::MatrixXd::Zero(3, nVar);
    TK::bt = Eigen::VectorXd::Zero(3);

    TK::Wt = Eigen::MatrixXd::Identity(3, 3);
    TK::dx_des = Eigen::VectorXd::Zero(3);
    TK::ddx_des = Eigen::VectorXd::Zero(3);
}

void BasePosTask::calcTask(const Eigen::VectorXd& x_ref, const Eigen::VectorXd& dx_ref,
                           const Eigen::VectorXd& ddx_ref) {
    const Eigen::Vector3d x  = est->pos;   // [quat(4); p(3); q(12)]
    const Eigen::Vector3d dx = est->vWorld;     // [ω(3); ṗ(3); dq(12)]
    Eigen::VectorXd xRef(3), dxRef(3), ddxRef(3);
    xRef = x_ref.head(3);
    dxRef = dx_ref.head(3);
    ddxRef = ddx_ref.head(3);

    TK::dx_des  = dxRef;
    TK::ddx_des = ddxRef + Kp.cwiseProduct(xRef - x) + Kd.cwiseProduct(dxRef - dx);
}

void BasePosTask::calcTaskEquality() {
    // At sabit (constructor); J̇ = 0 olduğu için bt = p̈_des
    TK::At.leftCols(nu) = TK::Jt;
    TK::bt = TK::ddx_des - TK::dJt*TK::genVel;  // p̈_des = J du + J̇ u = J du + 0
}
