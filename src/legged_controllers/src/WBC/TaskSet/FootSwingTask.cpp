#include "legged_controllers/WBC/TaskSet/FootSwingTask.hpp"

FootSwingTask::FootSwingTask(ContactModel* _contacts, EstimatorData* _estData)
    : Task({3*ContactModel::nLeg, nVar}, "FootSwingTask"), contacts(_contacts), est(_estData) {
    swing.reserve(ContactModel::nLeg);

    TK::Jt = Eigen::MatrixXd::Zero(0, nu);
    TK::dJt = Eigen::MatrixXd::Zero(0, nu);

    TK::Wt = Eigen::MatrixXd::Identity(3*ContactModel::nLeg, 3*ContactModel::nLeg);
    TK::dx_des = Eigen::VectorXd::Zero(0);
    TK::ddx_des = Eigen::VectorXd::Zero(0);
}

void FootSwingTask::calcTask(const Eigen::VectorXd& x_ref, const Eigen::VectorXd& dx_ref,
                             const Eigen::VectorXd& ddx_ref) {
    swing.clear();
    for(int i = 0; i < ContactModel::nLeg; i++) {
        if(!contacts->isStance(i)) swing.push_back(i);
    }
    const int ns = static_cast<int>(swing.size());

    TK::Jt.resize(3*ns, nu);
    TK::dJt.resize(3*ns, nu);
    TK::dx_des.resize(3*ns);
    TK::ddx_des.resize(3*ns);

    for(int k = 0; k < ns; k++) {
        const int i = swing[k];
        const Eigen::MatrixXd& J  = contacts->getLegContactJac(i);      // 3x18, dünya çerçevesi
        const Eigen::MatrixXd& dJ = contacts->getLegContactJacDot(i);   // 3x18, dünya çerçevesi

        const Eigen::Vector3d p = est->pos + est->rBody2World*est->pFootBody[i];
        const Eigen::Vector3d v = J*TK::genVel;                         // ṗ_i = J_i u

        const Eigen::Vector3d pRef = x_ref.segment(6 + 3*i, 3);
        const Eigen::Vector3d vRef = dx_ref.segment(6 + 3*i, 3);
        const Eigen::Vector3d aRef = ddx_ref.segment(6 + 3*i, 3);

        TK::Jt.middleRows(3*k, 3) = J;
        TK::dJt.middleRows(3*k, 3) = dJ;
        TK::dx_des.segment(3*k, 3) = vRef;
        TK::ddx_des.segment(3*k, 3) = aRef + Kp.cwiseProduct(pRef - p) + Kd.cwiseProduct(vRef - v);
    }
}

void FootSwingTask::calcTaskEquality() {
    TK::At = Eigen::MatrixXd::Zero(TK::Jt.rows(), nVar);
    TK::At.leftCols(nu) = TK::Jt;
    TK::bt = TK::ddx_des - TK::dJt*TK::genVel;  // p̈_des = J du + J̇ u
}
