#include "legged_controllers/WBC/TaskSet/ContactTask.hpp"

ContactTask::ContactTask(ContactModel* _contacts)
    : Task({3*ContactModel::nLeg, nVar}, "ContactTask"), contacts(_contacts) {
    TK::Wt = Eigen::MatrixXd::Identity(3*ContactModel::nLeg, 3*ContactModel::nLeg);
}

void ContactTask::calcTaskEquality() {
    // Satır sayısı sabit (4 bacak x 3). Bacak i -> satır 3i:
    //   yerde  : J_i du = -J̇_i u   (ayak hareket etmez)
    //   havada : f_i = 0            (temas kuvveti yok)
    TK::At = Eigen::MatrixXd::Zero(3*ContactModel::nLeg, nVar);
    TK::bt = Eigen::VectorXd::Zero(3*ContactModel::nLeg);

    for(int i = 0; i < ContactModel::nLeg; i++) {
        if(contacts->isStance(i)) {
            TK::At.block(3*i, 0, 3, nu) = contacts->getLegContactJac(i);
            TK::bt.segment<3>(3*i) = -contacts->getLegContactJacDot(i)*TK::genVel;
        } else {
            TK::At.block<3,3>(3*i, nu + nTau + 3*i).setIdentity();
        }
    }
}
