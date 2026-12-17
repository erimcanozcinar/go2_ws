#include "legged_controllers/WBC/TaskSet/ContactForceTask.hpp"

ContactForceTask::ContactForceTask(ContactModel* _contacts)
    : Task({3*ContactModel::nLeg, nVar}, "ContactForceTask"), contacts(_contacts) {
    lambdaDes.fill(Eigen::Vector3d::Zero());
    TK::At = Eigen::MatrixXd::Zero(3*ContactModel::nLeg, nVar);
    TK::bt = Eigen::VectorXd::Zero(3*ContactModel::nLeg);
    TK::Wt = Eigen::MatrixXd::Identity(3*ContactModel::nLeg, 3*ContactModel::nLeg);
}

void ContactForceTask::calcTaskEquality() {
    // Satır sayısı sabit (4 bacak x 3). Bacak i -> satır 3i, kuvvet sütunları 30 + 3i:
    //   yerde  : f_i = λ_des,i
    //   havada : boş satır (0 = 0); f_i = 0 ContactTask'ta zaten sağlanır, λ_des,i kullanılmaz
    for(int i = 0; i < ContactModel::nLeg; i++) {
        auto A = TK::At.block<3,3>(3*i, nu + nTau + 3*i);
        if(contacts->isStance(i)) {
            A.setIdentity();
            TK::bt.segment<3>(3*i) = lambdaDes[i];
        } else {
            A.setZero();
            TK::bt.segment<3>(3*i).setZero();
        }
    }
}
