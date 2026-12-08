#include "legged_controllers/WBC/TaskSet/ContactTask.hpp"

ContactTask::ContactTask(ContactModel* _contacts)
    : Task({3*ContactModel::nLeg, nVar}, "ContactTask"), contacts(_contacts) {
    TK::Wt = Eigen::MatrixXd::Identity(3*ContactModel::nLeg, 3*ContactModel::nLeg);
}

void ContactTask::calcTaskEquality() {
    const int nCon = 3*contacts->getNumContacts();

    TK::Jt = contacts->getContactJac();

    TK::At = Eigen::MatrixXd::Zero(nCon, nVar);
    TK::At.leftCols(nu) = TK::Jt;
    TK::bt = -contacts->getContactJacDot()*TK::genVel;   // -J̇c*u
}
