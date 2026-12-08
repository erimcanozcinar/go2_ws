#include "legged_controllers/WBC/TaskSet/ContactForceTask.hpp"

#include <cassert>

ContactForceTask::ContactForceTask(DynamicsTask* _dynamicsTask, ContactModel* _contacts)
    : Task({3*ContactModel::nLeg, nVar}, "ContactForceTask"), dyn(_dynamicsTask), contacts(_contacts) {
    lambdaDes.fill(Eigen::Vector3d::Zero());
    TK::Wt = Eigen::MatrixXd::Identity(3*ContactModel::nLeg, 3*ContactModel::nLeg);
}

void ContactForceTask::calcTaskEquality() {
    const int nc = contacts->getNumContacts();
    const Eigen::MatrixXd& Alambda = dyn->getForceMap();    // 3nc x 30
    const Eigen::VectorXd& blambda = dyn->getForceBias();   // 3nc
    assert(Alambda.rows() == 3*nc && blambda.size() == 3*nc);

    // λ, getStanceLegs() sırasıyla (artan bacak indeksi) yığılı: k. yere basan bacak -> satır 3k
    Eigen::VectorXd lambdaDesStack(3*nc);
    int k = 0;
    for(int i = 0; i < ContactModel::nLeg; i++) {
        if(contacts->isStance(i)) {
            lambdaDesStack.segment<3>(3*k) = lambdaDes[i];
            k++;
        }
    }
    assert(k == nc);

    TK::At = Alambda;                       // Aλ x = λ_des - bλ
    TK::bt = lambdaDesStack - blambda;
}
