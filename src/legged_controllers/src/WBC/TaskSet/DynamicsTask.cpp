#include "legged_controllers/WBC/TaskSet/DynamicsTask.hpp"

DynamicsTask::DynamicsTask(RigidBodyModel<double>* _rigidBodyModel, ContactModel* _contacts)
    : Task({nu, nVar}, "DynamicsTask"), rbModel(_rigidBodyModel), contacts(_contacts) {
    S = Eigen::MatrixXd::Zero(nTau, nu);
    S.rightCols(nTau).setIdentity();

    M = Eigen::MatrixXd::Zero(nu, nu);
    h = Eigen::VectorXd::Zero(nu);

    // At = [M  -S^T  -J^T]: -S^T bloğu sabit, M ve J^T her döngüde güncellenir
    TK::At = Eigen::MatrixXd::Zero(nu, nVar);
    TK::At.middleCols(nu, nTau) = -S.transpose();
    TK::bt = Eigen::VectorXd::Zero(nu);

    TK::Wt = Eigen::MatrixXd::Identity(nu, nu);
}

void DynamicsTask::calcTaskEquality() {
    M = rbModel->getMassMatrix(TK::genCoord);
    h = rbModel->getNonlinearities(TK::genCoord, TK::genVel);

    // M du - S^T tau - J^T f = -h
    // J: dört bacağın dünya çerçevesindeki ayak Jacobian'ları (12 x 18). Havadaki bacağın kuvveti
    // ContactTask'taki f_i = 0 eşitliği ile sıfırlanır; burada sütunları her zaman doludur.
    TK::At.leftCols(nu) = M;
    for(int i = 0; i < ContactModel::nLeg; i++) {
        TK::At.middleCols(nu + nTau + 3*i, 3) = -contacts->getLegContactJac(i).transpose();
    }
    TK::bt = -h;
}
