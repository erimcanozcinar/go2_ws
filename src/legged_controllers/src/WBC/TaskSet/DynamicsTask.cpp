#include "legged_controllers/WBC/TaskSet/DynamicsTask.hpp"

DynamicsTask::DynamicsTask(RigidBodyModel<double>* _rigidBodyModel, ContactModel* _contacts)
    : Task({nu, nVar}, "DynamicsTask"), rbModel(_rigidBodyModel), contacts(_contacts) {
    S = Eigen::MatrixXd::Zero(nTau, nu);
    S.rightCols(nTau).setIdentity();

    M = Eigen::MatrixXd::Zero(nu, nu);
    h = Eigen::VectorXd::Zero(nu);
    MS = Eigen::MatrixXd::Zero(nu, nVar);
    MS.rightCols(nTau) = -S.transpose();

    TK::Wt = Eigen::MatrixXd::Identity(nu, nu);
}

void DynamicsTask::calcTaskEquality() {
    M = rbModel->getMassMatrix(TK::genCoord);
    h = rbModel->getNonlinearities(TK::genCoord, TK::genVel);
    MS.leftCols(nu) = M;    // [M  -S^T]

    const int nc = contacts->getNumContacts();

    if(nc == 0) {
        // Uçuş fazı: izdüşüm yok, tam hareket denklemi
        Qu = Eigen::MatrixXd::Identity(nu, nu);
        Qc.resize(nu, 0);
        R.resize(0, 0);
        minPivot = 0.0;
    } else {
        // Jc^T = Q [R; 0],  Q = [Qc Qu] 
        Eigen::HouseholderQR<Eigen::MatrixXd> qr(contacts->getContactJac().transpose());   // 18 x 3nc
        const Eigen::MatrixXd Q = qr.householderQ();                                // 18 x 18
        Qc = Q.leftCols(3*nc);
        Qu = Q.rightCols(nu - 3*nc);
        R = qr.matrixQR().topLeftCorner(3*nc, 3*nc).triangularView<Eigen::Upper>();
        minPivot = R.diagonal().cwiseAbs().minCoeff();
    }

    // Qu^T [-M  S^T] x = Qu^T h
    TK::At.noalias() = -Qu.transpose()*MS;
    TK::bt.noalias() = Qu.transpose()*h;

    // λ = R^{-1} Qc^T ([M  -S^T] x + h)
    if(nc == 0) {
        Alambda.resize(0, nVar);
        blambda.resize(0);
    } else {
        const auto Rup = R.triangularView<Eigen::Upper>();
        Alambda = Rup.solve(Qc.transpose()*MS);
        blambda = Rup.solve(Qc.transpose()*h);
    }
}
