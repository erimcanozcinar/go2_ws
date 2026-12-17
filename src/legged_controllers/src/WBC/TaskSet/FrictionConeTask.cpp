#include "legged_controllers/WBC/TaskSet/FrictionConeTask.hpp"

#include <cassert>
#include <qpOASES.hpp>

FrictionConeTask::FrictionConeTask(ContactModel* _contacts, double _mu)
    : Task({0, nVar}, "FrictionConeTask"), contacts(_contacts),
      mu(_mu), fMin(0.0), fMax(158.6) {
    assert(mu > 0.0);
    updateConeMatrix();

    // Satır sayısı sabit (4 bacak x 5): kontak değişse de HQP boyutu değişmez, qpOASES hotstart yapabilir
    const int nRow = nRowLeg*ContactModel::nLeg;
    TK::Dt  = Eigen::MatrixXd::Zero(nRow, nVar);
    TK::lbt = Eigen::VectorXd::Constant(nRow, -qpOASES::INFTY);
    TK::ubt = Eigen::VectorXd::Constant(nRow,  qpOASES::INFTY);
}

void FrictionConeTask::setTerrainNormal(const Eigen::Vector3d& _n) {
    assert(_n.norm() > 1e-6);
    n = _n.normalized();
    updateConeMatrix();
}

void FrictionConeTask::updateConeMatrix() {
    // h: dünya x ekseninin zemin düzlemine izdüşümü, l = n x h, n = z, h = x, l = y (dünya çerçevesi)
    Eigen::Vector3d h = Eigen::Vector3d::UnitX() - n.x()*n;
    if(h.norm() < 1e-6) h = Eigen::Vector3d::UnitY() - n.y()*n;
    h.normalize();
    const Eigen::Vector3d l = n.cross(h);

    C.row(0) = ( h - mu*n).transpose();
    C.row(1) = (-h - mu*n).transpose();
    C.row(2) = ( l - mu*n).transpose();
    C.row(3) = (-l - mu*n).transpose();
    C.row(4) = n.transpose();

    lbLeg << -qpOASES::INFTY, -qpOASES::INFTY, -qpOASES::INFTY, -qpOASES::INFTY, fMin;
    ubLeg << 0.0, 0.0, 0.0, 0.0, fMax;
}

void FrictionConeTask::calcTaskInequality() {
    // Bacak i -> satır bloğu 5i (sabit), kuvvet sütunları 30 + 3i:  lbLeg <= C f_i <= ubLeg
    for(int i = 0; i < ContactModel::nLeg; i++) {
        auto D  = TK::Dt.block(nRowLeg*i, nu + nTau + 3*i, nRowLeg, 3);
        auto lb = TK::lbt.segment(nRowLeg*i, nRowLeg);
        auto ub = TK::ubt.segment(nRowLeg*i, nRowLeg);

        if(contacts->isStance(i)) {
            D = C;
            lb = lbLeg;
            ub = ubLeg;
        } else {
            // Havadaki bacak: etkisiz satır (-INF <= 0 <= INF her zaman sağlanır); f_i = 0 ContactTask'ta
            D.setZero();
            lb.setConstant(-qpOASES::INFTY);
            ub.setConstant( qpOASES::INFTY);
        }
    }
}
