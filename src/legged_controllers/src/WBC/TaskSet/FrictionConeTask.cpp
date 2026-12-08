#include "legged_controllers/WBC/TaskSet/FrictionConeTask.hpp"

#include <cassert>
#include <qpOASES.hpp>

namespace {
// Sınırı kaydırır, ±INFTY değerlerini korur
inline double shifted(double bnd, double shift) {
    if(bnd >= qpOASES::INFTY) return qpOASES::INFTY;
    if(bnd <= -qpOASES::INFTY) return -qpOASES::INFTY;
    return bnd - shift;
}
}

FrictionConeTask::FrictionConeTask(DynamicsTask* _dynamicsTask, ContactModel* _contacts, double _mu)
    : Task({0, nVar}, "FrictionConeTask"), dyn(_dynamicsTask), contacts(_contacts),
      mu(_mu), fMin(0.0), fMax(qpOASES::INFTY) {
    assert(mu > 0.0);
    updateConeMatrix();

    // Satır sayısı sabit (4 bacak x 5): kontak değişse de HQP boyutu değişmez, qpOASES hotstart yapabilir
    const int nRow = nRowLeg*ContactModel::nLeg;
    TK::Dt  = Eigen::MatrixXd::Zero(nRow, nVar);
    TK::lbt = Eigen::VectorXd::Constant(nRow, -qpOASES::INFTY);
    TK::ubt = Eigen::VectorXd::Constant(nRow,  qpOASES::INFTY);
}

void FrictionConeTask::setFrictionCoefficient(double _mu) {
    assert(_mu > 0.0);
    mu = _mu;
    updateConeMatrix();
}

void FrictionConeTask::setTerrainNormal(const Eigen::Vector3d& _n) {
    assert(_n.norm() > 1e-6);
    n = _n.normalized();
    updateConeMatrix();
}

void FrictionConeTask::setNormalForceLimits(double _fMin, double _fMax) {
    assert(_fMin <= _fMax);
    fMin = _fMin;
    fMax = _fMax;
    updateConeMatrix();
}

void FrictionConeTask::updateConeMatrix() {
    // h: dünya x ekseninin zemin düzlemine izdüşümü, l = n x h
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
    const int nc = contacts->getNumContacts();
    const Eigen::MatrixXd& Alambda = dyn->getForceMap();    // 3nc x 30
    const Eigen::VectorXd& blambda = dyn->getForceBias();   // 3nc
    assert(Alambda.rows() == 3*nc && blambda.size() == 3*nc);

    // Bacak i -> satır bloğu 5i (sabit). λ ise sadece yerdeki bacaklar için,
    // getStanceLegs() sırasıyla (artan bacak indeksi) yığılı: k. yere basan bacak -> λ satırı 3k
    int k = 0;
    for(int i = 0; i < ContactModel::nLeg; i++) {
        auto D  = TK::Dt.middleRows(nRowLeg*i, nRowLeg);
        auto lb = TK::lbt.segment(nRowLeg*i, nRowLeg);
        auto ub = TK::ubt.segment(nRowLeg*i, nRowLeg);

        if(contacts->isStance(i)) {
            D.noalias() = C*Alambda.middleRows(3*k, 3);
            const Eigen::Matrix<double, nRowLeg, 1> Cb = C*blambda.segment<3>(3*k);
            for(int r = 0; r < nRowLeg; r++) {
                lb(r) = shifted(lbLeg(r), Cb(r));
                ub(r) = shifted(ubLeg(r), Cb(r));
            }
            k++;
        } else {
            // Havadaki bacak: etkisiz satır (-INF <= 0 <= INF her zaman sağlanır)
            D.setZero();
            lb.setConstant(-qpOASES::INFTY);
            ub.setConstant( qpOASES::INFTY);
        }
    }
    assert(k == nc);
}
