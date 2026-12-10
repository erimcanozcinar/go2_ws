#ifndef TASK_HPP
#define TASK_HPP

#include <cassert>
#include <string>
#include <vector>
#include "Eigen/Dense"
#include "legged_common/kinematics.hpp"
#include "legged_estimator/StateEstimator.hpp"
#include "legged_common/DataTypes.hpp"
#include "legged_controllers/WBC/QP/Level.hpp"

#define TK Task

// Bir WBC görevi (Bellicoso 2016, denklem 8):
//     A x - b = w                (eşitlik:     At, bt)
//     lb - v <= D x <= ub + v    (eşitsizlik:  Dt, lbt, ubt)
// İkisinden biri boş (0 satır) olabilir. taskDim = {eşitlik satır sayısı, QP değişken sayısı}.
// updateTask() sırası: calcTask -> calcTaskEquality -> calcTaskInequality (hepsinin varsayılanı boş).
// Sadece eşitsizlik içeren bir görev taskDim[0] = 0 verir ve calcTaskInequality()'yi override eder.
class Task {
public:
    Task(std::vector<int> _taskDim, std::string _name) : name(_name), taskDim(_taskDim) {
        const int nVar = (taskDim.size() > 1) ? taskDim[1] : 0;
        At = Eigen::MatrixXd::Zero(0, nVar);
        bt = Eigen::VectorXd::Zero(0);
        Dt = Eigen::MatrixXd::Zero(0, nVar);
        lbt = Eigen::VectorXd::Zero(0);
        ubt = Eigen::VectorXd::Zero(0);
    }
    virtual ~Task() {}

    void setGenCoord(const Eigen::VectorXd& _genCoord) {genCoord = _genCoord;}
    void setGenVel(const Eigen::VectorXd& _genVel) {genVel = _genVel;}
    const Eigen::MatrixXd& getTaskEqualityMatrix() const {return At;}
    const Eigen::VectorXd& getTaskEqualityVector() const {return bt;}
    const Eigen::MatrixXd& getTaskInequalityMatrix() const {return Dt;}
    const Eigen::VectorXd& getTaskLowerBound() const {return lbt;}
    const Eigen::VectorXd& getTaskUpperBound() const {return ubt;}
    bool hasEquality() const {return At.rows() > 0;}
    bool hasInequality() const {return Dt.rows() > 0;}
    Eigen::MatrixXd getTaskWeight() {return Wt;}
    Eigen::MatrixXd getTaskJacobian() {return Jt;}
    Eigen::MatrixXd getTaskJacobianDot() {return dJt;}
    Eigen::VectorXd getDesiredVel() {return dx_des;}
    Eigen::VectorXd getDesiredAcc() {return ddx_des;}
    std::string getName() {return name;}
    std::vector<int> getTaskDim() {return taskDim;}

    // Görevi HQP seviyesine çevirir
    Level toLevel() const {return {At, bt, Dt, lbt, ubt, name};}
    // Örtük dönüşüm: Level L = *task;  hqp->addLevel(*task);  *t1 * w + *t2
    operator Level() const {return toLevel();}
    void updateTask(const Eigen::VectorXd& x_ref, const Eigen::VectorXd& dx_ref, 
        const Eigen::VectorXd& ddx_ref) {
        calcTask(x_ref, dx_ref, ddx_ref);
        calcTaskEquality();
        calcTaskInequality();
    }

protected:
    // Görev referansı: dx_des, ddx_des (PD, LQR vb.)
    virtual void calcTask(const Eigen::VectorXd& /*x_ref*/, const Eigen::VectorXd& /*dx_ref*/,
        const Eigen::VectorXd& /*ddx_ref*/) {}
    // Eşitlik kısmı: At, bt
    virtual void calcTaskEquality() {}
    // Eşitsizlik kısmı: Dt, lbt, ubt (tek yönlü satırlar için ±qpOASES::INFTY)
    virtual void calcTaskInequality() {}

    std::string name;
    std::vector<int> taskDim;
    int dof = 18;   // Go2: 6 (yüzen taban) + 12 eklem
    Eigen::MatrixXd At, Wt, Jt, dJt;
    Eigen::VectorXd bt;
    Eigen::MatrixXd Dt;
    Eigen::VectorXd lbt, ubt;
    Eigen::VectorXd genCoord, genVel;
    Eigen::VectorXd dx_des, ddx_des;
};

// ---------------------------------------------------------------------------
// Görev / seviye birleştirme operatörleri
//
// Operatörler Level üzerinde tanımlı serbest fonksiyonlardır. Task -> Level örtük dönüşümü
// (operator Level) sayesinde Task ile de doğrudan çalışırlar:
//     Level L1 = *_jointTorqueTask;                          // tek görev
//     Level L2 = *_basePosTask * w + *_baseOriTask;          // ağırlıklı, aynı seviye
//     Level L3 = *_baseOriTask * Eigen::VectorXd(wRpy);      // satır bazlı ağırlık
// Not: _basePosTask bir pointer (Task*) olduğu için başına '*' gerekir; C++'ta pointer ve
// double için operatör aşırı yüklenemez.
//
// operator+ : satırları alt alta ekler (aynı seviyede birden fazla görev)
// operator* : sadece eşitlik kısmını (A, b) ölçekler, maliyet w^2 ||A x - b||^2 olur.
//             Eşitsizlik kısmı (D, lb, ub) ölçeklenmez; ±qpOASES::INFTY sınırları bozulmasın.
// ---------------------------------------------------------------------------
namespace level_detail {
// 0 satırlı tarafı atlar (Eigen'in << operatörü boş bloklarla sorun çıkarabilir)
inline Eigen::MatrixXd vstack(const Eigen::MatrixXd& m1, const Eigen::MatrixXd& m2) {
    if(m1.rows() == 0) return m2;
    if(m2.rows() == 0) return m1;
    assert(m1.cols() == m2.cols());
    Eigen::MatrixXd m(m1.rows() + m2.rows(), m1.cols());
    m << m1, m2;
    return m;
}
inline Eigen::VectorXd vcat(const Eigen::VectorXd& v1, const Eigen::VectorXd& v2) {
    if(v1.size() == 0) return v2;
    if(v2.size() == 0) return v1;
    Eigen::VectorXd v(v1.size() + v2.size());
    v << v1, v2;
    return v;
}
}

inline Level operator+(const Level& l, const Level& r) {
    using namespace level_detail;
    return {vstack(l.A, r.A), vcat(l.b, r.b), vstack(l.D, r.D), vcat(l.lb, r.lb), vcat(l.ub, r.ub),
            l.name + "+" + r.name};
}

inline Level operator*(const Level& l, double w) {
    return {w*l.A, w*l.b, l.D, l.lb, l.ub, l.name};
}

inline Level operator*(double w, const Level& l) {
    return l*w;
}

// Satır bazlı ağırlık (w.size() == A.rows())
inline Level operator*(const Level& l, const Eigen::VectorXd& w) {
    assert(w.size() == l.A.rows());
    return {w.asDiagonal()*l.A, w.cwiseProduct(l.b), l.D, l.lb, l.ub, l.name};
}

#endif