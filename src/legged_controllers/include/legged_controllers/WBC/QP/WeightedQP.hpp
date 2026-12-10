#ifndef WEIGHTED_QP_HPP
#define WEIGHTED_QP_HPP

#include <memory>
#include <qpOASES.hpp>
#include "Eigen/Dense"
#include "legged_controllers/WBC/QP/Level.hpp"

// Tek QP:  min  1/2 x^T H x + g^T x
//          s.t. A_c x = b_c                 (kısıt seviyesinin eşitlikleri, sert)
//               lb_c <= D_c x <= ub_c       (kısıt seviyesinin eşitsizlikleri, sert)
// H = Σ A_i^T A_i + eps I,  g = -Σ A_i^T b_i  (ağırlıklı görev seviyesinden)
class WeightedQP {
public:
    using RowMajorMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

    explicit WeightedQP(int nVar, double eps = 1e-6, int maxWSR = 200);

    void setConstraints(const Level& c) { cons = c; }
    void setCost(const Level& t)        { cost = t; }
    void setRegularization(double e)    { eps = e; }

    // HierarchicalQP::solve() ile aynı dönüş: başarılıysa -1, başarısızsa başarısız seviyenin
    // indeksi. Tek QP olduğu için başarısızlıkta her zaman 0 döner (getSolution() önceki çözüm).
    int solve();
    const Eigen::VectorXd& getSolution() const { return x; }
    size_t getNumLevels() const { return 1; }
    std::string getLevelName(size_t /*level*/) const { return "WeightedQP[" + cons.name + " | " + cost.name + "]"; }
    // Ağırlıklı görev artığı ||A x - b|| (ayar yaparken hangi görevin feda edildiğini görmek için)
    double getCostResidual() const;

private:
    int nV;
    double eps;
    int maxWSR;
    Level cons, cost;
    Eigen::VectorXd x;
    std::unique_ptr<qpOASES::SQProblem> qp;
    int nCprev = -1;
};

#endif
