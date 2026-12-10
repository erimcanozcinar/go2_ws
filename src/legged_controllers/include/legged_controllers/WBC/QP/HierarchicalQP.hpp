#ifndef HIERARCHICAL_QP_HPP
#define HIERARCHICAL_QP_HPP

#include <cassert>
#include <memory>
#include <vector>
#include "Eigen/Dense"
#include <qpOASES.hpp>
#include "legged_controllers/WBC/QP/Level.hpp"

// Hiyerarşik QP (Bellicoso 2016, "Perception-less Terrain Adaptation...", denklem 8-12)
//
// Her görev (seviye) bir eşitlik ve/veya eşitsizlik kümesidir:
//     T_i :  A_i x - b_i = w_i
//            lb_i - v_i <= D_i x <= ub_i + v_i,   v_i >= 0
// Seviyeler katı öncelik sırasıyla çözülür. i. seviyede:
//     x = x* + Z z,   Z = null([A_1; ...; A_{i-1}])
//     min_{z,v}  1/2 ||A_i (x* + Z z) - b_i||^2 + 1/2 ||v||^2
//     s.t.       lb_i - v <= D_i (x* + Z z) <= ub_i + v,   v >= 0
//                lb_j - v_j* <= D_j (x* + Z z) <= ub_j + v_j*   (j < i, üst seviyeler)
// Üst seviyelerin eşitlikleri null-space ile, eşitsizlikleri ise o seviyede bulunan
// optimum slack (v_j*) kadar gevşetilmiş sert kısıt olarak korunur. Böylece eşitsizlik
// görevleri de öncelik sırasına girer ve çelişki durumunda QP çözümsüz kalmaz,
// en düşük öncelikli kısıt en az ihlalle sağlanır.
class HierarchicalQP {
    public:
    using RowMajorMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

    explicit HierarchicalQP(int _nVar);
    ~HierarchicalQP() = default;

    void clearLevels() { levels.clear(); }

    // Seviye ekler (eklenme sırası = öncelik sırası, 0 en yüksek).
    // Görevlerden: addLevel(*task)  veya  addLevel(*t1 * w1 + *t2 * w2)  (bkz. Task.hpp)
    void addLevel(const Level& _level) {
        assert(_level.A.rows() == _level.b.size());
        assert(_level.D.rows() == _level.lb.size() && _level.D.rows() == _level.ub.size());
        assert(_level.A.rows() == 0 || _level.A.cols() == nVar);
        assert(_level.D.rows() == 0 || _level.D.cols() == nVar);
        levels.push_back(_level);
        // 0 satırlı kısımların sütun sayısını nVar'a sabitle (solve() içindeki çarpımlar için)
        if(levels.back().A.rows() == 0) levels.back().A.resize(0, nVar);
        if(levels.back().D.rows() == 0) levels.back().D.resize(0, nVar);
    }

    // Başarısız olan ilk seviyenin indeksini döndürür, hepsi çözülürse -1
    // (Slack sayesinde normalde başarısızlık olmaz; sadece qpOASES sayısal hata verirse.)
    int solve();
    const Eigen::VectorXd& getSolution() const { return x; }

    // Seviyenin eşitsizlik slack'i (D_i satır sayısı kadar). 0'dan büyük eleman,
    // o kısıtın üst seviyeler yüzünden ihlal edildiğini gösterir.
    const Eigen::VectorXd& getSlack(size_t level) const { assert(level < slacks.size()); return slacks[level]; }
    double getSlackNorm(size_t level) const { return getSlack(level).norm(); }
    size_t getNumLevels() const { return levels.size(); }
    const std::string& getLevelName(size_t level) const { assert(level < levels.size()); return levels[level].name; }

    void setRegularization(double _eps) { eps = _eps; }
    void setRankTolerance(double _tol) { rankTol = _tol; }
    // qpOASES'in seviye başına izin verilen en fazla aktif küme değişikliği (nWSR)
    void setMaxWorkingSetRecalculations(int _n) { assert(_n > 0); maxWSR = _n; }

    private:
    struct Solver {
        std::unique_ptr<qpOASES::SQProblem> qp;
        int nV = -1;
        int nC = -1;
        bool init = false;
    };

    bool solveLevel(size_t level, const RowMajorMatrix& H, const Eigen::VectorXd& g,
                    const RowMajorMatrix& Aqp, const Eigen::VectorXd& lbx, const Eigen::VectorXd& ubx,
                    const Eigen::VectorXd& lbA, const Eigen::VectorXd& ubA, Eigen::VectorXd& xi);
    // max(0, D x - ub, lb - D x)
    static Eigen::VectorXd violation(const Eigen::MatrixXd& D, const Eigen::VectorXd& lb,
                                     const Eigen::VectorXd& ub, const Eigen::VectorXd& x);
    // Sınırı D x kadar kaydırır, ±INFTY değerlerini korur
    static Eigen::VectorXd shiftBound(const Eigen::VectorXd& bnd, const Eigen::VectorXd& Dx);

    int nVar;
    double eps = 1e-8;
    double rankTol = 1e-9;
    int maxWSR = 250;

    std::vector<Level> levels;
    std::vector<Eigen::VectorXd> slacks;
    std::vector<Solver> solvers;

    Eigen::VectorXd x;
};

#endif
