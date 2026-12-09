#include "legged_controllers/WBC/QP/HierarchicalQP.hpp"

HierarchicalQP::HierarchicalQP(int _nVar) : nVar(_nVar) {
    x = Eigen::VectorXd::Zero(nVar);
}

int HierarchicalQP::solve() {
    const size_t nTask = levels.size();
    if(solvers.size() < nTask) solvers.resize(nTask);
    slacks.assign(nTask, Eigen::VectorXd());

    Eigen::VectorXd xs = Eigen::VectorXd::Zero(nVar);
    Eigen::MatrixXd Z = Eigen::MatrixXd::Identity(nVar, nVar);

    // Üst seviyelerin v* ile gevşetilmiş eşitsizlikleri: lbAcc <= Dacc x <= ubAcc
    Eigen::MatrixXd Dacc(0, nVar);
    Eigen::VectorXd lbAcc(0), ubAcc(0);

    int failed = -1;
    size_t i = 0;
    for(; i < nTask; i++) {
        // Serbestlik kalmadıysa alt seviyeler etkisiz
        if(Z.cols() == 0) break;

        const Level& T = levels[i];
        const int nz = static_cast<int>(Z.cols());
        const int nA = static_cast<int>(T.A.rows());
        const int m = static_cast<int>(T.D.rows());
        const int nPrev = static_cast<int>(Dacc.rows());

        if(nA == 0 && m == 0) { slacks[i] = Eigen::VectorXd(0); continue; }

        const int nV = nz + m;         // ξ = [z; v]
        const int nC = 2*m + nPrev;

        // Maliyet: 1/2 ||A Z z - r||^2 + 1/2 ||v||^2
        Eigen::MatrixXd Az = T.A*Z;
        Eigen::VectorXd r = T.b - T.A*xs;
        RowMajorMatrix H = RowMajorMatrix::Zero(nV, nV);
        H.topLeftCorner(nz, nz) = Az.transpose()*Az + eps*Eigen::MatrixXd::Identity(nz, nz);
        H.bottomRightCorner(m, m).setIdentity();
        Eigen::VectorXd g = Eigen::VectorXd::Zero(nV);
        g.head(nz) = -Az.transpose()*r;

        // Değişken sınırları: z serbest, v >= 0
        Eigen::VectorXd lbx(nV), ubx(nV);
        lbx.head(nz).setConstant(-qpOASES::INFTY);
        lbx.tail(m).setZero();
        ubx.setConstant(qpOASES::INFTY);

        // Kısıtlar
        RowMajorMatrix Aqp = RowMajorMatrix::Zero(nC, nV);
        Eigen::VectorXd lbA(nC), ubA(nC);
        if(m > 0) {
            Eigen::MatrixXd Dz = T.D*Z;
            Eigen::VectorXd Dx = T.D*xs;
            //  D Z z - v <= ub - D x*
            Aqp.block(0, 0, m, nz) = Dz;
            Aqp.block(0, nz, m, m) = -Eigen::MatrixXd::Identity(m, m);
            lbA.head(m).setConstant(-qpOASES::INFTY);
            ubA.head(m) = shiftBound(T.ub, Dx);
            //  D Z z + v >= lb - D x*
            Aqp.block(m, 0, m, nz) = Dz;
            Aqp.block(m, nz, m, m) = Eigen::MatrixXd::Identity(m, m);
            lbA.segment(m, m) = shiftBound(T.lb, Dx);
            ubA.segment(m, m).setConstant(qpOASES::INFTY);
        }
        if(nPrev > 0) {
            // Üst seviye eşitsizlikleri (v* ile gevşetilmiş, sert)
            Eigen::VectorXd Dx = Dacc*xs;
            Aqp.block(2*m, 0, nPrev, nz) = Dacc*Z;
            lbA.tail(nPrev) = shiftBound(lbAcc, Dx);
            ubA.tail(nPrev) = shiftBound(ubAcc, Dx);
        }

        Eigen::VectorXd xi;
        if(!solveLevel(i, H, g, Aqp, lbx, ubx, lbA, ubA, xi)) {
            failed = static_cast<int>(i);
            break;
        }
        xs += Z*xi.head(nz);

        if(m > 0) {
            // Gerçek ihlal ile birlikte alınır; böylece alt seviyelerde z = 0 her zaman
            // olurlu kalır (qpOASES toleranslarından kaynaklı infeasibility önlenir)
            Eigen::VectorXd v = xi.tail(m).cwiseMax(violation(T.D, T.lb, T.ub, xs));
            slacks[i] = v;

            Eigen::VectorXd lbRelax = T.lb - v, ubRelax = T.ub + v;
            for(int k = 0; k < m; k++) {
                if(T.lb(k) <= -qpOASES::INFTY) lbRelax(k) = -qpOASES::INFTY;
                if(T.ub(k) >= qpOASES::INFTY) ubRelax(k) = qpOASES::INFTY;
            }
            Dacc.conservativeResize(nPrev + m, Eigen::NoChange);
            Dacc.bottomRows(m) = T.D;
            lbAcc.conservativeResize(nPrev + m);
            lbAcc.tail(m) = lbRelax;
            ubAcc.conservativeResize(nPrev + m);
            ubAcc.tail(m) = ubRelax;
        } else {
            slacks[i] = Eigen::VectorXd(0);
        }

        // Bu seviyenin eşitliğini koruyan null-space: Z_i = Z_{i-1} * null(A_i Z_{i-1})  (denklem 12)
        if(nA > 0) {
            Eigen::JacobiSVD<Eigen::MatrixXd> svd(Az, Eigen::ComputeFullV);
            svd.setThreshold(rankTol);
            int rank = static_cast<int>(svd.rank());
            Z = Z*svd.matrixV().rightCols(nz - rank);
        }
    }

    // Çözülemeyen / etkisiz kalan seviyelerin slack'i: mevcut çözümdeki ihlal
    for(; i < nTask; i++) {
        const Level& T = levels[i];
        slacks[i] = (T.D.rows() > 0) ? violation(T.D, T.lb, T.ub, xs) : Eigen::VectorXd(0);
    }

    // İlk seviye çözülemezse önceki döngünün çözümü korunur
    if(failed != 0) x = xs;
    return failed;
}

bool HierarchicalQP::solveLevel(size_t level, const RowMajorMatrix& H, const Eigen::VectorXd& g,
                                const RowMajorMatrix& Aqp, const Eigen::VectorXd& lbx, const Eigen::VectorXd& ubx,
                                const Eigen::VectorXd& lbA, const Eigen::VectorXd& ubA, Eigen::VectorXd& xi) {
    const int nV = static_cast<int>(H.rows());
    const int nC = static_cast<int>(Aqp.rows());
    Solver& s = solvers[level];

    // Değişken veya kısıt sayısı değişirse çözücü yeniden oluşturulur
    if(!s.qp || s.nV != nV || s.nC != nC) {
        s.qp = std::make_unique<qpOASES::SQProblem>(nV, nC);
        qpOASES::Options options;
        options.printLevel = qpOASES::PL_NONE;
        options.enableRegularisation = qpOASES::BT_TRUE;
        s.qp->setOptions(options);
        s.nV = nV;
        s.nC = nC;
        s.init = false;
    }

    const double* Aptr = (nC > 0) ? Aqp.data() : nullptr;
    const double* lbAptr = (nC > 0) ? lbA.data() : nullptr;
    const double* ubAptr = (nC > 0) ? ubA.data() : nullptr;

    qpOASES::returnValue ret = qpOASES::RET_QP_NOT_SOLVED;
    int nWSR = maxWSR;  // qpOASES bu değişkeni kullanılan iterasyon sayısıyla günceller
    if(s.init) {
        ret = s.qp->hotstart(H.data(), g.data(), Aptr, lbx.data(), ubx.data(), lbAptr, ubAptr, nWSR);
    }
    if(ret != qpOASES::SUCCESSFUL_RETURN) {
        // Hotstart başarısızsa sıfırdan başlat
        s.qp->reset();
        nWSR = maxWSR;
        ret = s.qp->init(H.data(), g.data(), Aptr, lbx.data(), ubx.data(), lbAptr, ubAptr, nWSR);
    }
    if(ret != qpOASES::SUCCESSFUL_RETURN) {
        s.init = false;
        return false;
    }
    s.init = true;

    xi.resize(nV);
    s.qp->getPrimalSolution(xi.data());
    return true;
}

Eigen::VectorXd HierarchicalQP::violation(const Eigen::MatrixXd& D, const Eigen::VectorXd& lb,
                                          const Eigen::VectorXd& ub, const Eigen::VectorXd& x) {
    Eigen::VectorXd Dx = D*x;
    return (Dx - ub).cwiseMax(lb - Dx).cwiseMax(0.0);
}

Eigen::VectorXd HierarchicalQP::shiftBound(const Eigen::VectorXd& bnd, const Eigen::VectorXd& Dx) {
    Eigen::VectorXd out(bnd.size());
    for(int k = 0; k < bnd.size(); k++) {
        if(bnd(k) >= qpOASES::INFTY) out(k) = qpOASES::INFTY;
        else if(bnd(k) <= -qpOASES::INFTY) out(k) = -qpOASES::INFTY;
        else out(k) = bnd(k) - Dx(k);
    }
    return out;
}
