#include "legged_controllers/WBC/QP/WeightedQP.hpp"

WeightedQP::WeightedQP(int nVar, double eps_, int maxWSR_)
    : nV(nVar), eps(eps_), maxWSR(maxWSR_), x(Eigen::VectorXd::Zero(nVar)) {}

int WeightedQP::solve() {
    const int nEq = cons.A.rows();
    const int nIn = cons.D.rows();
    const int nC = nEq + nIn;

    // --- Maliyet ---
    RowMajorMatrix H = RowMajorMatrix::Identity(nV, nV) * eps;
    Eigen::VectorXd g = Eigen::VectorXd::Zero(nV);
    if(cost.A.rows() > 0) {
        H.noalias() += cost.A.transpose() * cost.A;
        g.noalias() -= cost.A.transpose() * cost.b;
    }

    // --- Sert kısıtlar: [A_c; D_c] ---
    RowMajorMatrix Aqp(nC, nV);
    Eigen::VectorXd lbA(nC), ubA(nC);
    if(nEq > 0) {
        Aqp.topRows(nEq) = cons.A;
        lbA.head(nEq) = cons.b;
        ubA.head(nEq) = cons.b;
    }
    if(nIn > 0) {
        Aqp.bottomRows(nIn) = cons.D;
        lbA.tail(nIn) = cons.lb;
        ubA.tail(nIn) = cons.ub;
    }

    // Kısıt sayısı değişirse (temas sayısı değişince ContactTask satırları değişir) yeniden kur
    if(!qp || nC != nCprev) {
        qp = std::make_unique<qpOASES::SQProblem>(nV, nC);
        qpOASES::Options opt;
        opt.setToMPC();
        opt.printLevel = qpOASES::PL_NONE;
        opt.enableRegularisation = qpOASES::BT_TRUE;
        qp->setOptions(opt);
        nCprev = -1;
    }

    const double* Ap  = nC > 0 ? Aqp.data() : nullptr;
    const double* lbp = nC > 0 ? lbA.data() : nullptr;
    const double* ubp = nC > 0 ? ubA.data() : nullptr;

    qpOASES::returnValue ret = qpOASES::RET_QP_NOT_SOLVED;
    int nWSR = maxWSR;
    if(nCprev == nC)
        ret = qp->hotstart(H.data(), g.data(), Ap, nullptr, nullptr, lbp, ubp, nWSR);
    if(ret != qpOASES::SUCCESSFUL_RETURN) {
        qp->reset();
        nWSR = maxWSR;
        ret = qp->init(H.data(), g.data(), Ap, nullptr, nullptr, lbp, ubp, nWSR);
    }
    nCprev = nC;
    if(ret != qpOASES::SUCCESSFUL_RETURN) return 0;   // tek seviye (0) başarısız; x bir önceki çözüm olarak kalır

    qp->getPrimalSolution(x.data());
    return -1;
}

double WeightedQP::getCostResidual() const {
    if(cost.A.rows() == 0) return 0.0;
    return (cost.A * x - cost.b).norm();
}
