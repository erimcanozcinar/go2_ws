#include "legged_trajectory/FootSwingTrajectory.hpp"

void PolynomialSwingTrajectory::footStepPlanner(int leg, double phaseSwg, Eigen::Vector3d p0, Eigen::Vector3d pf, double Fh) {
    tSwing = gait->getSwingPeriod(leg);
    t = phaseSwg*tSwing;

    trajX = FuncPoly5th(t, 0, tSwing, p0(0), 0, 0, pf(0), 0, 0);
    trajY = FuncPoly5th(t, 0, tSwing, p0(1), 0, 0, pf(1), 0, 0);
    trajZ = FuncPoly6th(t, 0, tSwing, p0(2), 0, 0, pf(2), 0, 0, Fh);

    Pf << trajX(0), trajY(0), trajZ(0);
    Vf << trajX(1), trajY(1), trajZ(1);
    Af << trajX(2), trajY(2), trajZ(2);
}

Eigen::Vector3d PolynomialSwingTrajectory::FuncPoly5th(double RealTime, double t_start, double t_end, double Z0, double dZ0, double ddZ0, double Ze, double dZe, double ddZe) {
    double tw = t_end - t_start;
    double Rt = RealTime - t_start;
    double Pos, Vel, Acc;
    Eigen::Vector3d trajOut;

    double n0 = Z0;
    double n1 = dZ0;
    double n2 = ddZ0 / 2;
    double n3 = -(20 * Z0 - 20 * Ze + 12 * dZ0 * tw + 8 * dZe * tw + 3 * ddZ0 * pow(tw, 2) - ddZe * pow(tw, 2)) / (2 * pow(tw, 3));
    double n4 = (30 * Z0 - 30 * Ze + 16 * dZ0 * tw + 14 * dZe * tw + 3 * ddZ0 * pow(tw, 2) - 2 * ddZe * pow(tw, 2)) / (2 * pow(tw, 4));
    double n5 = -(12 * Z0 - 12 * Ze + 6 * dZ0 * tw + 6 * dZe * tw + ddZ0 * pow(tw, 2) - ddZe * pow(tw, 2)) / (2 * pow(tw, 5));

    if (RealTime >= t_start && RealTime <= t_end)
    {
        Pos = n0 + n1 * Rt + n2 * pow(Rt, 2) + n3 * pow(Rt, 3) + n4 * pow(Rt, 4) + n5 * pow(Rt, 5);
        Vel = n1 + 2 * n2 * Rt + 3 * n3 * pow(Rt, 2) + 4 * n4 * pow(Rt, 3) + 5 * n5 * pow(Rt, 4);
        Acc = 2 * n2 + 6 * n3 * Rt + 12 * n4 * pow(Rt, 2) + 20 * n5 * pow(Rt, 3);
    }
    else if (RealTime < t_start)
    {
        Pos = Z0;
        Vel = dZ0;
        Acc = ddZ0;
    }
    else if (RealTime > t_end)
    {
        Pos = Ze;
        Vel = dZe;
        Acc = ddZe;
    }
    trajOut << Pos, Vel, Acc;
    return trajOut;
}

Eigen::Vector3d PolynomialSwingTrajectory::FuncPoly6th(double RealTime, double t_start, double t_end, double Z0, double dZ0, double ddZ0, double Ze, double dZe, double ddZe, double Fh) {
    double tw = t_end - t_start;
    double Rt = RealTime - t_start;
    double Pos, Vel, Acc;
    Eigen::Vector3d trajOut;

    double n0 = Z0;
    double n1 = dZ0;
    double n2 = ddZ0 / 2;
    double n3 = -(84 * Z0 - 128 * Fh + 44 * Ze + 32 * dZ0 * tw - 12 * dZe * tw + 5 * ddZ0 * pow(tw, 2) + ddZe * pow(tw, 2)) / (2 * pow(tw, 3));
    double n4 = (222 * Z0 - 384 * Fh + 162 * Ze + 76 * dZ0 * tw - 46 * dZe * tw + 9 * ddZ0 * pow(tw, 2) + 4 * ddZe * pow(tw, 2)) / (2 * pow(tw, 4));
    double n5 = -(204 * Z0 - 384 * Fh + 180 * Ze + 66 * dZ0 * tw - 54 * dZe * tw + 7 * ddZ0 * pow(tw, 2) + 5 * ddZe * pow(tw, 2)) / (2 * pow(tw, 5));
    double n6 = (32 * Z0 - 64 * Fh + 32 * Ze + 10 * dZ0 * tw - 10 * dZe * tw + ddZ0 * pow(tw, 2) + ddZe * pow(tw, 2)) / pow(tw, 6);

    if (RealTime >= t_start && RealTime <= t_end)
    {
        Pos = n0 + n1 * Rt + n2 * pow(Rt, 2) + n3 * pow(Rt, 3) + n4 * pow(Rt, 4) + n5 * pow(Rt, 5) + n6 * pow(Rt, 6);
        Vel = n1 + 2 * n2 * Rt + 3 * n3 * pow(Rt, 2) + 4 * n4 * pow(Rt, 3) + 5 * n5 * pow(Rt, 4) + 6 * n6 * pow(Rt, 5);
        Acc = 2 * n2 + 6 * n3 * Rt + 12 * n4 * pow(Rt, 2) + 20 * n5 * pow(Rt, 3) + 30 * n6 * pow(Rt, 4);
    }
    else if (RealTime < t_start)
    {
        Pos = Z0;
        Vel = dZ0;
        Acc = ddZ0;
    }
    else if (RealTime > t_end)
    {
        Pos = Ze;
        Vel = dZe;
        Acc = ddZe;
    }
    trajOut << Pos, Vel, Acc;
    return trajOut;
}

// Cycloid Swing Trajectory
void CycloidSwingTrajectory::footStepPlanner(int leg, double phaseSwg, Eigen::Vector3d p0, Eigen::Vector3d pf, double Fh) {
    tSwing = gait->getSwingPeriod(leg);
    double pX = cycloidXYPos(p0(0), pf(0), phaseSwg);
    double pY = cycloidXYPos(p0(1), pf(1), phaseSwg);
    double pZ = cycloidZPos(0, Fh, phaseSwg);
    double vX = cycloidXYVel(p0(0), pf(0), phaseSwg);
    double vY = cycloidXYVel(p0(1), pf(1), phaseSwg);
    double vZ = cycloidZVel(Fh, phaseSwg);
    Pf << pX, pY, pZ;
    Vf << vX, vY, vZ;
    Af << 0, 0, 0;
}

double CycloidSwingTrajectory::cycloidXYPos(double pStart, double pEnd, double phase) {
    double phasePI = 2 * M_PI * phase;
    return (pEnd - pStart)*(phasePI - sin(phasePI))/(2*M_PI) + pStart;
}

double CycloidSwingTrajectory::cycloidXYVel(double pStart, double pEnd, double phase) {
    double phasePI = 2 * M_PI * phase;
    return (pEnd - pStart)*(1 - cos(phasePI)) / tSwing;
}

double CycloidSwingTrajectory::cycloidZPos(double pStart, double h, double phase) {
    double phasePI = 2 * M_PI * phase;
    return h*(1 - cos(phasePI))/2 + pStart;
}

double CycloidSwingTrajectory::cycloidZVel(double h, double phase) {
    double phasePI = 2 * M_PI * phase;
    return h*M_PI * sin(phasePI) / tSwing;
}

// Bezier Swing Trajectory
void BezierSwingTrajectory::footStepPlanner(int leg, double phaseSwg, Eigen::Vector3d p0, Eigen::Vector3d pf, double Fh) {
    tSwing = gait->getSwingPeriod(leg);
    double pX = cubicBezier(p0(0), pf(0), phaseSwg);
    double pY = cubicBezier(p0(1), pf(1), phaseSwg);
    double vX = cubicBezierFirstDerivative(p0(0), pf(0), phaseSwg, tSwing);
    double vY = cubicBezierFirstDerivative(p0(1), pf(1), phaseSwg, tSwing);
    double aX = cubicBezierSecondDerivative(p0(0), pf(0), phaseSwg, tSwing);
    double aY = cubicBezierSecondDerivative(p0(1), pf(1), phaseSwg, tSwing);

    double pZ, vZ, aZ;
    if(phaseSwg < 0.5) {
        pZ = cubicBezier(p0(2), p0(2)+Fh, phaseSwg*2);
        vZ = cubicBezierFirstDerivative(p0(2), p0(2)+Fh, phaseSwg*2, tSwing);
        aZ = cubicBezierSecondDerivative(p0(2), p0(2)+Fh, phaseSwg*2, tSwing);
    } else {
        pZ = cubicBezier(p0(2)+Fh, pf(2), phaseSwg*2-1);
        vZ = cubicBezierFirstDerivative(p0(2)+Fh, pf(2), phaseSwg*2-1, tSwing);
        aZ = cubicBezierSecondDerivative(p0(2)+Fh, pf(2), phaseSwg*2-1, tSwing);
    }

    Pf << pX, pY, pZ;
    Vf << vX, vY, vZ;
    Af << aX, aY, aZ;
}

double BezierSwingTrajectory::cubicBezier(double pStart, double pEnd, double phase) {
    double pDiff = pEnd - pStart;
    double bezier = pow(phase,3) + 3*(pow(phase,2)*(1-phase));
    return pStart + pDiff*bezier;
}

double BezierSwingTrajectory::cubicBezierFirstDerivative(double pStart, double pEnd, double phase, double tSwing) {
    double pDiff = pEnd - pStart;
    double bezier = 6*phase*(1-phase);
    return 2*pDiff*bezier/tSwing;
}

double BezierSwingTrajectory::cubicBezierSecondDerivative(double pStart, double pEnd, double phase, double tSwing) {
    double pDiff = pEnd - pStart;
    double bezier = 6 - 12*phase;
    return 4*pDiff*bezier/pow(tSwing, 2);
}

