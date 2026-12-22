#ifndef FOOTSWIINGTRAJECTORY_HPP
#define FOOTSWIINGTRAJECTORY_HPP

#include <eigen3/Eigen/Dense>
#include "legged_trajectory/GaitScheduler.hpp"

class PolynomialSwingTrajectory {
    private:
        Gait* gait;
        Eigen::Vector3d Pf, Vf, Af;
        Eigen::Vector3d trajX, trajY, trajZ;
        double t, tSwing;   // tSwing: swing period of the leg, read from the gait in footStepPlanner()

        Eigen::Vector3d FuncPoly5th(double RealTime, double t_start, double t_end, double Z0, double dZ0, double ddZ0, double Ze, double dZe, double ddZe);

    public:
        PolynomialSwingTrajectory(Gait* _gait) : gait(_gait) {}
        // 6th order polynomial from Z0 to Ze over [t_start, t_end] that passes through Fh at mid time. Returns (pos, vel, acc).
        // Uses no member: can be called without an object (the MPC evaluates swing heights with it).
        static Eigen::Vector3d FuncPoly6th(double RealTime, double t_start, double t_end, double Z0, double dZ0, double ddZ0, double Ze, double dZe, double ddZe, double Fh);
        void footStepPlanner(int leg, double phaseSwg, Eigen::Vector3d p0, Eigen::Vector3d pf, double Fh);
        Eigen::Vector3d getFootPos() const { return Pf; }
        Eigen::Vector3d getFootVel() const { return Vf; }
        Eigen::Vector3d getFootAcc() const { return Af; }
        double getTime() const { return t; }
};

class CycloidSwingTrajectory {
    private:
        Gait* gait;
        Eigen::Vector3d Pf, Vf, Af;
        Eigen::Vector3d trajX, trajY, trajZ;
        double t, tSwing;   // tSwing: swing period of the leg, read from the gait in footStepPlanner()

        double cycloidXYPos(double pStart, double pEnd, double phase);
        double cycloidXYVel(double pStart, double pEnd, double phase);
        double cycloidZPos(double pStart, double h, double phase);
        double cycloidZVel(double h, double phase);

    public:
        CycloidSwingTrajectory(Gait* _gait) : gait(_gait) {}
        void footStepPlanner(int leg, double phaseSwg, Eigen::Vector3d p0, Eigen::Vector3d pf, double Fh);
        Eigen::Vector3d getFootPos() const { return Pf; }
        Eigen::Vector3d getFootVel() const { return Vf; }
        Eigen::Vector3d getFootAcc() const { return Af; }
        double getTime() const { return t; }
};

class BezierSwingTrajectory {
    private:
        Gait* gait;
        Eigen::Vector3d Pf, Vf, Af;
        Eigen::Vector3d trajX, trajY, trajZ;
        double t, tSwing;   // tSwing: swing period of the leg, read from the gait in footStepPlanner()

        double cubicBezier(double pStart, double pEnd, double phase);
        double cubicBezierFirstDerivative(double pStart, double pEnd, double phase, double tSwing);
        double cubicBezierSecondDerivative(double pStart, double h, double phase, double tSwing);

    public:
        BezierSwingTrajectory(Gait* _gait) : gait(_gait) {}
        void footStepPlanner(int leg, double phaseSwg, Eigen::Vector3d p0, Eigen::Vector3d pf, double Fh);
        Eigen::Vector3d getFootPos() const { return Pf; }
        Eigen::Vector3d getFootVel() const { return Vf; }
        Eigen::Vector3d getFootAcc() const { return Af; }
        double getTime() const { return t; }
};

#endif