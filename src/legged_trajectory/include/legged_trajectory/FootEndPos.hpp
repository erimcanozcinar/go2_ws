#ifndef FOOTENDPOS_HPP
#define FOOTENDPOS_HPP

#include <array>

#include "eigen3/Eigen/Dense"
#include "legged_common/kinematics.hpp"
#include "legged_common/DataTypes.hpp"
#include "legged_trajectory/GaitScheduler.hpp"


class FootEndPos {
    public:
        FootEndPos(Robot<double>* _robot, Gait* _gait, EstimatorData* _est);

        void calcStride(int leg, Eigen::Vector3d cmdVel, double phase);
        double getFootHeight() const { return Fh; }
        Eigen::Vector3d getStrideLength() const { return Str; }
        // Height of the estimated ground plane at the world point (x, y)
        double getGroundHeight(double x, double y) const;
    private:
        Robot<double>* robot;
        Gait* gait;
        EstimatorData* est;

        Eigen::Vector3d Str;
        double Fh = 0.08;

        std::array<double, 4> feetRadius, feetInitAngle;   // nominal foothold in body frame, polar (leg order: RF, LF, RB, LB)
};

#endif
