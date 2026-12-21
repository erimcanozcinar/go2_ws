#include "legged_trajectory/FootEndPos.hpp"

#include <cmath>


FootEndPos::FootEndPos(Robot<double>* _robot, Gait* _gait, EstimatorData* _est) : robot(_robot), gait(_gait), est(_est) {
    Str = Eigen::Vector3d::Zero();

    const Eigen::Vector3d feetPosBody[4] = {robot->_RF.footFrameBody, robot->_LF.footFrameBody,
                                            robot->_RB.footFrameBody, robot->_LB.footFrameBody};
    for(int i = 0; i < 4; i++) {
        feetRadius[i] = sqrt(pow(feetPosBody[i](0), 2) + pow(feetPosBody[i](1), 2));
        feetInitAngle[i] = atan2(feetPosBody[i](1), feetPosBody[i](0));
    }
}

void FootEndPos::calcStride(int leg, Eigen::Vector3d cmdVel, double phase) {
    const double swingTime = gait->getSwingPeriod(leg);
    const double stanceTime = gait->getStancePeriod(leg);

    const Eigen::Vector2d vel = est->vWorld.head(2);
    const double yaw = est->rpy(2);
    const double dYaw = est->omegaWorld(2);
    const double height = est->pos(2) - getGroundHeight(est->pos(0), est->pos(1));   // body height above the ground

    Str(0) = vel(0)*(1.0 - phase)*swingTime + vel(0)*stanceTime/2 + 0.005*(vel(0) - cmdVel(0)) + (0.5*height/9.81)*(vel(1)*cmdVel(2));
    Str(1) = vel(1)*(1.0 - phase)*swingTime + vel(1)*stanceTime/2 + 0.005*(vel(1) - cmdVel(1)) + (0.5*height/9.81)*(-vel(0)*cmdVel(2));
    Str(2) = 0.0;

    const double nextYaw = dYaw*(1.0 - phase)*swingTime + dYaw*stanceTime/2 + 0.005*(cmdVel(2) - dYaw);

    Str(0) += feetRadius[leg]*cos(yaw + feetInitAngle[leg] + nextYaw);
    Str(1) += feetRadius[leg]*sin(yaw + feetInitAngle[leg] + nextYaw);
}

double FootEndPos::getGroundHeight(double x, double y) const {
    const Eigen::Vector3d& n = est->groundNormal;
    return (est->groundOffset - n(0)*x - n(1)*y)/n(2);
}
