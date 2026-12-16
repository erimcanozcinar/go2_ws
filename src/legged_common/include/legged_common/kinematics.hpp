#ifndef KINEMATICS_HPP
#define KINEMATICS_HPP

#include "Eigen/Dense"
#include "legged_common/matTools.hpp"
#include "legged_common/parameters.hpp"

enum class FrameType { HIP, BASE };

// Leg and robot kinematics for a generic scalar: double in the controller, ocs2::ad_scalar_t (CppAD) in the MPC.
template <typename SCALAR>
class Leg
{
    public:
    using Vec3 = Eigen::Matrix<SCALAR, 3, 1>;
    using Mat3 = Eigen::Matrix<SCALAR, 3, 3>;

    private:

    SCALAR _abadLinkLength, _thighLinkLength, _calfLinkLength;

    public:
    int _xSign, _ySign;
    Vec3 pHipAA, pHipFE, pKneeFE, pFootEnd;
    Vec3 footPosNormalStand, footPosBodyNormalStand, footFrameBody;
    Vec3 pHip2Body;

    Leg(int leg);
    Vec3 calcFootPos(const Vec3& Q, FrameType frame);
    Vec3 calcFootVel(const Vec3& Q, const Vec3& dQ);
    Mat3 calcLegJac(const Vec3& q);
    Mat3 calcLegJacDot(const Vec3& q, const Vec3& dq);
    Vec3 calcJointPos(const Vec3& pfoot);
    Vec3 calcJointVel(const Vec3& vfoot, const Vec3& q);

};

template <typename SCALAR>
class Robot
{
    public:
        using Vec3 = Eigen::Matrix<SCALAR, 3, 1>;
        using Mat3 = Eigen::Matrix<SCALAR, 3, 3>;

        Leg<SCALAR> _LF, _RF, _LB, _RB;

        Robot();
        ~Robot(){}
        Mat3 calcBodyJac(const Vec3& rpy);
};

#include "legged_common/kinematics.hxx"

#endif
