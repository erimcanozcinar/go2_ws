// Definitions of the templates declared in kinematics.hpp (included at the end of that file).
#ifndef KINEMATICS_HXX
#define KINEMATICS_HXX

#include "legged_common/kinematics.hpp"

template <typename SCALAR>
Leg<SCALAR>::Leg(int leg){
    switch (leg)
    {
    case 1:
        _xSign = 1;
        _ySign = 1;
        break;
    case 2:
        _xSign = 1;
        _ySign = -1;
        break;
    case 3:
        _xSign = -1;
        _ySign = 1;
        break;
    case 4:
        _xSign = -1;
        _ySign = -1;
        break;
    }
    // qJoint << 0, (45*M_PI/180), (-90*M_PI/180);
    pHip2Body << SCALAR(_xSign*0.1934), SCALAR(_ySign*0.0465), SCALAR(0);
    _abadLinkLength = SCALAR(0.0955);
    _thighLinkLength = SCALAR(0.213);
    _calfLinkLength = SCALAR(0.213); // 0.213 + 0.02 (link length + foot radius)
    pHipAA = pHip2Body;
    pHipFE << SCALAR(0), SCALAR(_ySign)*_abadLinkLength, SCALAR(0);
    pKneeFE << SCALAR(0), SCALAR(0), -_thighLinkLength;
    pFootEnd << SCALAR(0), SCALAR(0), -_calfLinkLength;
    footFrameBody = pHip2Body + pHipFE; // each foot placement on ground(xy) plane
    footPosNormalStand << SCALAR(0), SCALAR(_ySign)*_abadLinkLength, SCALAR(-initZc);
    footPosBodyNormalStand = pHip2Body + footPosNormalStand;
}

template <typename SCALAR>
typename Leg<SCALAR>::Vec3 Leg<SCALAR>::calcFootPos(const Vec3& Q, FrameType frame) {
    // Link Lengths
    Eigen::Matrix<SCALAR, 4, 1> vone;
    vone << SCALAR(0), SCALAR(0), SCALAR(0), SCALAR(1); 

    Eigen::Matrix<SCALAR, 4, 4> T01, T12, T23, T34, T45;
    Eigen::Matrix<SCALAR, 4, 4> T02, T03, T04, T05;

    if(frame == FrameType::HIP) {
        pHipAA = Vec3::Zero();
    } else if(frame == FrameType::BASE) {
        pHipAA = pHip2Body;
    }
    
    T01 << RotateRoll(Q(0)), pHipAA, vone.transpose();
    T12 << RotatePitch(Q(1)), pHipFE, vone.transpose();
    T23 << RotatePitch(Q(2)), pKneeFE, vone.transpose();
    T34 << Mat3::Identity(), pFootEnd, vone.transpose();

    // T01 = (T01);
    // T02 = (T01*T12);
    // T03 = (T01*T12*T23);
    T04 = (T01*T12*T23*T34);

    // footPos(0) = T04(0,3);
    // footPos(1) = T04(1,3);
    // footPos(2) = T04(2,3);
    return T04.template block<3,1>(0,3);
}

template <typename SCALAR>
typename Leg<SCALAR>::Vec3 Leg<SCALAR>::calcFootVel(const Vec3& Q, const Vec3& dQ) {
    return calcLegJac(Q) * dQ;
}

template <typename SCALAR>
typename Leg<SCALAR>::Mat3 Leg<SCALAR>::calcLegJac(const Vec3& q) {
    using std::cos;
    using std::sin;
    Mat3 Jac;
    SCALAR q1 = q(0);
    SCALAR q2 = q(1);
    SCALAR q3 = q(2);

    SCALAR L2 = SCALAR(_ySign)*_abadLinkLength;
    SCALAR L3 = -_thighLinkLength;
    SCALAR Lf = -_calfLinkLength;

    Jac(0,0) = SCALAR(0);
    Jac(0,1) = (Lf*cos(q2 + q3) + L3*cos(q2));
    Jac(0,2) = (Lf*cos(q2 + q3));

    Jac(1,0) = (- L2*sin(q1) - Lf*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) - L3*cos(q1)*cos(q2));
    Jac(1,1) = (sin(q1)*(Lf*sin(q2 + q3) + L3*sin(q2)));
    Jac(1,2) = (Lf*sin(q2 + q3)*sin(q1));

    Jac(2,0) = (Lf*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) + L2*cos(q1) - L3*cos(q2)*sin(q1));
    Jac(2,1) = (-cos(q1)*(Lf*sin(q2 + q3) + L3*sin(q2)));
    Jac(2,2) = (-Lf*sin(q2 + q3)*cos(q1));

    return Jac;
}

template <typename SCALAR>
typename Leg<SCALAR>::Mat3 Leg<SCALAR>::calcLegJacDot(const Vec3& q, const Vec3& dq) {
    using std::cos;
    using std::sin;
    Mat3 dJac;
    SCALAR q1 = q(0);
    SCALAR q2 = q(1);
    SCALAR q3 = q(2);
    SCALAR dq1 = dq(0);
    SCALAR dq2 = dq(1);
    SCALAR dq3 = dq(2);

    SCALAR L2 = SCALAR(_ySign)*_abadLinkLength;
    SCALAR L3 = -_thighLinkLength;
    SCALAR Lf = -_calfLinkLength;

    dJac(0,0) = SCALAR(0);
    dJac(0,1) = (- dq2*(Lf*sin(q2 + q3) + L3*sin(q2)) - Lf*dq3*sin(q2 + q3));
    dJac(0,2) = (-Lf*sin(q2 + q3)*(dq2 + dq3));

    dJac(1,0) = (dq2*(Lf*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2)) + L3*cos(q1)*sin(q2)) - dq1*(Lf*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) + L2*cos(q1) - L3*cos(q2)*sin(q1)) + Lf*dq3*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2)));
    dJac(1,1) = (dq2*sin(q1)*(Lf*cos(q2 + q3) + L3*cos(q2)) + dq1*cos(q1)*(Lf*sin(q2 + q3) + L3*sin(q2)) + Lf*dq3*cos(q2 + q3)*sin(q1));
    dJac(1,2) = (Lf*dq1*sin(q2 + q3)*cos(q1) + Lf*dq2*cos(q2 + q3)*sin(q1) + Lf*dq3*cos(q2 + q3)*sin(q1));

    dJac(2,0) = (dq2*sin(q1)*(Lf*sin(q2 + q3) + L3*sin(q2)) - dq1*(L2*sin(q1) + L3*cos(q1)*cos(q2) + Lf*cos(q1)*cos(q2)*cos(q3) - Lf*cos(q1)*sin(q2)*sin(q3)) + Lf*dq3*sin(q2 + q3)*sin(q1));
    dJac(2,1) = (dq1*sin(q1)*(Lf*sin(q2 + q3) + L3*sin(q2)) - dq2*cos(q1)*(Lf*cos(q2 + q3) + L3*cos(q2)) - Lf*dq3*cos(q2 + q3)*cos(q1));
    dJac(2,2) = (Lf*dq1*sin(q2 + q3)*sin(q1) - Lf*dq3*cos(q2 + q3)*cos(q1) - Lf*dq2*cos(q2 + q3)*cos(q1));

    return dJac;
}

template <typename SCALAR>
typename Leg<SCALAR>::Vec3 Leg<SCALAR>::calcJointPos(const Vec3& pfoot){ 
    using std::cos;
    using std::sin;
    using std::sqrt;
    SCALAR L2 = SCALAR(_ySign)*_abadLinkLength;
    SCALAR L3 = -_thighLinkLength;
    SCALAR Lf = -_calfLinkLength;

    // Knee joint angle
    SCALAR Cosq3 = (pfoot(0)*pfoot(0) + pfoot(1)*pfoot(1) + pfoot(2)*pfoot(2) - L2*L2 - L3*L3 - Lf*Lf)/(SCALAR(2)*L3*Lf);
    Cosq3 = scalarMax(SCALAR(-1.0), scalarMin(SCALAR(1.0), Cosq3)); 
    SCALAR Sinq3 = -sqrt(SCALAR(1)-Cosq3*Cosq3);
    SCALAR q3 = scalarAtan2(Sinq3, Cosq3);

    // Thigh joint angle
    // SCALAR A = -sqrt(pfoot(1)*pfoot(1) + pfoot(2)*pfoot(2) - L2*L2);
    SCALAR A = -sqrt(scalarMax(SCALAR(0.0), SCALAR(pfoot(1)*pfoot(1) + pfoot(2)*pfoot(2) - L2*L2)));
    SCALAR a = L3 + Lf*cos(q3);
    SCALAR b = Lf*sin(q3);
    SCALAR Cosq2 = (pfoot(0)*b + A*a)/(a*a + b*b);
    SCALAR Sinq2 = (pfoot(0)*a - A*b)/(a*a + b*b);
    SCALAR q2 = scalarAtan2(Sinq2,Cosq2);
    
    // Hip joint angle
    SCALAR An = Lf*cos(q2+q3) + L3*cos(q2);
    SCALAR Cosq1 = (pfoot(1)*L2 + pfoot(2)*An)/(L2*L2 + An*An);
    SCALAR Sinq1 = (pfoot(2)*L2 - pfoot(1)*An)/(L2*L2 + An*An);
    SCALAR q1 = scalarAtan2(Sinq1,Cosq1);

    return Vec3(q1, q2, q3);
}

template <typename SCALAR>
typename Leg<SCALAR>::Vec3 Leg<SCALAR>::calcJointVel(const Vec3& vfoot, const Vec3& q){
    return calcLegJac(q).inverse()*vfoot;
}



template <typename SCALAR>
Robot<SCALAR>::Robot() : _LF(1), _RF(2), _LB(3), _RB(4){
}

template <typename SCALAR>
typename Robot<SCALAR>::Mat3 Robot<SCALAR>::calcBodyJac(const Vec3& rpy){
    using std::cos;
    using std::sin;
    Mat3 Jac;
    Jac << cos(rpy(1))*cos(rpy(2)), -sin(rpy(2)), SCALAR(0),
           cos(rpy(1))*sin(rpy(2)),  cos(rpy(2)), SCALAR(0),
           -sin(rpy(1)), SCALAR(0), SCALAR(1);
    return Jac;
}

#endif
