#ifndef MATTOOLS_HPP
#define MATTOOLS_HPP

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <type_traits>

// SCALAR is double in the controller and can be ocs2::ad_scalar_t (CppAD) in the MPC.
// It is deduced only from plain Eigen types; for an expression write it out: vec2SkewSym<double>(R*p).

// Returns (a < b) ? ifTrue : ifFalse, also for CppAD scalars. A plain "if" would freeze the branch while
// the tape is recorded, so AD types use CondExp (found by ADL, no CppAD include needed here).
template <typename SCALAR>
typename std::enable_if<std::is_floating_point<SCALAR>::value, SCALAR>::type
selectLt(const SCALAR& a, const SCALAR& b, const SCALAR& ifTrue, const SCALAR& ifFalse) {
    return a < b ? ifTrue : ifFalse;
}
template <typename SCALAR>
typename std::enable_if<!std::is_floating_point<SCALAR>::value, SCALAR>::type
selectLt(const SCALAR& a, const SCALAR& b, const SCALAR& ifTrue, const SCALAR& ifFalse) {
    return CondExpLt(a, b, ifTrue, ifFalse);
}

template <typename SCALAR>
SCALAR scalarMax(const SCALAR& a, const SCALAR& b) {
    return selectLt(a, b, b, a);
}

template <typename SCALAR>
SCALAR scalarMin(const SCALAR& a, const SCALAR& b) {
    return selectLt(b, a, b, a);
}

// atan2 with finite AD derivatives. CppAD's atan2 divides by both arguments, which gives a NaN derivative
// when one of them is exactly zero (e.g. zero roll). Here only the larger argument is used as divisor.
template <typename SCALAR>
typename std::enable_if<std::is_floating_point<SCALAR>::value, SCALAR>::type
scalarAtan2(const SCALAR& y, const SCALAR& x) {
    return std::atan2(y, x);
}
template <typename SCALAR>
typename std::enable_if<!std::is_floating_point<SCALAR>::value, SCALAR>::type
scalarAtan2(const SCALAR& y, const SCALAR& x) {
    const SCALAR zero(0), one(1), pi(M_PI), halfPi(M_PI_2);
    const SCALAR xx = x * x;
    const SCALAR yy = y * y;
    const SCALAR xDiv = selectLt(xx, yy, one, x);
    const SCALAR yDiv = selectLt(xx, yy, y, one);
    const SCALAR offset = selectLt(x, zero, selectLt(y, zero, SCALAR(-pi), pi), zero);
    const SCALAR fromX = atan(y / xDiv) + offset;
    const SCALAR fromY = selectLt(y, zero, SCALAR(-halfPi), halfPi) - atan(x / yDiv);
    return selectLt(xx, yy, fromY, fromX);
}

// Not for AD scalars (returns a bool)
template <typename SCALAR>
bool areDoubleSame(SCALAR a, SCALAR b){
  static_assert(std::is_floating_point<SCALAR>::value, "areDoubleSame does not support AD scalars");
  return std::abs(a - b) < SCALAR(1e-6);
}

// Calculates world-to-body rotation matrix from quaternion.
template <typename SCALAR>
Eigen::Matrix<SCALAR, 3, 3> quaternionToRotationMatrix(const Eigen::Matrix<SCALAR, 4, 1>& q) {
  const SCALAR one(1), two(2);
  SCALAR e0 = q(0);
  SCALAR e1 = q(1);
  SCALAR e2 = q(2);
  SCALAR e3 = q(3);

  Eigen::Matrix<SCALAR, 3, 3> R;

  R << one - two * (e2 * e2 + e3 * e3), two * (e1 * e2 - e0 * e3),
      two * (e1 * e3 + e0 * e2), two * (e1 * e2 + e0 * e3),
      one - two * (e1 * e1 + e3 * e3), two * (e2 * e3 - e0 * e1),
      two * (e1 * e3 - e0 * e2), two * (e2 * e3 + e0 * e1),
      one - two * (e1 * e1 + e2 * e2);
  R.transposeInPlace(); // Transpose to get world-to-body rotation
  return R;
}

template <typename SCALAR>
Eigen::Matrix<SCALAR, 3, 1> quaternionToso3(const Eigen::Matrix<SCALAR, 4, 1>& quat) {
  using std::asin;
  using std::sin;
  using std::sqrt;
  Eigen::Matrix<SCALAR, 3, 1> so3(quat(1), quat(2), quat(3));

  // The lower bound only keeps the derivative of sqrt finite at zero rotation
  const SCALAR normSq = scalarMax(SCALAR(so3(0) * so3(0) + so3(1) * so3(1) + so3(2) * so3(2)), SCALAR(1e-20));
  const SCALAR theta = SCALAR(2.0) * asin(sqrt(normSq));
  const SCALAR sinHalf = sin(theta / SCALAR(2.0));

  // theta / sin(theta/2) -> 2 for small angles
  const SCALAR small(0.0000001);
  for (int i = 0; i < 3; ++i) {
    so3(i) = selectLt(theta, small, SCALAR(SCALAR(2.0) * so3(i)), SCALAR(so3(i) / sinHalf * theta));
  }
  return so3;
}

// Quaternion to Euler angles (calculates as ZYX but retuns XYZ)
template <typename SCALAR>
Eigen::Matrix<SCALAR, 3, 1> quatToRPY(const Eigen::Matrix<SCALAR, 4, 1>& q) {
  using std::asin;
  const SCALAR two(2);
  Eigen::Matrix<SCALAR, 3, 1> rpy;
  SCALAR as = scalarMin(SCALAR(SCALAR(-2.) * (q[1] * q[3] - q[0] * q[2])), SCALAR(.99999));
  rpy(2) = scalarAtan2(SCALAR(two * (q[1] * q[2] + q[0] * q[3])),
                       SCALAR(q[0] * q[0] + q[1] * q[1] - q[2] * q[2] - q[3] * q[3]));
  rpy(1) = asin(as);
  rpy(0) = scalarAtan2(SCALAR(two * (q[2] * q[3] + q[0] * q[1])),
                       SCALAR(q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3]));
  return rpy;
}

// Input is rotation matrix from world to body
template <typename SCALAR>
Eigen::Matrix<SCALAR, 4, 1> rotationMatrixToQuaternion(const Eigen::Matrix<SCALAR, 3, 3>& r1) {
  using std::sqrt;
  using Vec4 = Eigen::Matrix<SCALAR, 4, 1>;
  const SCALAR one(1), two(2), quarter(0.25);
  const Eigen::Matrix<SCALAR, 3, 3> r = r1.transpose();
  const SCALAR tr = r.trace();

  // All four cases are computed and one is selected, so that it also works with AD scalars.
  // The argument of the selected case is >= 1 for a rotation matrix; the bound only protects the others.
  auto calcS = [&](const SCALAR& arg) { return SCALAR(sqrt(scalarMax(arg, SCALAR(1e-6))) * two); };
  const SCALAR Sw = calcS(tr + one);
  const SCALAR Sx = calcS(one + r(0, 0) - r(1, 1) - r(2, 2));
  const SCALAR Sy = calcS(one + r(1, 1) - r(0, 0) - r(2, 2));
  const SCALAR Sz = calcS(one + r(2, 2) - r(0, 0) - r(1, 1));

  const Vec4 qw(quarter * Sw, (r(2, 1) - r(1, 2)) / Sw, (r(0, 2) - r(2, 0)) / Sw, (r(1, 0) - r(0, 1)) / Sw);
  const Vec4 qx((r(2, 1) - r(1, 2)) / Sx, quarter * Sx, (r(0, 1) + r(1, 0)) / Sx, (r(0, 2) + r(2, 0)) / Sx);
  const Vec4 qy((r(0, 2) - r(2, 0)) / Sy, (r(0, 1) + r(1, 0)) / Sy, quarter * Sy, (r(1, 2) + r(2, 1)) / Sy);
  const Vec4 qz((r(1, 0) - r(0, 1)) / Sz, (r(0, 2) + r(2, 0)) / Sz, (r(1, 2) + r(2, 1)) / Sz, quarter * Sz);

  Vec4 q;
  for (int i = 0; i < 4; ++i) {
    const SCALAR yOrZ = selectLt(r(2, 2), r(1, 1), qy(i), qz(i));
    const SCALAR xOrRest = selectLt(r(1, 1), r(0, 0), selectLt(r(2, 2), r(0, 0), qx(i), yOrZ), yOrZ);
    q(i) = selectLt(SCALAR(0), tr, qw(i), xOrRest);
  }
  return q;
}

// Rotate roll body to world frame
template <typename SCALAR>
Eigen::Matrix<SCALAR, 3, 3> RotateRoll(SCALAR a) {
    using std::cos;
    using std::sin;
    SCALAR RotX[3][3];
    Eigen::Matrix<SCALAR, 3, 3> rollMatrix;

    RotX[0][0] = SCALAR(1);
    RotX[0][1] = SCALAR(0);
    RotX[0][2] = SCALAR(0);

    RotX[1][0] = SCALAR(0);
    RotX[1][1] = cos(a);
    RotX[1][2] = -sin(a);

    RotX[2][0] = SCALAR(0);
    RotX[2][1] = sin(a);
    RotX[2][2] = cos(a);

    rollMatrix << RotX[0][0], RotX[0][1], RotX[0][2], RotX[1][0], RotX[1][1], RotX[1][2], RotX[2][0], RotX[2][1], RotX[2][2];
    return rollMatrix;
}

// Rotate pitch body to world frame
template <typename SCALAR>
Eigen::Matrix<SCALAR, 3, 3> RotatePitch(SCALAR a) {
    using std::cos;
    using std::sin;
    SCALAR RotY[3][3];
    Eigen::Matrix<SCALAR, 3, 3> pitchMatrix;

    RotY[0][0] = cos(a);
    RotY[0][1] = SCALAR(0);
    RotY[0][2] = sin(a);

    RotY[1][0] = SCALAR(0);
    RotY[1][1] = SCALAR(1);
    RotY[1][2] = SCALAR(0);

    RotY[2][0] = -sin(a);
    RotY[2][1] = SCALAR(0);
    RotY[2][2] = cos(a);

    pitchMatrix << RotY[0][0], RotY[0][1], RotY[0][2], RotY[1][0], RotY[1][1], RotY[1][2], RotY[2][0], RotY[2][1], RotY[2][2];
    return pitchMatrix;
}

// Rotate yaw body to world frame
template <typename SCALAR>
Eigen::Matrix<SCALAR, 3, 3> RotateYaw(SCALAR a) {
    using std::cos;
    using std::sin;
    SCALAR RotZ[3][3];
    Eigen::Matrix<SCALAR, 3, 3> yawMatrix;

    RotZ[0][0] = cos(a);
    RotZ[0][1] = -sin(a);
    RotZ[0][2] = SCALAR(0);

    RotZ[1][0] = sin(a);
    RotZ[1][1] = cos(a);
    RotZ[1][2] = SCALAR(0);

    RotZ[2][0] = SCALAR(0);
    RotZ[2][1] = SCALAR(0);
    RotZ[2][2] = SCALAR(1);

    yawMatrix << RotZ[0][0], RotZ[0][1], RotZ[0][2], RotZ[1][0], RotZ[1][1], RotZ[1][2], RotZ[2][0], RotZ[2][1], RotZ[2][2];
    return yawMatrix;
}

template <typename SCALAR>
Eigen::Matrix<SCALAR, 4, 1> rpyToQuat(const Eigen::Matrix<SCALAR, 3, 1>& rpy) {
    Eigen::Matrix<SCALAR, 3, 3> R = (RotateYaw(rpy(2))*RotatePitch(rpy(1))*RotateRoll(rpy(0))).transpose();
    Eigen::Matrix<SCALAR, 4, 1> q = rotationMatrixToQuaternion(R);
    return q;
}

template <typename SCALAR>
Eigen::Matrix<SCALAR, 4, 1> quatProduct(const Eigen::Matrix<SCALAR, 4, 1>& q1, const Eigen::Matrix<SCALAR, 4, 1>& q2) {
    SCALAR r1 = q1[0];
    SCALAR r2 = q2[0];
    Eigen::Matrix<SCALAR, 3, 1> v1(q1[1], q1[2], q1[3]);
    Eigen::Matrix<SCALAR, 3, 1> v2(q2[1], q2[2], q2[3]);

    SCALAR r = r1 * r2 - v1.dot(v2);
    Eigen::Matrix<SCALAR, 3, 1> v = r1 * v2 + r2 * v1 + v1.cross(v2);
    Eigen::Matrix<SCALAR, 4, 1> q(r, v(0), v(1), v(2));
    return q;
}

template <typename SCALAR>
Eigen::Matrix<SCALAR, 3, 3> vec2SkewSym(const Eigen::Matrix<SCALAR, 3, 1>& V)
{
    Eigen::Matrix<SCALAR, 3, 3> M;
    M << SCALAR(0), -V(2), V(1),
         V(2), SCALAR(0), -V(0),
         -V(1), V(0), SCALAR(0);
    return M;
}

// Not for AD scalars (integer turn counter)
template <typename SCALAR>
SCALAR funUnwrap(SCALAR angle, SCALAR prevAngle, int &cumSumdeltaCorr) {
    static_assert(std::is_floating_point<SCALAR>::value, "funUnwrap does not support AD scalars");
    int k = 0;
    SCALAR deltaCorr = 0;
    SCALAR Out;

    deltaCorr = (angle - prevAngle)/(2*M_PI);
    k = std::round(deltaCorr);
    cumSumdeltaCorr = cumSumdeltaCorr + k;

    Out = angle - 2*M_PI*cumSumdeltaCorr;
    return Out;
}

template <typename SCALAR>
SCALAR numIntegral(SCALAR In, SCALAR prevIn, SCALAR prevOut, SCALAR dt)
{
    SCALAR Out = prevOut + (In + prevIn) * dt / SCALAR(2);
    return Out;
}

template <typename SCALAR>
SCALAR Numdiff(SCALAR currX, SCALAR prevX, SCALAR dt)
{
    return (currX - prevX) / dt;
}

template <typename SCALAR>
SCALAR LPF(SCALAR Input, SCALAR prevOut, SCALAR freq, SCALAR dt) {
    SCALAR out = (dt * freq * Input + prevOut) / (SCALAR(1) + freq * dt);
    return out;
}

// Not for AD scalars (the SVD iterations depend on the values)
template <typename SCALAR>
void pseudoInverse(const Eigen::Matrix<SCALAR, Eigen::Dynamic, Eigen::Dynamic>& A, SCALAR threshold,
                   Eigen::Matrix<SCALAR, Eigen::Dynamic, Eigen::Dynamic>& Ainv) {
  static_assert(std::is_floating_point<SCALAR>::value, "pseudoInverse does not support AD scalars");
  using MatX = Eigen::Matrix<SCALAR, Eigen::Dynamic, Eigen::Dynamic>;
  Eigen::JacobiSVD<MatX> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
  int n = svd.singularValues().size();
  Eigen::Matrix<SCALAR, Eigen::Dynamic, 1> invS = Eigen::Matrix<SCALAR, Eigen::Dynamic, 1>::Zero(n);
  
  for (int i = 0; i < n; ++i) {
      if (svd.singularValues()(i) > threshold) {
          invS(i) = SCALAR(1.0) / svd.singularValues()(i);
      }
  }
  Ainv = svd.matrixV() * invS.asDiagonal() * svd.matrixU().transpose();
}

// Not for AD scalars (uses pseudoInverse)
template <typename SCALAR>
void weightedPseudoInverse(const Eigen::Matrix<SCALAR, Eigen::Dynamic, Eigen::Dynamic>& A,
                           const Eigen::Matrix<SCALAR, Eigen::Dynamic, Eigen::Dynamic>& Winv,
                           Eigen::Matrix<SCALAR, Eigen::Dynamic, Eigen::Dynamic>& Ainv, SCALAR threshold = SCALAR(0.0001)) {
  using MatX = Eigen::Matrix<SCALAR, Eigen::Dynamic, Eigen::Dynamic>;
  MatX lambda(A*Winv*A.transpose());
  MatX lambda_inv;
  pseudoInverse(lambda, threshold, lambda_inv);
  Ainv = Winv*A.transpose()*lambda_inv;
}

#endif
