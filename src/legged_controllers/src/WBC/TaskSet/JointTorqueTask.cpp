#include "legged_controllers/WBC/TaskSet/JointTorqueTask.hpp"

#include <cassert>

JointTorqueTask::JointTorqueTask(const Eigen::Vector3d& tauMaxLeg)
    : Task({0, nVar}, "JointTorqueTask") {
    TK::Dt = Eigen::MatrixXd::Zero(nTau, nVar);
    TK::Dt.middleCols(nu, nTau).setIdentity();

    const Eigen::VectorXd tauMax = tauMaxLeg.cwiseAbs().replicate(4, 1);
    setTorqueLimits(-tauMax, tauMax);
}

void JointTorqueTask::setTorqueLimits(const Eigen::VectorXd& tauMin, const Eigen::VectorXd& tauMax) {
    assert(tauMin.size() == nTau && tauMax.size() == nTau);
    assert((tauMin.array() <= tauMax.array()).all());
    TK::lbt = tauMin;
    TK::ubt = tauMax;
}
