#ifndef TRAJECTORY_HPP
#define TRAJECTORY_HPP

#include "eigen3/Eigen/Dense"
#include "legged_common/GamePad.hpp"
#include "legged_trajectory/GaitScheduler.hpp"
#include "legged_trajectory/ComTrajectory.hpp"
#include "legged_trajectory/FootSwingTrajectory.hpp"
#include "legged_common/kinematics.hpp"
#include "legged_common/DataTypes.hpp"
#include "legged_trajectory/TrajectoryPreview.hpp"

class Trajectory : public Robot<double> {
    private:
    DesiredStates _desiredStates;
    EstimatorData* _est;
    double dT;   

    ComTrajectory comTraj;
    std::array<PolynomialSwingTrajectory, 4> footSwingTraj;

    
    std::array<Eigen::Vector3d, 4> p0, pf;
    GaitType prevGait;

    Eigen::Vector3d Vcmd;
    
    double yShift[4] = {-0.08, 0.08, 0.16, -0.16};

    Eigen::Vector4d pfx, pfy, pfz;
    Eigen::Vector2d slopeEstimation();
        
    public:
    GamePad* jStick;
    Gait* gait;

    Eigen::Vector3d Pcom, Vcom, Acom;
    Eigen::Vector3d Pcom_des, Vcom_des, Acom_des;

    std::array<Eigen::Vector3d, 4> pFoot, pFootWorld, pHip, pFoot_initial, pRobotFrame, pYawCorrected;
    std::array<Eigen::Vector3d, 4> vFoot, vFootWorld;
    std::array<Eigen::Vector3d, 4> aFoot, aFootWorld;

    std::array<int, 4> conState;

    Trajectory(EstimatorData* _estData, double _dT = 0.001);
    void trajGeneration();
    DesiredStates getDesiredStates() {return _desiredStates;}

    // Read-only snapshot for the horizon preview (see TrajectoryPreview.hpp). Call after trajGeneration().
    // No heap allocation.
    void getPreviewSnapshot(PreviewSnapshot& snapshot, double time) const;

    // Swing foot target of the heuristic step planner (used by trajGeneration() and by the preview).
    // pRobotFrame: nominal foothold in body frame, modified in place by the lateral shift; pYawCorrected: output.
    static Eigen::Vector3d swingFootTarget(Eigen::Vector3d& pRobotFrame, Eigen::Vector3d& pYawCorrected, double yShift,
                                           double vBodyCmdX, double wzCmd, double stancePeriod,
                                           const Eigen::Vector3d& basePos, double yaw, const Eigen::Vector3d& stride);
};

/* Declerations */



#endif