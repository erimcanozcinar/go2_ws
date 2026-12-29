#ifndef TRAJECTORY_HPP
#define TRAJECTORY_HPP

#include "eigen3/Eigen/Dense"
#include "legged_common/GamePad.hpp"
#include "legged_trajectory/GaitScheduler.hpp"
#include "legged_trajectory/FootEndPos.hpp"
#include "legged_trajectory/FootSwingTrajectory.hpp"
#include "legged_common/kinematics.hpp"
#include "legged_common/DataTypes.hpp"
#include "legged_trajectory/TrajectoryPreview.hpp"

class Trajectory {
    private:
    DesiredStates _desiredStates;
    Robot<double>* robot;
    EstimatorData* _est;
    double dT = 0.0;         // control period given to the last run() [s]
    double footRadius = 0.02;   // foot sphere radius [m]
    double gaitTime = 0.0;   // time given to the gait scheduler [s], advanced by dT every run()

    FootEndPos* footEndPos;
    PolynomialSwingTrajectory* footSwingTraj;

    
    std::array<Eigen::Vector3d, 4> p0, pf;

    Eigen::Vector3d Vcmd, VcmdPrev;
    int gaitCmdPrev = 0;
    double pushStillTime = 0.0;

        
    public:
    GamePad* jStick;
    Gait* gait;

    Eigen::Vector3d Pcom, Vcom, Acom;
    Eigen::Vector3d Pcom_des, Vcom_des, Acom_des;

    std::array<Eigen::Vector3d, 4> pFoot, pFootWorld, pHip;
    std::array<Eigen::Vector3d, 4> vFoot, vFootWorld;
    std::array<Eigen::Vector3d, 4> aFoot, aFootWorld;

    std::array<int, 4> contacts;
    std::array<double, 4> phases;

    Trajectory(Robot<double>* _robot, EstimatorData* _estData);
    // Takes the initial foot positions and body position from the estimator. Call before the first run().
    void init();
    void run(double _dT);
    DesiredStates getDesiredStates() {return _desiredStates;}

    // Read-only snapshot for the horizon preview (see TrajectoryPreview.hpp). Call after run().
    // No heap allocation.
    void getPreviewSnapshot(PreviewSnapshot& snapshot, double time) const;
};

/* Declerations */



#endif