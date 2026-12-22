#ifndef TRAJECTORY_PREVIEW_HPP
#define TRAJECTORY_PREVIEW_HPP

#include <array>
#include <vector>

#include "eigen3/Eigen/Dense"
#include "legged_trajectory/GaitScheduler.hpp"

/**
 * Read-only snapshot of the trajectory layer, taken in the control loop right after Trajectory::run().
 * Fixed size, no heap memory: it can be copied in the real-time loop.
 */
struct PreviewSnapshot {
    double time = 0.0;                  // controller time of this tick [s]
    double dT = 0.002;                  // control period [s]
    Gait gait;                          // gait scheduler of this tick
    double gaitTime = 0.0;              // time at which the gait scheduler will be evaluated at the next tick [s]

    // state estimate used by the trajectory layer
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();         // base position, world
    Eigen::Vector3d vWorld = Eigen::Vector3d::Zero();      // base velocity, world
    Eigen::Matrix3d rBody2World = Eigen::Matrix3d::Identity();
    double yaw = 0.0;                                       // unwrapped yaw
    Eigen::Vector3d groundNormal = Eigen::Vector3d::UnitZ(); // estimated ground plane: groundNormal.dot(p) = groundOffset
    double groundOffset = 0.0;
    Eigen::Vector3d posDes = Eigen::Vector3d::Zero();      // desired base position of this tick (desStates.pos_des)
    Eigen::Vector3d rpyDes = Eigen::Vector3d::Zero();      // desired roll, pitch, yaw of this tick (desStates.rpy_des)

    // joystick command
    Eigen::Vector3d vBodyCmd = Eigen::Vector3d::Zero();    // body frame velocity command
    double wzCmd = 0.0;                                     // yaw rate command

    // feet
    std::array<int, 4> contact{{1, 1, 1, 1}};                // planned contact this tick (= conState)
    std::array<Eigen::Vector3d, 4> pFootMeasured;           // est.pos + R (pHip + est.pFoot), world
    std::array<Eigen::Vector3d, 4> p0;                      // swing start / stance anchor of the trajectory layer
    std::array<Eigen::Vector3d, 4> pf;                      // current swing target of the trajectory layer
};

/** One stance phase of one leg within the preview. Foot position convention: as the trajectory layer
 *  (kinematic foot point = foot sphere center, world frame). */
struct StancePreview {
    double tStart;
    double tEnd;
    Eigen::Vector3d pos;
    bool measured;   // true: leg is in stance at the snapshot, position measured; false: predicted touchdown
};

/**
 * One swing phase of one leg within the preview, with the timing of the trajectory layer's swing polynomial (exact gait
 * phase, not rounded to the control ticks): the contact changes at the first control tick at or after tStart / tEnd.
 */
struct SwingPreview {
    double tStart;
    double tEnd;
    Eigen::Vector3d start;    // swing start point of the trajectory layer (foot point, world)
    Eigen::Vector3d target;   // foot end position of FootEndPos at the last tick of the swing (where the foot lands)
};

/** Contact schedule and footholds over [t0, t0 + horizon]. */
struct TrajectoryPreview {
    double t0 = 0.0;
    double horizon = 0.0;
    std::vector<double> eventTimes;                       // times at which any leg's contact changes, sorted
    std::vector<std::array<int, 4>> contactSequence;      // contact flags; size = eventTimes.size() + 1
    std::array<std::vector<StancePreview>, 4> stances;    // per leg, sorted by time
    std::array<std::vector<SwingPreview>, 4> swings;      // per leg, sorted by tStart; the first one may already be running

    /** Contact flags at time t (left-closed intervals: a change at eventTimes[k] holds from eventTimes[k] on). */
    std::array<int, 4> contactAt(double t) const;
    void clear();
};

/**
 * Builds the preview from a snapshot by stepping a copy of the gait scheduler forward with the control period
 * (exact contact timing, gait change in progress or requested included; joystick requests after the snapshot
 * are unknown) and
 * applying the trajectory layer's foothold formula at each predicted touchdown, with the base moving at the
 * commanded velocity and yaw rate. Allocates (vectors): call it outside the real-time loop.
 */
void buildTrajectoryPreview(const PreviewSnapshot& snapshot, double horizon, TrajectoryPreview& preview);

#endif
