#include "legged_trajectory/TrajectoryPreview.hpp"

#include <algorithm>
#include <cmath>

#include "legged_common/matTools.hpp"
#include "legged_trajectory/FootEndPos.hpp"
#include "legged_trajectory/Trajectory.hpp"

std::array<int, 4> TrajectoryPreview::contactAt(double t) const {
    const auto it = std::upper_bound(eventTimes.begin(), eventTimes.end(), t);
    return contactSequence[static_cast<size_t>(it - eventTimes.begin())];
}

namespace {
// Swing that leg i of the gait is in (gait evaluated for the tick at time t): the swing polynomial of the trajectory
// layer runs over the leg's swing period and is at the gait's swing phase now
SwingPreview currentSwing(const Gait& gait, int i, double t, const Eigen::Vector3d& start, const Eigen::Vector3d& target) {
    const double swingPeriod = gait.getSwingPeriod(i);
    const double tStart = t - gait.getPhase()[i] * swingPeriod;
    return {tStart, tStart + swingPeriod, start, target};
}
}  // namespace

void TrajectoryPreview::clear() {
    t0 = 0.0;
    horizon = 0.0;
    eventTimes.clear();
    contactSequence.clear();
    for (auto& s : stances) s.clear();
    for (auto& s : swings) s.clear();
}

void buildTrajectoryPreview(const PreviewSnapshot& s, double horizon, TrajectoryPreview& out) {
    out.clear();
    out.t0 = s.time;
    out.horizon = horizon;
    const double tEndHorizon = s.time + horizon;

    Gait gait = s.gait;   // private copy: the real scheduler is not touched
    gait.setPrintEnabled(false);
    Robot<double> robot;
    EstimatorData est;    // predicted estimator state: only the fields read by FootEndPos are filled
    est.pos = s.pos;
    est.rpy = Eigen::Vector3d(0.0, 0.0, s.yaw);
    est.vWorld = Eigen::Vector3d::Zero();
    est.omegaWorld = Eigen::Vector3d(0.0, 0.0, s.wzCmd);
    est.groundNormal = s.groundNormal;
    est.groundOffset = s.groundOffset;
    FootEndPos footEndPos(&robot, &gait, &est);   // same foot end position calculation as Trajectory::run(), on the copied gait
    double gaitTime = s.gaitTime;   // advanced exactly as in Trajectory::run(), so the contact timing is identical
    const long nSteps = std::lround(horizon / s.dT);

    // Base prediction: moves with the commanded velocity and yaw rate (as the trajectory layer assumes)
    Eigen::Vector3d pos = s.pos;
    double yaw = s.yaw;

    std::array<int, 4> prev = s.contact;
    std::array<Eigen::Vector3d, 4> target;   // latest swing target of each leg (value at its last swing tick)
    // Legs in the air at the snapshot keep the target of the trajectory layer (s.pf): it is planned with the measured
    // base velocity, so it moves with a disturbance. Later swings are planned here with the commanded velocity.
    std::array<bool, 4> runningSwing;
    out.contactSequence.push_back(prev);
    for (int i = 0; i < 4; i++) {
        if (prev[i] == 1) {
            out.stances[i].push_back({s.time, tEndHorizon, s.pFootMeasured[i], true});
        } else {
            out.swings[i].push_back(currentSwing(gait, i, s.time, s.p0[i], s.pf[i]));
        }
        target[i] = s.pf[i];
        runningSwing[i] = prev[i] == 0;
    }

    for (long k = 1; k <= nSteps; k++) {
        gait.run(gaitTime, s.dT);
        gaitTime += s.dT;
        const double t = s.time + k * s.dT;

        // predicted estimator state at tick k
        const Eigen::Matrix3d R = RotateYaw(yaw - s.yaw) * s.rBody2World;
        Eigen::Vector3d vCmd = R * s.vBodyCmd;    // same construction as Trajectory::run(): Vcmd = R vBody, Vcmd(2) = wz
        vCmd(2) = s.wzCmd;
        pos.head<2>() += vCmd.head<2>() * s.dT;
        pos(2) -= (s.groundNormal(0)*vCmd(0) + s.groundNormal(1)*vCmd(1))/s.groundNormal(2) * s.dT;   // stays at the same height above the ground
        yaw += s.wzCmd * s.dT;
        est.pos = pos;
        est.rpy(2) = yaw;
        est.vWorld.head<2>() = vCmd.head<2>();

        const std::array<int, 4> cur = gait.getContactStates();
        const std::array<double, 4> phase = gait.getPhase();
        bool changed = false;
        for (int i = 0; i < 4; i++) {
            if (cur[i] == 1) runningSwing[i] = false;
            if (cur[i] == 0 && !runningSwing[i]) {
                // the trajectory layer re-plans the target every swing tick; the last one is where the foot lands
                footEndPos.calcStride(i, vCmd, phase[i]);
                target[i] = pos + footEndPos.getStrideLength();
                // on the estimated ground plane (as Trajectory::run())
                target[i](2) = footEndPos.getGroundHeight(target[i](0), target[i](1));
                if (prev[i] == 0 && !out.swings[i].empty()) out.swings[i].back().target = target[i];
            }
            if (cur[i] == 0 && prev[i] == 1) {           // lift-off
                // the swing starts where the foot stood (always known: a leg in the air at the snapshot lands first)
                const Eigen::Vector3d start = out.stances[i].empty() ? s.p0[i] : out.stances[i].back().pos;
                if (!out.stances[i].empty()) out.stances[i].back().tEnd = t;
                out.swings[i].push_back(currentSwing(gait, i, t, start, target[i]));
            } else if (cur[i] == 1 && prev[i] == 0) {    // touchdown
                out.stances[i].push_back({t, tEndHorizon, target[i], false});
            }
            changed |= (cur[i] != prev[i]);
        }
        if (changed) {
            out.eventTimes.push_back(t);
            out.contactSequence.push_back(cur);
        }
        prev = cur;
    }
}
