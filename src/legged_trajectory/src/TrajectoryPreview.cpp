#include "legged_trajectory/TrajectoryPreview.hpp"

#include <algorithm>
#include <cmath>

#include "legged_common/matTools.hpp"
#include "legged_trajectory/ComTrajectory.hpp"
#include "legged_trajectory/Trajectory.hpp"

std::array<int, 4> TrajectoryPreview::contactAt(double t) const {
    const auto it = std::upper_bound(eventTimes.begin(), eventTimes.end(), t);
    return contactSequence[static_cast<size_t>(it - eventTimes.begin())];
}

namespace {
// Swing that leg i of the gait is in at time t
SwingPreview currentSwing(const Gait& gait, int i, double t, bool restarted) {
    const double elapsed = (gait.getPhaseSwing(i) - gait.getSwingStart(i)) * gait.getSwingPeriod(i);
    return {t - elapsed, t + gait.getTimeSwingRemaining(i), restarted};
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
    const long nSteps = std::lround(horizon / s.dT);

    // Base prediction: moves with the commanded velocity and yaw rate (as the trajectory layer assumes)
    Eigen::Vector3d pos = s.pos;
    double yaw = s.yaw;
    const double zCom = s.pos(2);

    std::array<int, 4> prev = s.contact;
    std::array<double, 4> lastStanceZ;
    std::array<Eigen::Vector3d, 4> target;   // latest swing target of each leg (value at its last swing tick)
    out.contactSequence.push_back(prev);
    for (int i = 0; i < 4; i++) {
        if (prev[i] == 1) {
            out.stances[i].push_back({s.time, tEndHorizon, s.pFootMeasured[i], true});
            lastStanceZ[i] = s.pFootMeasured[i](2);
        } else {
            lastStanceZ[i] = s.p0[i](2);
            out.swings[i].push_back(currentSwing(gait, i, s.time, false));
        }
        target[i] = s.pf[i];
    }

    for (long k = 1; k <= nSteps; k++) {
        gait.run();
        const double t = s.time + k * s.dT;

        // predicted estimator state at tick k
        const Eigen::Matrix3d R = RotateYaw(yaw - s.yaw) * s.rBody2World;
        Eigen::Vector3d vCmd = R * s.vBodyCmd;    // same construction as trajGeneration(): Vcmd = R vBody, Vcmd(2) = wz
        vCmd(2) = s.wzCmd;
        pos.head<2>() += vCmd.head<2>() * s.dT;
        yaw += s.wzCmd * s.dT;

        std::array<int, 4> cur;
        bool changed = false;
        for (int i = 0; i < 4; i++) {
            cur[i] = gait.getContactState(i);
            if (cur[i] == 0) {
                // the trajectory layer re-plans the target every swing tick; the last one is where the foot lands
                const Eigen::Vector3d stride = ComTrajectory::strideFormula(vCmd, vCmd.head<2>(), gait.getTimeSwingRemaining(i),
                                                                            gait.getStancePeriod(i), zCom);
                Eigen::Vector3d pRobotFrame = s.footFrameBody[i], pYawCorrected;
                target[i] = Trajectory::swingFootTarget(pRobotFrame, pYawCorrected, s.yShift[i], s.vBodyCmd(0), s.wzCmd,
                                                        gait.getStancePeriod(i), pos, yaw, stride);
                target[i](2) = lastStanceZ[i];
            }
            if (cur[i] == 0 && prev[i] == 1) {           // lift-off
                if (!out.stances[i].empty()) out.stances[i].back().tEnd = t;
                out.swings[i].push_back(currentSwing(gait, i, t, false));
            } else if (cur[i] == 1 && prev[i] == 0) {    // touchdown
                out.stances[i].push_back({t, tEndHorizon, target[i], false});
                lastStanceZ[i] = target[i](2);
            } else if (cur[i] == 0 && gait.getSwingReanchor(i)) {   // gait switch: swing restarted in the air
                out.swings[i].push_back(currentSwing(gait, i, t, true));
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
