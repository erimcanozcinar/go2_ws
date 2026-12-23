#include "legged_trajectory/GaitScheduler.hpp"

void Gait::calcGait(const GaitParams& gait, double time, int leg, double& normalT, int& contact, double& phase) const {
    const double period = gait.period;
    const double stRatio = gait.stRatio;
    const std::array<double, 4>& offset = gait.offset;

    normalT = std::fmod(time + period - period*offset[leg], period) / period;
    if (normalT < stRatio) {
        contact = 1;
        phase = normalT / stRatio;
    } else {
        contact = 0;
        phase = (normalT - stRatio) / (1.0 - stRatio);
    }
}

void Gait::run(double time, double dt) {
    // Start a gait change, if one is requested and the previous change has finished
    const bool anySwitching = switching[0] || switching[1] || switching[2] || switching[3];
    if (gaitTypeReq != gaitType && !anySwitching) {
        // Between two gaits the change goes through STAND: first all legs land, then the requested gait starts
        const GaitType target = (gaitType != STAND && gaitTypeReq != STAND) ? STAND : gaitTypeReq;
        // From STAND the new cycle starts now. Otherwise the position in the cycle is kept (the periods may differ)
        double startTimeNew = time;
        if (gaitType != STAND) {
            const double period = gaits[gaitType].period;
            const double normalT0 = std::fmod(time - startTime, period) / period;
            startTimeNew = time - normalT0*gaits[target].period;
        }
        gaitTypePrev = gaitType;
        startTimePrev = startTime;
        gaitType = target;
        startTime = startTimeNew;
        switching.fill(true);
        if (printEnabled) std::cout << "Gait: " << gaits[gaitType].name << std::endl;
    }

    for (int leg = 0; leg < 4; leg++) {
        calcGait(gaits[gaitType], time - startTime, leg, normalT[leg], contact[leg], phase[leg]);

        if (switching[leg]) {
            double normalTPrev, phasePrev;
            int contactPrev;
            calcGait(gaits[gaitTypePrev], time - startTimePrev, leg, normalTPrev, contactPrev, phasePrev);
            if (contact[leg] == 1 && contactPrev == 1) {
                switching[leg] = false;     // in stance in both gaits: follow the new gait from now on
            } else {
                normalT[leg] = normalTPrev;
                contact[leg] = contactPrev;
                phase[leg] = phasePrev;
            }
        }
    }
}
