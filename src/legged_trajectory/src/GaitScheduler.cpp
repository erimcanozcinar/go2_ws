#include "legged_trajectory/GaitScheduler.hpp"
#include <iostream>

Gait::Gait(double dt_, bool verbose) : dt(dt_) {
    if (verbose) std::cout << "Sampling rate of Gait Scheduler: " << 1/dt << " Hz" << std::endl;
    //            type       name         period stance  offsets RF   LF   RB   LB
    gaits[STAND]     = {STAND,     "Stand",     0.50, 1.00, {0.0, 0.0, 0.0, 0.0}};
    gaits[TROT_WALK] = {TROT_WALK, "Trot Walk", 0.56, 0.60, {0.0, 0.5, 0.5, 0.0}};
    gaits[TROT]      = {TROT,      "Trot",      0.56, 0.50, {0.0, 0.5, 0.5, 0.0}};
    gaits[TROT_RUN]  = {TROT_RUN,  "Trot Run",  0.40, 0.35, {0.0, 0.5, 0.5, 0.0}};
    for (auto& L : legs) evalLeg(L, gaits[STAND], 0.0);
}

void Gait::switchGait(int newGait) {
    if (newGait >= STAND && newGait <= TROT_RUN) requested = newGait;
}

bool Gait::anyFinishing() const {
    for (const auto& L : legs) if (L.finishing) return true;
    return false;
}

// Fill a leg's state for gait g at leg phase p
void Gait::evalLeg(LegPhase& L, const GaitParams& g, double p) const {
    const double sw = g.switchingPhase;
    L.phase = p;
    L.stancePeriod = g.period * sw;
    L.swingPeriod  = g.period * (1.0 - sw);
    if (p < sw) {
        L.contact = 1;
        L.phaseStance = p / sw;
        L.timeStanceRemaining = g.period * (sw - p);
        L.phaseSwing = 0.0;
        L.timeSwingRemaining = 0.0;
    } else {
        L.contact = 0;
        L.phaseStance = 0.0;
        L.timeStanceRemaining = 0.0;
        L.phaseSwing = (p - sw) / (1.0 - sw);
        L.timeSwingRemaining = g.period * (1.0 - p);
    }
}

void Gait::run() {
    const GaitParams& old = gaits[current];
    changed = false;

    // 1) advance the shared clock (frozen in STAND)
    prevPhase = phase;
    if (old.type != STAND) {
        phase += dt / old.period;
        if (phase >= 1.0) phase -= 1.0;                     // wrap at exactly 1.0
    }
    // A pair touches down when the clock crosses 0.5 or wraps: detect the crossing, not equality
    const bool pairTouchDown = (old.type != STAND) &&
                               ((prevPhase < 0.5 && phase >= 0.5) || phase < prevPhase);
    canGaitChange = (old.type == STAND) || pairTouchDown;

    // Per-leg state of the OLD gait at the new clock value (needed to decide the hand-over)
    std::array<LegPhase, 4> oldState = legs;
    for (int i = 0; i < 4; i++) {
        oldState[i].contactPrev = legs[i].contact;
        if (!legs[i].finishing) evalLeg(oldState[i], old, std::fmod(phase + old.offset[i], 1.0));
    }

    // 2) apply a pending request at a safe instant
    std::array<bool, 4> assigned = {false, false, false, false};
    if (requested != current && canGaitChange && !anyFinishing()) {
        const GaitParams& next = gaits[requested];
        if (old.type == STAND) phase = 0.0;                 // all feet down: start with pair RF/LB touching down
        for (int i = 0; i < 4; i++) {
            LegPhase probe = legs[i];
            evalLeg(probe, next, std::fmod(phase + next.offset[i], 1.0));
            const bool oldSwing = (oldState[i].contact == 0);
            if (oldSwing && probe.contact == 1) {
                // would be put on the ground mid-air: finish the old swing first
                legs[i].finishing = true;
                legs[i].finishGait = old;
                legs[i].phase = oldState[i].phase;
            } else if (probe.contact == 0) {
                // swing in the new gait, possibly already part-way through: plan it over the remaining
                // swing time; if the foot was already swinging, restart from its current desired position
                legs[i].swingStart = probe.phaseSwing;
                legs[i].reanchor = oldSwing;
                assigned[i] = true;
            }
        }
        current = requested;
        changed = true;
    }

    // 3) evaluate every leg in the (possibly new) gait
    const GaitParams& g = gaits[current];
    for (int i = 0; i < 4; i++) {
        LegPhase& L = legs[i];
        if (!assigned[i]) L.reanchor = false;
        L.contactPrev = oldState[i].contactPrev;

        if (L.finishing) {
            const GaitParams& f = L.finishGait;
            double p = L.phase + (changed ? 0.0 : dt / f.period);
            if (p >= 1.0) {                                 // old swing done -> join the current gait
                L.finishing = false;
                evalLeg(L, g, std::fmod(phase + g.offset[i], 1.0));
                if (L.contact == 0) { L.swingStart = L.phaseSwing; L.reanchor = true; assigned[i] = true; }
            } else {
                evalLeg(L, f, p);
            }
        } else {
            evalLeg(L, g, std::fmod(phase + g.offset[i], 1.0));
        }

        if (L.contact == 0 && L.contactPrev == 1 && !assigned[i]) L.swingStart = 0.0;   // normal lift-off
        L.touchDown = (L.contact == 1 && L.contactPrev == 0);
        L.liftOff   = (L.contact == 0 && L.contactPrev == 1);
    }
}
