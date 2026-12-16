#ifndef GAITSCHEDULER_HPP
#define GAITSCHEDULER_HPP

#include <array>
#include <cmath>
#include <string>

enum GaitType {
    STAND,
    TROT_WALK,
    TROT,
    TROT_RUN
};

// One gait = period, stance fraction and per-leg phase offsets (legs: RF, LF, RB, LB)
struct GaitParams {
    GaitType type;
    std::string name;
    double period;                  // [s]
    double switchingPhase;          // stance fraction of the cycle (1.0 = always in contact)
    std::array<double, 4> offset;   // per-leg phase offset
};

// Per-leg state derived from the shared gait clock
struct LegPhase {
    double phase = 0.0;             // leg phase in [0,1)
    int contact = 1, contactPrev = 1;
    double phaseStance = 0.0, timeStanceRemaining = 0.0;
    double phaseSwing = 0.0, timeSwingRemaining = 0.0;
    double stancePeriod = 0.0, swingPeriod = 0.0;
    bool touchDown = false, liftOff = false;

    // Gait switch support
    bool finishing = false;         // finishing a swing of the previous gait before joining the new one
    GaitParams finishGait{};        //   ... with these timings
    double swingStart = 0.0;        // phaseSwing at which the current swing started (0 for a normal swing)
    bool reanchor = false;          // true in the tick a switch put this leg into a (re)started swing
};

class Gait {
public:
    Gait(double dt_ = 0.001, bool verbose = true);   // verbose=false: no console output (e.g. preview copies)

    // Call every control tick, also in STAND. Order: switchGait(request) then run().
    void switchGait(int newGait);   // only stores the request; run() applies it at a safe instant
    void run();

    GaitType getGaitType() const { return gaits[current].type; }
    std::string getGaitName() const { return gaits[current].name; }
    double getGaitPeriod() const { return gaits[current].period; }
    double getSwitchingPhase() const { return gaits[current].switchingPhase; }
    double getSwingPeriod() const { return gaits[current].period * (1.0 - gaits[current].switchingPhase); }
    double getStancePeriod() const { return gaits[current].period * gaits[current].switchingPhase; }
    bool gaitChanged() const { return changed; }

    // Per leg
    double getPhase(int leg) const { return legs[leg].phase; }
    int getContactState(int leg) const { return legs[leg].contact; }
    int getContactStatePrev(int leg) const { return legs[leg].contactPrev; }
    double getPhaseSwing(int leg) const { return legs[leg].phaseSwing; }
    double getTimeSwingRemaining(int leg) const { return legs[leg].timeSwingRemaining; }
    double getPhaseStance(int leg) const { return legs[leg].phaseStance; }
    double getTimeStanceRemaining(int leg) const { return legs[leg].timeStanceRemaining; }
    double getSwingPeriod(int leg) const { return legs[leg].swingPeriod; }
    double getStancePeriod(int leg) const { return legs[leg].stancePeriod; }
    double getSwingStart(int leg) const { return legs[leg].swingStart; }
    bool getSwingReanchor(int leg) const { return legs[leg].reanchor; }
    bool getTouchDown(int leg) const { return legs[leg].touchDown; }
    bool getLiftOff(int leg) const { return legs[leg].liftOff; }

    bool canGaitChange = false;     // true in ticks where a pair touches down (a switch may happen)

private:
    double dt;
    double phase = 0.0, prevPhase = 0.0;    // shared gait clock in [0,1)
    std::array<GaitParams, 4> gaits;        // indexed by GaitType
    int current = STAND, requested = STAND;
    bool changed = false;
    std::array<LegPhase, 4> legs;

    void evalLeg(LegPhase& L, const GaitParams& g, double legPhase) const;
    bool anyFinishing() const;
};

#endif
