#ifndef GAITSCHEDULER_HPP
#define GAITSCHEDULER_HPP

#include <array>
#include <cmath>
#include <iostream>

enum GaitType {
    STAND,
    TROT_WALK,
    TROT,
    TROT_RUN,
    PRONK,
    BOUND
};

// Parameters of one gait. Legs: RF, LF, RB, LB
struct GaitParams {
    const char* name;
    double period;                  // [s]
    double stRatio;                 // stance fraction of the cycle (1.0 = always in contact)
    std::array<double, 4> offset;   // per-leg phase offset
};

// Time based gait scheduler
class Gait {
public:
    Gait() = default;

    // Requests a gait. run() starts the change at its next call, or after the change in progress has finished
    void setGaitType(int type) { if (type >= STAND && type <= BOUND) gaitTypeReq = static_cast<GaitType>(type); }

    // Evaluates the gait at the given time [s]. dt: control period [s]
    // Gait change: each leg keeps following the previous gait until it is in stance in both gaits, then it
    // follows the new one. So a swing is always finished and a new swing always starts from its beginning.
    // A change between two gaits goes through STAND: first all legs land, then the requested gait starts.
    void run(double time, double dt);
    // false: the gait name is not printed on a gait change (used by the copy stepped in the horizon preview)
    void setPrintEnabled(bool enabled) { printEnabled = enabled; }

    GaitType getGaitType() const { return gaitType; }
    const char* getGaitName() const { return gaits[gaitType].name; }
    std::array<int, 4> getContactStates() const { return contact; }
    std::array<double, 4> getPhase() const { return phase; }    // stance legs: stance phase, swing legs: swing phase, [0,1)
    double getGaitPeriod() const { return gaits[gaitType].period; }
    double getStancePeriod() const { return gaits[gaitType].period * gaits[gaitType].stRatio; }
    double getSwingPeriod() const { return gaits[gaitType].period * (1.0 - gaits[gaitType].stRatio); }
    // Per leg: of the gait this leg currently follows (the previous gait while the leg is still switching)
    double getStancePeriod(int leg) const { return legGait(leg).period * legGait(leg).stRatio; }
    double getSwingPeriod(int leg) const { return legGait(leg).period * (1.0 - legGait(leg).stRatio); }

private:
    // Indexed by GaitType
    std::array<GaitParams, 6> gaits = {{
        // name         period  stRatio  offset(RF, LF, RB, LB)
        {"Stand"      ,  0.50,   1.00,  {0.00, 0.00, 0.00, 0.00}},   // STAND
        {"Trot Walk"  ,  0.48,   0.54,  {0.00, 0.50, 0.50, 0.00}},   // TROT_WALK
        {"Trot"       ,  0.48,   0.50,  {0.00, 0.50, 0.50, 0.00}},   // TROT
        {"Trot Run"   ,  0.31,   0.39,  {0.00, 0.50, 0.50, 0.00}},   // TROT_RUN
        {"Pronk"      ,  0.40,   0.70,  {0.00, 0.00, 0.00, 0.00}},   // PRONK
        {"Bound"      ,  0.40,   0.40,  {0.00, 0.00, 0.50, 0.50}},   // BOUND
    }};
    GaitType gaitType = STAND;          // current gait
    GaitType gaitTypePrev = STAND;      // gait before the last change
    GaitType gaitTypeReq = STAND;       // requested gait
    double startTime = 0.0;             // time at which the cycle of the current gait starts [s]
    double startTimePrev = 0.0;         // same for the previous gait
    bool printEnabled = true;
    std::array<bool, 4> switching = {false, false, false, false};   // true: leg still follows the previous gait

    std::array<double, 4> normalT = {0.0, 0.0, 0.0, 0.0};   // normalized time in the gait cycle, [0,1)
    std::array<int, 4> contact = {1, 1, 1, 1};              // 1: stance, 0: swing
    std::array<double, 4> phase = {0.0, 0.0, 0.0, 0.0};

    const GaitParams& legGait(int leg) const { return gaits[switching[leg] ? gaitTypePrev : gaitType]; }
    // One leg of one gait at the given time (measured from the start of the gait's cycle)
    void calcGait(const GaitParams& gait, double time, int leg, double& normalT, int& contact, double& phase) const;
};

#endif
