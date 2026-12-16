// Robot-free test of the SRB MPC: no ROS controller, no Gazebo.
// The plant is the SRB model itself (RK4), the MPC runs at 100 Hz with warm-started SQP iterations.
//   1) Stand: four feet down, zero velocity reference, small initial perturbation
//   2) Fixed trot schedule in place (period 0.56 s, duty 0.5, pairs RF+LH / LF+RH, same as GaitScheduler TROT)
// Usage: srb_mpc_standalone [taskFile] [urdfFile]

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <numeric>
#include <vector>

#include <ocs2_oc/oc_data/PrimalSolution.h>

#include "legged_common/kinematics.hpp"
#include "legged_mpc/SrbDynamics.h"
#include "legged_mpc/SrbFlowMap.h"
#include "legged_mpc/SrbMpcInterface.h"

using namespace legged_mpc;
using ocs2::scalar_t;
using ocs2::vector_t;

namespace {

constexpr double kMpcPeriod = 0.01;  // MPC update period in the closed-loop test [s]
constexpr double kSimDt = 0.002;     // plant integration step [s]
constexpr size_t kTimingWarmup = 5;  // first solves are excluded from the timing statistics

struct Scenario {
  std::string name;
  ocs2::ModeSchedule modeSchedule;
  FootholdPlan footholds;
  vector_t x0, xRef;
  double duration;
};

struct ForceStats {
  // stance: (sum f_z) / (m g) over checked nodes
  double sumFzMin = 1e9, sumFzMax = -1e9, sumFzMean = 0.0;
  size_t nNodes = 0;
  double maxHorizontal = 0.0;    // max |f_x|,|f_y| of stance legs
  double maxSwingForce = 0.0;    // max |f| of swing legs
  double maxFrictionViol = -1e9; // max over stance legs of max(|f_t| - mu f_z, fMin - f_z, f_z - fMax); <= 0 means satisfied
  double minStanceFz = 1e9;
};

vector_t integrateRk4(const vector_t& x, const vector_t& u, const vector_t& params, double g, double dt) {
  const vector_t k1 = srbFlowMap<double>(x, u, params, g);
  const vector_t k2 = srbFlowMap<double>(x + 0.5 * dt * k1, u, params, g);
  const vector_t k3 = srbFlowMap<double>(x + 0.5 * dt * k2, u, params, g);
  const vector_t k4 = srbFlowMap<double>(x + dt * k3, u, params, g);
  return x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

bool nearEvent(double t, const std::vector<scalar_t>& eventTimes) {
  for (double te : eventTimes) {
    if (std::abs(t - te) < 1e-6) return true;
  }
  return false;
}

void accumulateForceStats(const ocs2::PrimalSolution& sol, const ocs2::ModeSchedule& ms, double mg, double mu, double fMin,
                          double fMax, ForceStats& s) {
  double sum = s.sumFzMean * s.nNodes;
  for (size_t k = 0; k < sol.timeTrajectory_.size(); k++) {
    const double t = sol.timeTrajectory_[k];
    if (nearEvent(t, ms.eventTimes)) continue;  // pre-event nodes carry no meaningful input
    const vector_t& u = sol.inputTrajectory_[k];
    const size_t mode = ms.modeAtTime(t);
    double fzSum = 0.0;
    for (size_t i = 0; i < NUM_LEGS; i++) {
      const Eigen::Vector3d f = u.segment<3>(3 * i);
      if ((mode >> i) & 1u) {
        fzSum += f.z();
        s.maxHorizontal = std::max({s.maxHorizontal, std::abs(f.x()), std::abs(f.y())});
        s.minStanceFz = std::min(s.minStanceFz, f.z());
        s.maxFrictionViol = std::max({s.maxFrictionViol, std::abs(f.x()) - mu * f.z(), std::abs(f.y()) - mu * f.z(), fMin - f.z(),
                                      f.z() - fMax});
      } else {
        s.maxSwingForce = std::max(s.maxSwingForce, f.norm());
      }
    }
    s.sumFzMin = std::min(s.sumFzMin, fzSum / mg);
    s.sumFzMax = std::max(s.sumFzMax, fzSum / mg);
    sum += fzSum / mg;
    s.nNodes++;
  }
  s.sumFzMean = (s.nNodes > 0) ? sum / s.nNodes : 0.0;
}

void printTiming(const std::vector<double>& ms) {
  if (ms.size() <= kTimingWarmup) return;
  std::vector<double> v(ms.begin() + kTimingWarmup, ms.end());
  std::sort(v.begin(), v.end());
  const double mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
  const double p50 = v[v.size() / 2];
  const double p95 = v[std::min(v.size() - 1, static_cast<size_t>(0.95 * v.size()))];
  std::printf("  SQP solve time [ms] (n=%zu, warm start, %s): mean %.2f  median %.2f  p95 %.2f  max %.2f  (first solve %.2f)\n",
              v.size(), "1 iteration", mean, p50, p95, v.back(), ms.front());
}

bool runScenario(const SrbMpcInterface& iface, const Scenario& sc, bool stationaryCheck) {
  std::printf("\n==== %s ====\n", sc.name.c_str());
  const auto& mp = iface.getModelParams();
  const double mg = mp.mass * mp.gravity;
  const auto& fc = iface.frictionConfig();

  auto refMgr = iface.getReferenceManagerPtr();
  refMgr->setModeSchedule(sc.modeSchedule);
  refMgr->setTargetTrajectories(ocs2::TargetTrajectories({0.0}, {sc.xRef}, {iface.getNominalInput(MODE_STANCE)}));
  refMgr->setFootholdPlan(sc.footholds);

  auto mpc = iface.makeMpc();
  const vector_t constParams = makeSrbConstantParams(mp);

  vector_t x = sc.x0;
  double t = 0.0;
  std::vector<double> solveMs;
  ForceStats allStats;
  ocs2::PrimalSolution sol;
  bool nanFound = false;
  double zMin = 1e9, zMax = -1e9, rpMax = 0.0;

  const size_t nSteps = static_cast<size_t>(std::round(sc.duration / kMpcPeriod));
  for (size_t k = 0; k < nSteps; k++) {
    const auto tic = std::chrono::steady_clock::now();
    const bool ok = mpc->run(t, x);
    const auto toc = std::chrono::steady_clock::now();
    solveMs.push_back(std::chrono::duration<double, std::milli>(toc - tic).count());
    if (!ok) {
      std::printf("  mpc->run returned false at t=%.3f\n", t);
      return false;
    }
    mpc->getSolverPtr()->getPrimalSolution(t + mpc->settings().timeHorizon_, &sol);
    for (const auto& u : sol.inputTrajectory_) nanFound |= !u.allFinite();
    for (const auto& xs : sol.stateTrajectory_) nanFound |= !xs.allFinite();
    if (k >= kTimingWarmup) accumulateForceStats(sol, sc.modeSchedule, mg, fc.frictionCoefficient, fc.fMin, fc.fMax, allStats);

    // closed loop: apply the open-loop MPC input on the SRB plant until the next MPC update
    for (double tau = 0.0; tau < kMpcPeriod - 1e-9; tau += kSimDt) {
      const vector_t u = sol.controllerPtr_->computeInput(t, x);
      vector_t params = constParams;
      for (size_t i = 0; i < NUM_LEGS; i++) params.segment<3>(PARAM_FOOT + 3 * i) = sc.footholds.getFoothold(i, t);
      x = integrateRk4(x, u, params, mp.gravity, kSimDt);
      t += kSimDt;
    }
    zMin = std::min(zMin, x(IDX_POS + 2));
    zMax = std::max(zMax, x(IDX_POS + 2));
    rpMax = std::max({rpMax, std::abs(x(IDX_EULER + 1)), std::abs(x(IDX_EULER + 2))});
    nanFound |= !x.allFinite();
  }

  bool pass = !nanFound;
  std::printf("  m g = %.3f N, mu = %.2f, NaN: %s\n", mg, fc.frictionCoefficient, nanFound ? "YES" : "no");
  std::printf("  closed loop: CoM z in [%.4f, %.4f] (ref %.4f), max |roll|,|pitch| = %.3f deg\n", zMin, zMax, sc.xRef(IDX_POS + 2),
              rpMax * 180.0 / M_PI);
  printTiming(solveMs);
  std::printf("  all solves after warm-up (%zu nodes): sum f_z / m g in [%.4f, %.4f], mean %.4f\n", allStats.nNodes, allStats.sumFzMin,
              allStats.sumFzMax, allStats.sumFzMean);
  std::printf("    max |f_x|,|f_y| stance = %.3f N, max |f| swing = %.2e N, min stance f_z = %.2f N, max friction/bound violation = %.3f N\n",
              allStats.maxHorizontal, allStats.maxSwingForce, allStats.minStanceFz, allStats.maxFrictionViol);

  if (stationaryCheck) {
    // last solution over the horizon: weight within 2 %, horizontal ~ 0, stationary
    ForceStats last;
    accumulateForceStats(sol, sc.modeSchedule, mg, fc.frictionCoefficient, fc.fMin, fc.fMax, last);
    double maxStateDev = 0.0, maxInputDev = 0.0;
    for (size_t k = 0; k < sol.timeTrajectory_.size(); k++) {
      maxStateDev = std::max(maxStateDev, (sol.stateTrajectory_[k] - sol.stateTrajectory_.front()).cwiseAbs().maxCoeff());
      maxInputDev = std::max(maxInputDev, (sol.inputTrajectory_[k] - sol.inputTrajectory_.front()).cwiseAbs().maxCoeff());
    }
    std::printf("  last solution (t = %.2f s, %zu nodes):\n", t, sol.timeTrajectory_.size());
    std::printf("    sum f_z / m g in [%.5f, %.5f]  -> %s (|err| <= 2 %%)\n", last.sumFzMin, last.sumFzMax,
                (std::abs(last.sumFzMin - 1.0) <= 0.02 && std::abs(last.sumFzMax - 1.0) <= 0.02) ? "PASS" : "FAIL");
    std::printf("    max |f_x|,|f_y| = %.4f N\n", last.maxHorizontal);
    std::printf("    stationarity over horizon: max |x(t) - x(t0)| = %.2e, max |u(t) - u(t0)| = %.2e N\n", maxStateDev, maxInputDev);
    Eigen::VectorXd devPerState = Eigen::VectorXd::Zero(STATE_DIM);
    for (const auto& xs : sol.stateTrajectory_) devPerState = devPerState.cwiseMax((xs - sol.stateTrajectory_.front()).cwiseAbs());
    std::printf("    per-state max |x(t) - x(t0)|: ");
    for (int i = 0; i < devPerState.size(); i++) std::printf("%.1e ", devPerState(i));
    std::printf("\n    plant x - x_ref at end: ");
    for (int i = 0; i < x.size(); i++) std::printf("%.1e ", x(i) - sc.xRef(i));
    std::printf("\n    leg forces at t0 [N]: ");
    for (size_t i = 0; i < NUM_LEGS; i++) {
      std::printf("(%.2f %.2f %.2f) ", sol.inputTrajectory_.front()(3 * i), sol.inputTrajectory_.front()(3 * i + 1),
                  sol.inputTrajectory_.front()(3 * i + 2));
    }
    std::printf("\n");
    pass = pass && std::abs(last.sumFzMin - 1.0) <= 0.02 && std::abs(last.sumFzMax - 1.0) <= 0.02;
  }
  return pass;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string taskFile = (argc > 1) ? argv[1] : LEGGED_MPC_TASK_FILE;
  const std::string urdfFile = (argc > 2) ? argv[2] : GO2_URDF_FILE;

  const auto tic = std::chrono::steady_clock::now();
  SrbMpcInterface iface(taskFile, urdfFile, true);
  const auto toc = std::chrono::steady_clock::now();
  std::printf("Interface setup (incl. CppAD code generation if recompiled): %.1f s\n",
              std::chrono::duration<double>(toc - tic).count());

  const auto& mp = iface.getModelParams();
  const vector_t xNom = iface.getNominalState();

  // Nominal footholds: kinematics normal stand, ground at z = 0 (base at nominalBaseHeight)
  Robot<double> robot;
  const Leg<double>* legs[4] = {&robot._RF, &robot._LF, &robot._RB, &robot._LB};
  std::array<Eigen::Vector3d, NUM_LEGS> footNominal;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    footNominal[i] = Eigen::Vector3d(0.0, 0.0, mp.nominalBaseHeight) + legs[i]->footPosBodyNormalStand;
    footNominal[i].z() = 0.0;
  }

  // 1) Stand
  Scenario stand;
  stand.name = "Stand (4 feet, zero velocity reference)";
  stand.modeSchedule = ocs2::ModeSchedule({}, {MODE_STANCE});
  for (size_t i = 0; i < NUM_LEGS; i++) stand.footholds.legs[i].push_back({-1.0, 1e3, footNominal[i]});
  stand.xRef = xNom;
  stand.x0 = xNom;
  stand.x0(IDX_POS + 2) -= 0.01;          // 1 cm low
  stand.x0(IDX_EULER + 2) += 2.0 * M_PI / 180.0;  // 2 deg roll
  stand.duration = 3.0;

  // 2) Trot in place: RF+LH (mode 9) then LF+RH (mode 6), half period 0.28 s
  Scenario trot;
  trot.name = "Trot in place (period 0.56 s, duty 0.5)";
  const double halfPeriod = 0.28;
  const double duration = 4.0;
  std::vector<scalar_t> events;
  std::vector<size_t> modes{0b1001};
  for (int k = 1; k * halfPeriod < duration + 2.0; k++) {
    events.push_back(k * halfPeriod);
    modes.push_back((k % 2 == 0) ? 0b1001 : 0b0110);
  }
  trot.modeSchedule = ocs2::ModeSchedule(events, modes);
  for (size_t i = 0; i < NUM_LEGS; i++) {
    // stance segments of leg i from the schedule
    double segStart = -1.0;
    bool inStance = (modes[0] >> i) & 1u;
    for (size_t e = 0; e < events.size(); e++) {
      const bool next = (modes[e + 1] >> i) & 1u;
      if (inStance && !next) trot.footholds.legs[i].push_back({segStart, events[e], footNominal[i]});
      if (!inStance && next) segStart = events[e];
      inStance = next;
    }
    if (inStance) trot.footholds.legs[i].push_back({segStart, 1e3, footNominal[i]});
  }
  trot.xRef = xNom;
  trot.x0 = xNom;
  trot.duration = duration;

  // 3) Stand, recovering from a strong push: initial CoM velocity 1.0 m/s forward, 0.6 m/s sideways, 1 rad/s yaw rate.
  //    The fastest recovery wants horizontal forces beyond mu f_z, so the friction pyramid is active.
  //    (A push during the in-place trot is not a valid test here: the footholds are fixed, so the body would leave
  //    its support polygon; foothold adaptation comes from the trajectory layer later.)
  Scenario push = stand;
  push.name = "Stand, push recovery (v0 = [1.0, 0.6] m/s, yaw rate 1 rad/s)";
  push.x0 = xNom;
  push.x0(IDX_VEL + 0) = 1.0;
  push.x0(IDX_VEL + 1) = 0.6;
  push.x0(IDX_OMEGA + 2) = 1.0;

  const bool standOk = runScenario(iface, stand, true);
  const bool trotOk = runScenario(iface, trot, false);
  const bool pushOk = runScenario(iface, push, false);
  std::printf("\nRESULT: stand %s, trot %s, push %s\n", standOk ? "ok" : "FAILED", trotOk ? "ok" : "FAILED", pushOk ? "ok" : "FAILED");
  return (standOk && trotOk && pushOk) ? 0 : 1;
}
