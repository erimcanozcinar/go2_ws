// Robot-free test of the centroidal MPC: no ROS controller, no Gazebo.
// The plant is the model itself (centroidal dynamics + joint integrators, RK4), the MPC runs at 100 Hz, warm started, with
// the SQP iterations of the task file.
//   1) Stand, small initial perturbation
//   2) Trot in place (period 0.56 s, duty 0.5, pairs RF+LH / LF+RH, same as GaitScheduler TROT)
//   3) Trot with a 0.5 m/s forward reference
//   4) Trot in place with an initial lateral velocity of +-0.5 m/s (push)
// As in the controller outside STAND, the horizontal position and yaw reference starts at the current state.
// Usage: centroidal_mpc_standalone [taskFile] [urdfFile]

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <numeric>
#include <string>
#include <vector>

#include <ocs2_oc/oc_data/PrimalSolution.h>

#include "legged_mpc/CentroidalFlowMap.h"
#include "legged_mpc/CentroidalMpcInterface.h"

using namespace legged_mpc;
using ocs2::vector_t;
using Vec3 = Eigen::Vector3d;

namespace {

constexpr double kMpcPeriod = 0.01;   // MPC update period [s]
constexpr double kSimDt = 0.002;      // plant step = control period [s]
constexpr size_t kTimingWarmup = 5;   // first solves are excluded from the timing statistics
constexpr double kNearHorizon = 0.2;  // part of the prediction the controller can use (solution age limit 0.1 s) [s]
constexpr double kHalfPeriod = 0.28;  // trot swing = stance duration [s]
const char* kLegs[NUM_LEGS] = {"RF", "LF", "RH", "LH"};

struct Scenario {
  std::string name;
  bool trot = true;
  Vec3 vRef = Vec3::Zero();
  Vec3 v0 = Vec3::Zero();
  double duration = 4.0;
  bool perturb = false;
  bool strict = false;  // also check the stance foot velocity (acceptance criterion of the trot in place)
};

struct Touchdown {
  double t;
  size_t leg;
  Vec3 pos;      // foot point, world
  Vec3 fromHip;  // relative to the point below the hip (abad offset included), yaw frame
};

struct Result {
  bool solverOk = true, finite = true;
  std::vector<double> solveMs;
  // predicted trajectories (all nodes of all solves after the warm-up); "Near": the first kNearHorizon seconds only
  double stanceVel = 0, stanceVelNear = 0, swingHeight = 0, swingHeightNear = 0, swingForce = 0;
  double frictionViol = -1e9, fzViol = -1e9;
  double sumFzMin = 1e9, sumFzMax = -1e9, qDev = 0, dqMax = 0;
  Eigen::Vector3d qMargin = Vec3::Constant(1e9), dqMargin = Vec3::Constant(1e9);  // distance to the URDF limits per joint type
  double minSingular = 1e9;
  // plant, every control step
  double plantStanceVel = 0, plantSwingHeight = 0, plantLandingHeight = 0, plantStanceSlip = 0, zMin = 1e9, zMax = -1e9, rpMax = 0;
  std::vector<Touchdown> touchdowns;
  std::vector<double> time, vx, vy;
  double qEndDev = 0, dqEnd = 0, lastFzMin = 1e9, lastFzMax = -1e9;
};

// Foot points and their velocities for a state and input of the centroidal model (double)
struct Feet {
  Eigen::Matrix<double, 3 * NUM_LEGS, 1> pos, vel;
  Feet(RigidBodyModel<double>& model, const vector_t& x, const vector_t& u) { centroidalFootKinematics<double>(model, x, u, pos, vel); }
  Vec3 p(size_t i) const { return pos.segment<3>(3 * i); }
  Vec3 v(size_t i) const { return vel.segment<3>(3 * i); }
};

Vec3 footPosition(size_t i, const vector_t& x) {
  return footPositionWorld<double>(i, Vec3(x.segment<3>(IDX_C_POS)), Vec3(x.segment<3>(IDX_C_EULER)), Vec3(x.segment<3>(IDX_C_Q + 3 * i)), Vec3(Vec3::Zero()));
}

Result runScenario(const CentroidalMpcInterface& iface, const Scenario& sc) {
  Result res;
  const auto& mp = iface.getModelParams();
  const double mg = mp.mass * mp.gravity;
  const auto& lim = iface.jointLimits();
  const auto& fc = iface.frictionConfig();
  static RigidBodyModel<double> model(iface.urdfFile(), ReferenceFrame::GLOBAL);  // plant and checks
  const double ground = iface.footRadius();  // foot point height on the ground

  // contact schedule and height profiles
  ocs2::ModeSchedule schedule({}, {MODE_STANCE});
  FootholdPlan plan;
  if (sc.trot) {
    schedule.modeSequence = {0b1001};
    for (int k = 1; k * kHalfPeriod < sc.duration + 2.0; k++) {
      schedule.eventTimes.push_back(k * kHalfPeriod - 0.5 * kSimDt);  // half a control step early, as in MpcBridge
      schedule.modeSequence.push_back((k % 2 == 0) ? 0b1001 : 0b0110);
    }
    for (size_t p = 0; p < schedule.modeSequence.size(); p++) {
      for (size_t i = 0; i < NUM_LEGS; i++) {
        if ((schedule.modeSequence[p] >> i) & 1u) continue;
        plan.swings[i].push_back({p * kHalfPeriod - 0.5 * kSimDt, (p + 1) * kHalfPeriod - 0.5 * kSimDt, ground, ground + iface.swingClearance(), ground});
      }
    }
  }
  auto refMgr = iface.getReferenceManagerPtr();
  refMgr->setModeSchedule(schedule);
  refMgr->setFootholdPlan(plan);

  auto mpc = iface.makeMpc();
  const double horizon = mpc->settings().timeHorizon_;
  const Vec3 contactOffset = iface.footRadius() * Vec3::UnitZ();
  const auto f = [&](const vector_t& x, const vector_t& u) { return vector_t(centroidalFlowMap<double>(model, x, u, contactOffset, mp.gravity)); };

  const vector_t xNom = iface.getNominalState();
  vector_t x = xNom;
  x.segment<3>(IDX_C_VCOM) += sc.v0;
  if (sc.perturb) {
    x(IDX_C_POS + 2) -= 0.01;
    x(IDX_C_EULER + 2) += 2.0 * M_PI / 180.0;
    // feet stay on the ground: joints from the inverse kinematics of the perturbed base
    for (size_t i = 0; i < NUM_LEGS; i++) {
      Leg<double> leg = makeLeg<double>(i);
      const auto R = bodyToWorldRotation<double>(Vec3(x.segment<3>(IDX_C_EULER)));
      const Vec3 base = x.segment<3>(IDX_C_POS);
      x.segment<3>(IDX_C_Q + 3 * i) = leg.calcJointPos(R.transpose() * (footPosition(i, xNom) - base) - leg.pHip2Body);
    }
  }

  ocs2::PrimalSolution sol;
  std::array<bool, NUM_LEGS> contact = modeToContactFlags(schedule.modeAtTime(0.0));
  std::array<Vec3, NUM_LEGS> stanceStart;
  for (size_t i = 0; i < NUM_LEGS; i++) stanceStart[i] = footPosition(i, x);

  double t = 0.0;
  const size_t nSteps = static_cast<size_t>(std::round(sc.duration / kMpcPeriod));
  for (size_t k = 0; k < nSteps; k++) {
    // reference: nominal height, level, constant velocity
    vector_t r0 = xNom;
    if (sc.trot) {
      r0.segment<2>(IDX_C_POS) = x.segment<2>(IDX_C_POS);
      r0(IDX_C_EULER) = x(IDX_C_EULER);
    }
    r0.segment<3>(IDX_C_VCOM) = sc.vRef;
    vector_t r1 = r0;
    r1.segment<3>(IDX_C_POS) += 2.0 * sc.vRef;
    const vector_t uRef = iface.getNominalInput(MODE_STANCE);
    refMgr->setTargetTrajectories(ocs2::TargetTrajectories({t, t + 2.0}, {r0, r1}, {uRef, uRef}));

    const auto tic = std::chrono::steady_clock::now();
    res.solverOk = mpc->run(t, x);
    res.solveMs.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tic).count());
    if (!res.solverOk) return res;
    mpc->getSolverPtr()->getPrimalSolution(t + horizon, &sol);

    // predicted trajectories; pre-event and terminal nodes have no input of their own (copied from the previous node)
    if (k >= kTimingWarmup) {
      res.lastFzMin = 1e9, res.lastFzMax = -1e9;
      for (size_t n = 0; n + 1 < sol.timeTrajectory_.size(); n++) {
        const double tn = sol.timeTrajectory_[n];
        const vector_t& xn = sol.stateTrajectory_[n];
        const vector_t& un = sol.inputTrajectory_[n];
        res.finite = res.finite && xn.allFinite() && un.allFinite();
        if (sol.timeTrajectory_[n + 1] - tn < 1e-6) continue;
        const size_t mode = schedule.modeAtTime(tn + 1e-5);
        double sumFz = 0.0;
        const Feet feet(model, xn, un);
        for (size_t i = 0; i < NUM_LEGS; i++) {
          const Vec3 force = un.segment<3>(3 * i);
          const Vec3 q = xn.segment<3>(IDX_C_Q + 3 * i), dq = un.segment<3>(IDX_C_DQ + 3 * i);
          if ((mode >> i) & 1u) {
            const double vFoot = feet.v(i).norm();
            res.stanceVel = std::max(res.stanceVel, vFoot);
            if (tn - t < kNearHorizon) res.stanceVelNear = std::max(res.stanceVelNear, vFoot);
            res.frictionViol = std::max({res.frictionViol, std::abs(force.x()) - fc.frictionCoefficient * force.z(),
                                         std::abs(force.y()) - fc.frictionCoefficient * force.z()});
            res.fzViol = std::max({res.fzViol, fc.fMin - force.z(), force.z() - fc.fMax});
            sumFz += force.z();
          } else {
            double h, hd;
            plan.getSwingHeight(i, tn, h, hd);
            const double hErr = std::abs(feet.p(i).z() - h);
            res.swingHeight = std::max(res.swingHeight, hErr);
            if (tn - t < kNearHorizon) res.swingHeightNear = std::max(res.swingHeightNear, hErr);
            res.swingForce = std::max(res.swingForce, force.norm());
          }
          res.qDev = std::max(res.qDev, (q - iface.nominalJointPos().segment<3>(3 * i)).cwiseAbs().maxCoeff());
          res.dqMax = std::max(res.dqMax, dq.cwiseAbs().maxCoeff());
          res.qMargin = res.qMargin.cwiseMin((q - lim.qMin.segment<3>(3 * i)).cwiseMin(lim.qMax.segment<3>(3 * i) - q));
          res.dqMargin = res.dqMargin.cwiseMin(lim.dqMax.segment<3>(3 * i) - dq.cwiseAbs());
          res.minSingular = std::min(res.minSingular, makeLeg<double>(i).calcLegJac(q).jacobiSvd().singularValues()(2));
        }
        res.lastFzMin = std::min(res.lastFzMin, sumFz / mg);
        res.lastFzMax = std::max(res.lastFzMax, sumFz / mg);
      }
      res.sumFzMin = std::min(res.sumFzMin, res.lastFzMin);
      res.sumFzMax = std::max(res.sumFzMax, res.lastFzMax);
    }

    // plant: the MPC input, evaluated at the control rate and held over a control step
    for (int s = 0; s < static_cast<int>(std::round(kMpcPeriod / kSimDt)); s++) {
      const vector_t u = sol.controllerPtr_->computeInput(t + 1e-7, x);
      const auto now = modeToContactFlags(schedule.modeAtTime(t + 1e-5));
      const auto R = bodyToWorldRotation<double>(Vec3(x.segment<3>(IDX_C_EULER)));
      const Feet feet(model, x, u);
      for (size_t i = 0; i < NUM_LEGS; i++) {
        const Vec3 foot = feet.p(i);
        if (now[i] && !contact[i]) {
          const Vec3 hip = x.segment<3>(IDX_C_POS) + R * makeLeg<double>(i).footFrameBody;
          res.touchdowns.push_back({t, i, foot, RotateYaw<double>(x(IDX_C_EULER)).transpose() * (foot - hip)});
          stanceStart[i] = foot;
          res.plantLandingHeight = std::max(res.plantLandingHeight, std::abs(foot.z() - ground));
        }
        if (now[i]) {
          res.plantStanceVel = std::max(res.plantStanceVel, feet.v(i).norm());
          res.plantStanceSlip = std::max(res.plantStanceSlip, (foot - stanceStart[i]).norm());
        } else {
          double h, hd;
          plan.getSwingHeight(i, t, h, hd);
          res.plantSwingHeight = std::max(res.plantSwingHeight, std::abs(foot.z() - h));
        }
      }
      contact = now;
      const vector_t k1 = f(x, u), k2 = f(x + 0.5 * kSimDt * k1, u), k3 = f(x + 0.5 * kSimDt * k2, u), k4 = f(x + kSimDt * k3, u);
      x += kSimDt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
      t += kSimDt;
      res.dqEnd = u.tail<12>().cwiseAbs().maxCoeff();
      res.time.push_back(t);
      res.vx.push_back(x(IDX_C_VCOM));
      res.vy.push_back(x(IDX_C_VCOM + 1));
    }
    res.finite = res.finite && x.allFinite();
    res.zMin = std::min(res.zMin, x(IDX_C_POS + 2));
    res.zMax = std::max(res.zMax, x(IDX_C_POS + 2));
    res.rpMax = std::max(res.rpMax, x.segment<2>(IDX_C_EULER + 1).cwiseAbs().maxCoeff());
  }
  res.qEndDev = (x.tail<12>() - iface.nominalJointPos()).cwiseAbs().maxCoeff();
  return res;
}

bool check(const char* what, double value, double limit, const char* unit) {
  const bool ok = value <= limit;
  std::printf("  %-58s %.3e (limit %.1e %s) %s\n", what, value, limit, unit, ok ? "PASS" : "FAIL");
  return ok;
}

bool report(const CentroidalMpcInterface& iface, const Scenario& sc, const Result& r) {
  std::printf("\n==== %s ====\n", sc.name.c_str());
  if (!r.solverOk || !r.finite) {
    std::printf("  solver ok: %d, finite: %d  FAIL\n", r.solverOk, r.finite);
    return false;
  }
  std::vector<double> v(r.solveMs.begin() + kTimingWarmup, r.solveMs.end());
  std::sort(v.begin(), v.end());
  std::printf("  SQP solve [ms] (n=%zu, %zu iteration(s), warm start): mean %.2f  median %.2f  p95 %.2f  max %.2f  (first %.2f)\n", v.size(), iface.sqpSettings().sqpIteration,
              std::accumulate(v.begin(), v.end(), 0.0) / v.size(), v[v.size() / 2], v[static_cast<size_t>(0.95 * v.size())], v.back(),
              r.solveMs.front());
  std::printf("  plant: base z in [%.4f, %.4f], max |roll|,|pitch| %.2f deg, stance foot velocity %.1e m/s, slip per stance %.2f mm, "
              "landing height error %.2f mm\n",
              r.zMin, r.zMax, r.rpMax * 180.0 / M_PI, r.plantStanceVel, r.plantStanceSlip * 1e3, r.plantLandingHeight * 1e3);
  std::printf("  predictions: sum f_z / m g in [%.4f, %.4f], max |q - q_nom| %.3f rad, max |dq| %.2f rad/s, min singular value %.3f\n",
              r.sumFzMin, r.sumFzMax, r.qDev, r.dqMax, r.minSingular);
  std::printf("  predictions, first %.1f s / whole horizon: stance foot velocity %.1e / %.1e m/s, swing height error %.1f / %.1f mm\n",
              kNearHorizon, r.stanceVelNear, r.stanceVel, r.swingHeightNear * 1e3, r.swingHeight * 1e3);
  std::printf("  soft force bounds (<= 0: satisfied): friction pyramid %.2f N, f_z %.2f N\n", r.frictionViol, r.fzViol);
  std::printf("  margin to the URDF limits (HAA HFE KFE): q %.3f %.3f %.3f rad, dq %.2f %.2f %.2f rad/s\n", r.qMargin(0), r.qMargin(1),
              r.qMargin(2), r.dqMargin(0), r.dqMargin(1), r.dqMargin(2));
  bool ok = true;
  ok &= check("joint angle limit violation", -r.qMargin.minCoeff(), 0.0, "rad");
  ok &= check("joint velocity limit violation", -r.dqMargin.minCoeff(), 0.0, "rad/s");
  if (sc.trot) {
    ok &= check("swing force", r.swingForce, 1e-6, "N");
    ok &= check("swing height error of the plant", r.plantSwingHeight, 5e-3, "m");
    if (sc.strict) ok &= check("stance foot velocity, all predicted nodes", r.stanceVel, 1e-3, "m/s");
  } else {
    ok &= check("|sum f_z / m g - 1|, last solve", std::max(std::abs(r.lastFzMin - 1.0), std::abs(r.lastFzMax - 1.0)), 0.02, "-");
    ok &= check("|q - q_nom| at the end", r.qEndDev, 0.01, "rad");
    ok &= check("|dq| at the end", r.dqEnd, 0.01, "rad/s");
  }
  return ok;
}

void printTouchdowns(const Result& r, const Result* reference) {
  std::printf("  touchdowns: t, leg, position relative to the hip (x, y) [m], step = travel since the previous touchdown (x, y) [m]%s\n",
              reference ? ", shift vs trot without push (x, y) [m]" : "");
  for (size_t k = 0; k < r.touchdowns.size(); k++) {
    if (k >= 10 && k + 2 < r.touchdowns.size()) continue;  // the first ones and the steady state
    const Touchdown& td = r.touchdowns[k];
    std::printf("    %.3f %s  hip (%+.3f, %+.3f)", td.t, kLegs[td.leg], td.fromHip.x(), td.fromHip.y());
    for (size_t j = k; j-- > 0;) {
      if (r.touchdowns[j].leg != td.leg) continue;
      std::printf("  step (%+.3f, %+.3f)", td.pos.x() - r.touchdowns[j].pos.x(), td.pos.y() - r.touchdowns[j].pos.y());
      break;
    }
    if (reference) {
      const Vec3 d = td.pos - reference->touchdowns[k].pos;
      std::printf("  shift (%+.3f, %+.3f)", d.x(), d.y());
    }
    std::printf("\n");
  }
}

void printVelocity(const Result& r) {
  std::printf("  velocity (vx, vy) [m/s]:");
  for (double t : {0.1, 0.28, 0.56, 1.12, 1.68, 2.24, 3.0, 3.9}) {
    const size_t k = std::min(r.time.size() - 1, static_cast<size_t>(std::round(t / kSimDt)));
    std::printf("  %.2fs (%.2f, %.2f)", t, r.vx[k], r.vy[k]);
  }
  std::printf("\n");
}

}  // namespace

int main(int argc, char** argv) {
  const std::string taskFile = (argc > 1) ? argv[1] : LEGGED_MPC_CENTROIDAL_TASK_FILE;
  const std::string urdfFile = (argc > 2) ? argv[2] : GO2_URDF_FILE;

  const auto tic = std::chrono::steady_clock::now();
  CentroidalMpcInterface iface(taskFile, urdfFile, true);
  std::printf("Interface setup (incl. CppAD code generation if recompiled): %.1f s\n",
              std::chrono::duration<double>(std::chrono::steady_clock::now() - tic).count());

  Scenario stand;
  stand.name = "Stand (1 cm low, 2 deg roll at the start)";
  stand.trot = false;
  stand.perturb = true;
  stand.duration = 3.0;
  Scenario trot;
  trot.name = "Trot in place";
  trot.strict = true;
  Scenario forward = trot;
  forward.strict = false;
  forward.name = "Trot, 0.5 m/s forward reference";
  forward.vRef.x() = 0.5;
  Scenario pushLeft = trot, pushRight = trot;
  pushLeft.strict = pushRight.strict = false;
  pushLeft.name = "Trot in place, initial lateral velocity +0.5 m/s (left)";
  pushLeft.v0.y() = 0.5;
  pushRight.name = "Trot in place, initial lateral velocity -0.5 m/s (right)";
  pushRight.v0.y() = -0.5;

  bool ok = report(iface, stand, runScenario(iface, stand));
  const Result trotRes = runScenario(iface, trot);
  ok &= report(iface, trot, trotRes);
  printTouchdowns(trotRes, nullptr);
  const Result forwardRes = runScenario(iface, forward);
  ok &= report(iface, forward, forwardRes);
  printVelocity(forwardRes);
  printTouchdowns(forwardRes, nullptr);
  for (const Scenario* sc : {&pushLeft, &pushRight}) {
    const Result r = runScenario(iface, *sc);
    ok &= report(iface, *sc, r);
    printVelocity(r);
    if (r.touchdowns.size() == trotRes.touchdowns.size()) printTouchdowns(r, &trotRes);
  }
  std::printf("\nRESULT: %s\n", ok ? "all checks passed" : "SOME CHECKS FAILED");
  return ok ? 0 : 1;
}
