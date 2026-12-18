// Test of the swing height profiles built from the gait scheduler preview (robot-free, no ROS master needed).
// A scripted run of the real gait scheduler, with all gait switches, plays the control loop; a preview is built at every
// control tick and compared with what the scheduler and the trajectory layer's swing polynomial do later.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <ocs2_oc/oc_data/PrimalSolution.h>

#include "legged_mpc/CentroidalFlowMap.h"
#include "legged_mpc/CentroidalMpcInterface.h"
#include "legged_mpc/MpcBridge.h"
#include "legged_mpc/WarmStartGuard.h"
#include "legged_trajectory/FootSwingTrajectory.hpp"

using namespace legged_mpc;
using Vec3 = Eigen::Vector3d;

namespace {

constexpr double kDt = 0.002;         // control period [s]
constexpr double kHorizon = 1.1;      // preview horizon [s]
constexpr double kGround = 0.02;      // foot point height on flat ground: foot radius [m]
constexpr double kClearance = 0.06;   // [m]
constexpr double kSwingApex = 0.08;   // ComTrajectory::Fh, absolute mid-swing height of the trajectory layer [m]

struct Tick {
  PreviewSnapshot snapshot;
  std::array<double, 4> z;         // trajectory layer: desired foot height
  std::array<double, 4> zRate;
  std::array<bool, 4> restarted;   // swing restarted in the air at this tick
};

struct GaitRequest {
  double time;
  int gait;
};

// The contact, swing start and height logic of Trajectory::trajGeneration() on flat ground, without estimator and gamepad
std::vector<Tick> runControlLoop(const std::vector<GaitRequest>& requests, double duration, double startTime = 0.0) {
  std::vector<Tick> ticks;
  Gait gait(kDt, false);
  std::array<PolynomialSwingTrajectory, 4> swing;
  std::array<Vec3, 4> p0, pFootWorld;
  for (int i = 0; i < 4; i++) {
    const Vec3 foot = makeLeg<double>(i).footPosBodyNormalStand;
    p0[i] = pFootWorld[i] = Vec3(foot.x(), foot.y(), kGround);
  }
  const long n = std::lround(duration / kDt);
  for (long k = 0; k < n; k++) {
    const double t = k * kDt;
    for (const auto& r : requests) {
      if (t >= r.time) gait.switchGait(r.gait);
    }
    gait.run();
    Tick tick;
    for (int i = 0; i < 4; i++) {
      const double s0 = gait.getSwingStart(i);
      swing[i].setSwingTime(gait.getSwingPeriod(i) * (1.0 - s0));
      tick.restarted[i] = gait.getSwingReanchor(i);
      if (tick.restarted[i]) p0[i] = pFootWorld[i];
      const int contact = gait.getContactState(i);
      double rate = 0.0;
      if (contact == 1) {
        if (gait.getPhaseStance(i) < 0.5) p0[i].z() = kGround;
        pFootWorld[i].z() = kGround;
      } else {
        // landing height: the trajectory layer uses p0, which is the ground except after a restart in the air
        Vec3 pf = p0[i];
        pf.z() = kGround;
        swing[i].footStepPlanner((gait.getPhaseSwing(i) - s0) / (1.0 - s0), p0[i], pf, kSwingApex);
        pFootWorld[i] = swing[i].getFootPos();
        rate = swing[i].getFootVel().z();
      }
      tick.z[i] = pFootWorld[i].z();
      tick.zRate[i] = rate;
      tick.snapshot.contact[i] = contact;
      tick.snapshot.pFootMeasured[i] = pFootWorld[i];
      tick.snapshot.p0[i] = p0[i];
      tick.snapshot.pf[i] = p0[i];
      tick.snapshot.footFrameBody[i] = makeLeg<double>(i).footFrameBody;
    }
    tick.snapshot.time = startTime + t;
    tick.snapshot.dT = kDt;
    tick.snapshot.gait = gait;
    tick.snapshot.pos = tick.snapshot.posDes = Vec3(0.0, 0.0, 0.3);
    ticks.push_back(tick);
  }
  return ticks;
}

const std::vector<GaitRequest> REQUESTS = {{0.5, TROT}, {2.6, TROT_WALK}, {4.7, TROT_RUN}, {6.8, TROT}, {8.9, STAND}, {10.0, TROT_RUN}, {12.1, TROT_WALK}, {14.2, STAND}};
constexpr double DURATION = 16.0;

// Control ticks up to which a preview made at time t knows the gait: requests come as a surprise
double knownUntil(double t) {
  double until = DURATION - kDt;
  for (const auto& r : REQUESTS) {
    if (r.time > t) until = std::min(until, r.time - kDt);
  }
  return until;
}

struct Preview {
  TrajectoryPreview preview;
  ocs2::ModeSchedule schedule;
  FootholdPlan plan;
};

void build(const PreviewSnapshot& s, double horizon, Preview& out) {
  buildTrajectoryPreview(s, horizon, out.preview);
  buildModeSchedule(s, out.preview, out.schedule);
  buildSwingHeights(s, out.preview, kClearance, out.plan);
}

double percentile(std::vector<double> v, double p) {
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(p * v.size()))];
}

}  // namespace

// The warm start is kept in normal operation and dropped at gait switches that the previous solution cannot follow
TEST(WarmStartGuard, DropsOnlyAtGaitSwitches) {
  const auto ticks = runControlLoop(REQUESTS, DURATION);
  size_t numKept = 0, numDropped = 0;
  Preview previous, next;
  for (int step : {1, 2, 3, 5}) {  // control ticks between two solves
    build(ticks[0].snapshot, kHorizon, previous);
    for (size_t k = step; k < ticks.size(); k += step) {
      const double t0 = ticks[k - step].snapshot.time, t1 = ticks[k].snapshot.time;
      build(ticks[k].snapshot, kHorizon, next);
      const bool switched = std::any_of(REQUESTS.begin(), REQUESTS.end(), [&](const GaitRequest& r) { return r.time > t0 && r.time <= t1 + 1e-9; });
      const bool compatible = isWarmStartCompatible(previous.schedule, t0, t0 + 1.0, next.schedule);
      ASSERT_TRUE(compatible || switched) << "t " << t1 << " step " << step;
      (compatible ? numKept : numDropped)++;
      std::swap(previous, next);
    }
  }
  std::cout << "  warm start kept " << numKept << ", dropped " << numDropped << " (" << 4 * REQUESTS.size() << " gait switches)\n";
  EXPECT_GT(numDropped, 0u);
}

// Swing boundaries against the contact changes that the scheduler really makes later, and against the mode schedule
TEST(SwingHeights, BoundariesMatchContactSchedule) {
  const auto ticks = runControlLoop(REQUESTS, DURATION);
  Preview p;
  double errStart = 0.0, errEnd = 0.0;
  size_t numStart = 0, numEnd = 0, numMissing = 0;
  for (size_t k = 0; k < ticks.size(); k++) {
    const double t0 = ticks[k].snapshot.time;
    build(ticks[k].snapshot, kHorizon, p);
    const size_t last = static_cast<size_t>(std::lround(std::min(t0 + kHorizon - 0.01, knownUntil(t0)) / kDt));
    for (size_t i = 0; i < NUM_LEGS; i++) {
      for (size_t j = k + 1; j <= last; j++) {
        const double t = ticks[j].snapshot.time;
        const int before = ticks[j - 1].snapshot.contact[i], now = ticks[j].snapshot.contact[i];
        ASSERT_EQ(now == 1, (p.schedule.modeAtTime(t) >> i) & 1u) << "mode schedule, leg " << i << " t " << t;
        double best = 1e9;
        if (before == 1 && now == 0) {  // lift-off
          for (const auto& s : p.plan.swings[i]) best = std::min(best, std::abs(s.tStart - t));
          errStart = std::max(errStart, best);
          numStart++;
        } else if (before == 0 && now == 1) {  // touchdown
          for (const auto& s : p.plan.swings[i]) best = std::min(best, std::abs(s.tEnd - t));
          errEnd = std::max(errEnd, best);
          numEnd++;
        } else if (now == 0 && ticks[j].restarted[i]) {
          for (const auto& s : p.plan.swings[i]) best = std::min(best, std::abs(s.tStart - t));
          if (best > kDt) numMissing++;
        }
      }
    }
  }
  std::cout << "  lift-off: max error " << errStart * 1e3 << " ms (" << numStart << " compared), touchdown: " << errEnd * 1e3 << " ms ("
            << numEnd << "), control step " << kDt * 1e3 << " ms\n";
  EXPECT_GT(numStart, 1000u);
  EXPECT_LE(errStart, kDt + 1e-9);
  EXPECT_LE(errEnd, kDt + 1e-9);
  EXPECT_EQ(numMissing, 0u);
}

// The profile predicted at any earlier tick against the swing the trajectory layer really makes
TEST(SwingHeights, MatchesTrajectoryLayer) {
  const auto ticks = runControlLoop(REQUESTS, DURATION);
  Preview p;
  double err = 0.0, errRate = 0.0;
  size_t n = 0;
  for (size_t k = 0; k < ticks.size(); k += 3) {
    const double t0 = ticks[k].snapshot.time;
    build(ticks[k].snapshot, kHorizon, p);
    const size_t last = static_cast<size_t>(std::lround(std::min(t0 + kHorizon - 0.01, knownUntil(t0)) / kDt));
    for (size_t i = 0; i < NUM_LEGS; i++) {
      for (size_t j = k; j <= last; j++) {
        if (ticks[j].snapshot.contact[i] == 1) continue;
        double z, rate;
        p.plan.getSwingHeight(i, ticks[j].snapshot.time, z, rate);
        err = std::max(err, std::abs(z - ticks[j].z[i]));
        errRate = std::max(errRate, std::abs(rate - ticks[j].zRate[i]));
        n++;
      }
    }
  }
  std::cout << "  height vs trajectory layer: max error " << err * 1e3 << " mm, rate " << errRate << " m/s (" << n << " samples)\n";
  // a restart uses the previous control tick's height in the trajectory layer: one step of motion (max 1 m/s)
  EXPECT_LE(err, 2e-3);
}

// Height and rate along every previewed profile, sampled finely: no jumps at the phase boundaries
TEST(SwingHeights, ContinuousAtPhaseBoundaries) {
  const auto ticks = runControlLoop(REQUESTS, DURATION);
  Preview p;
  double jump = 0.0, jumpRate = 0.0, restartJump = 0.0, restartRate = 0.0;
  size_t numBoundaries = 0, numRestarts = 0;
  const double eps = 1e-7;
  for (size_t k = 0; k < ticks.size(); k += 5) {
    build(ticks[k].snapshot, kHorizon, p);
    for (size_t i = 0; i < NUM_LEGS; i++) {
      for (size_t s = 0; s < p.plan.swings[i].size(); s++) {
        const bool restarted = p.preview.swings[i][s].restarted;
        for (double tb : {p.plan.swings[i][s].tStart, p.plan.swings[i][s].tEnd}) {
          double z0, v0, z1, v1;
          p.plan.getSwingHeight(i, tb - eps, z0, v0);
          p.plan.getSwingHeight(i, tb + eps, z1, v1);
          if (restarted && tb == p.plan.swings[i][s].tStart) {
            restartJump = std::max(restartJump, std::abs(z1 - z0));
            restartRate = std::max(restartRate, std::abs(v1 - v0));
            numRestarts++;
          } else {
            jump = std::max(jump, std::abs(z1 - z0));
            jumpRate = std::max(jumpRate, std::abs(v1 - v0));
            numBoundaries++;
          }
        }
      }
    }
  }
  std::cout << "  lift-off / touchdown: max jump " << jump << " m, " << jumpRate << " m/s (" << numBoundaries << " boundaries)\n"
            << "  gait switch restarting a swing in the air: max jump " << restartJump << " m, " << restartRate << " m/s (" << numRestarts
            << ")\n";
  EXPECT_LE(jump, 1e-6);
  EXPECT_LE(jumpRate, 1e-4);
  EXPECT_LE(restartJump, 1e-6);
}

// Inclined ground: lift-off and touchdown at the plane height along the normal, also for a swing that already runs
TEST(SwingHeights, InclinedGround) {
  auto ticks = runControlLoop({{0.0, TROT}}, 3.0);
  const Vec3 n = MpcBridge::terrainNormalFromSlope(0.05, -0.15, 0.4);
  const double height = 0.3;  // plane n.s = height (foot points)
  double err = 0.0;
  for (const auto& tick : ticks) {
    PreviewSnapshot s = tick.snapshot;
    for (int i = 0; i < 4; i++) {
      s.pFootMeasured[i] += n * (height - n.dot(s.pFootMeasured[i]));
      s.p0[i] += n * (height - n.dot(s.p0[i]));
    }
    Preview p;
    p.plan.terrainNormal = n;
    build(s, kHorizon, p);
    for (const auto& leg : p.plan.swings) {
      for (const auto& sw : leg) {
        err = std::max({err, std::abs(sw.liftOff - height), std::abs(sw.touchDown - height), std::abs(sw.mid - height - kClearance)});
      }
    }
  }
  EXPECT_LE(err, 1e-12);
}

// Delivery to the solver: the centroidal MPC gets schedule and heights from the snapshot inside preSolverRun() and
// follows them through stand, trot, trot walk, trot run and back. The next state is the predicted one, except that the
// ground holds the stance feet: without it the small landing errors would add up, since the ground height is measured
// at the feet. Also measured here: what the base acceleration reference loses by taking the joint accelerations as zero.
TEST(SwingHeights, CentroidalMpcFollowsSchedulerProfiles) {
  CentroidalMpcInterface iface(LEGGED_MPC_CENTROIDAL_TASK_FILE, GO2_URDF_FILE, false);
  static RigidBodyModel<double> model(GO2_URDF_FILE, ReferenceFrame::GLOBAL);
  auto refMgr = iface.getReferenceManagerPtr();
  const PreviewSnapshot* current = nullptr;
  Preview p;
  std::vector<double> buildUs;
  refMgr->setUpdateCallback([&](double initTime, double finalTime, const ocs2::vector_t&, ocs2::TargetTrajectories&,
                                ocs2::ModeSchedule& schedule, FootholdPlan& plan) {
    buildTrajectoryPreview(*current, finalTime - initTime + 0.1, p.preview);
    buildModeSchedule(*current, p.preview, schedule);
    const auto mid = std::chrono::steady_clock::now();
    buildSwingHeights(*current, p.preview, iface.swingClearance(), plan);
    buildUs.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - mid).count());
  });
  refMgr->setTargetTrajectories(ocs2::TargetTrajectories({0.0}, {iface.getNominalState()}, {iface.getNominalInput(MODE_STANCE)}));

  auto ticks = runControlLoop(REQUESTS, DURATION);
  auto mpc = iface.makeMpc();
  ocs2::vector_t x = iface.getNominalState();
  const Vec3 contactOffset = iface.footRadius() * Vec3::UnitZ();
  const double gravity = iface.getModelParams().gravity;
  const auto f = [&](const ocs2::vector_t& state, const ocs2::vector_t& input) {
    return ocs2::vector_t(centroidalFlowMap<double>(model, state, input, contactOffset, gravity));
  };
  const Vec3 zero = Vec3::Zero();
  ocs2::PrimalSolution sol;
  constexpr size_t STEP = 5;  // control ticks between two solves (100 Hz, as the bridge)
  // errors in steady gaits and, separately, in the 0.5 s after a gait request, which reaches the solver up to one
  // MPC period late and restarts swings in the air
  double heightErr = 0.0, landingErr = 0.0, heightErrSwitch = 0.0, landingErrSwitch = 0.0;
  std::vector<double> accDiff, domegaDiff, accNorm, domegaNorm;
  for (size_t k = 0; k < ticks.size(); k += STEP) {
    const double t = ticks[k].snapshot.time;
    const Vec3 base = x.segment<3>(IDX_C_POS), euler = x.segment<3>(IDX_C_EULER);
    const bool afterSwitch = std::any_of(REQUESTS.begin(), REQUESTS.end(), [&](const GaitRequest& r) { return t >= r.time && t < r.time + 0.5; });
    double& hErr = afterSwitch ? heightErrSwitch : heightErr;
    double& lErr = afterSwitch ? landingErrSwitch : landingErr;
    for (size_t i = 0; i < NUM_LEGS; i++) {  // measured feet from the simulated state
      Vec3 foot = footPositionWorld<double>(i, base, euler, Vec3(x.segment<3>(IDX_C_Q + 3 * i)), zero);
      if (ticks[k].snapshot.contact[i] == 1) {
        lErr = std::max(lErr, std::abs(foot.z() - kGround));
        foot.z() = kGround;
        const Eigen::Matrix3d R = bodyToWorldRotation<double>(euler);
        Leg<double> leg = makeLeg<double>(i);
        x.segment<3>(IDX_C_Q + 3 * i) = leg.calcJointPos(R.transpose() * (foot - base) - leg.pHip2Body);
      } else {
        hErr = std::max(hErr, std::abs(foot.z() - ticks[k].z[i]));
      }
      ticks[k].snapshot.pFootMeasured[i] = foot;
    }
    current = &ticks[k].snapshot;
    ASSERT_TRUE(mpc->run(t, x));
    mpc->getSolverPtr()->getPrimalSolution(t + mpc->settings().timeHorizon_, &sol);

    // base acceleration reference at the nodes the control loop uses (first 50 ms), with and without joint accelerations
    for (size_t n = 0; n + 1 < sol.timeTrajectory_.size() && sol.timeTrajectory_[n] < t + 0.05; n++) {
      const double tn = sol.timeTrajectory_[n], dtn = sol.timeTrajectory_[n + 1] - tn;
      if (dtn < 1e-4 || sol.modeSchedule_.modeAtTime(tn + 1e-6) != sol.modeSchedule_.modeAtTime(tn + dtn - 1e-6)) continue;
      const Eigen::Matrix<double, 12, 1> ddq = (sol.inputTrajectory_[n + 1].segment<12>(IDX_C_DQ) - sol.inputTrajectory_[n].segment<12>(IDX_C_DQ)) / dtn;
      Vec3 w, v, dw0, a0, dw1, a1;
      centroidalBaseAcceleration<double>(model, sol.stateTrajectory_[n], sol.inputTrajectory_[n], Eigen::Matrix<double, 12, 1>::Zero(),
                                         contactOffset, gravity, w, v, dw0, a0);
      centroidalBaseAcceleration<double>(model, sol.stateTrajectory_[n], sol.inputTrajectory_[n], ddq, contactOffset, gravity, w, v, dw1, a1);
      accDiff.push_back((a1 - a0).norm());
      domegaDiff.push_back((dw1 - dw0).norm());
      accNorm.push_back(a1.norm());
      domegaNorm.push_back(dw1.norm());
    }

    for (size_t s = 0; s < STEP; s++) {  // plant: the model with the MPC input held over a control step (RK4)
      const ocs2::vector_t u = sol.controllerPtr_->computeInput(t + s * kDt + 1e-7, x);
      const ocs2::vector_t k1 = f(x, u), k2 = f(x + 0.5 * kDt * k1, u), k3 = f(x + 0.5 * kDt * k2, u), k4 = f(x + kDt * k3, u);
      x += kDt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    }
    ASSERT_TRUE(x.allFinite()) << "t " << t;
    ASSERT_LT(x.segment<2>(IDX_C_EULER + 1).cwiseAbs().maxCoeff(), 0.3) << "t " << t;
  }
  std::cout << "  swing foot height vs trajectory layer: max " << heightErr * 1e3 << " mm, landing height error: max "
            << landingErr * 1e3 << " mm\n  in the 0.5 s after a gait request: height " << heightErrSwitch * 1e3 << " mm, landing "
            << landingErrSwitch * 1e3 << " mm\n  swing height construction in the solver thread: median " << percentile(buildUs, 0.5)
            << " us, max " << percentile(buildUs, 1.0) << " us\n  base acceleration reference, effect of the joint accelerations ("
            << accDiff.size() << " nodes):\n    linear  [m/s^2]  : median " << percentile(accDiff, 0.5) << ", p95 " << percentile(accDiff, 0.95)
            << ", max " << percentile(accDiff, 1.0) << "  (reference itself: median " << percentile(accNorm, 0.5) << ", p95 "
            << percentile(accNorm, 0.95) << ")\n    angular [rad/s^2]: median " << percentile(domegaDiff, 0.5) << ", p95 "
            << percentile(domegaDiff, 0.95) << ", max " << percentile(domegaDiff, 1.0) << "  (reference itself: median "
            << percentile(domegaNorm, 0.5) << ", p95 " << percentile(domegaNorm, 0.95) << ")\n";
  EXPECT_LE(heightErr, 5e-3);
  EXPECT_LE(landingErr, 5e-3);
  EXPECT_LE(heightErrSwitch, 1e-2);
  EXPECT_LE(landingErrSwitch, 1e-2);
}

// Control loop at 500 Hz in real time next to the MPC thread of the bridge, for both models: all bridge calls of a
// control tick. The observation stays at the nominal state (no plant), so the first phase (stand) also checks that the
// references of the bridge are the nominal stance.
class BridgeTiming : public ::testing::TestWithParam<MpcModel> {};

TEST_P(BridgeTiming, ControlLoop) {
  const MpcModel model = GetParam();
  const bool centroidal = model == MpcModel::Centroidal;
  MpcBridge bridge(centroidal ? LEGGED_MPC_CENTROIDAL_TASK_FILE : LEGGED_MPC_TASK_FILE, GO2_URDF_FILE, false, model);
  const auto ticks = runControlLoop({{0.5, TROT}}, 8.0);
  const auto& mp = bridge.getInterface().getModelParams();
  Vec3 q[4], dq[4];
  for (int i = 0; i < 4; i++) {
    q[i] = centroidal ? Vec3(static_cast<const CentroidalMpcInterface&>(bridge.getInterface()).nominalJointPos().segment<3>(3 * i)) : Vec3::Zero();
    dq[i].setZero();
  }
  const Vec3 basePos(0.0, 0.0, mp.nominalBaseHeight);
  std::vector<double> us;
  size_t numValid = 0, numStand = 0;
  double standPos = 0.0, standVel = 0.0, standAcc = 0.0, standForce = 0.0, standFootZ = 0.0, standFootVel = 0.0, standQ = 0.0;
  double standFootAcc = 0.0, standJointAcc = 0.0;
  bool finite = true;
  MpcBridge::BaseReference ref;
  MpcBridge::FootReference feet;
  bridge.activate(0.0);
  auto next = std::chrono::steady_clock::now();
  for (const auto& tick : ticks) {
    const auto tic = std::chrono::steady_clock::now();
    const double t = tick.snapshot.time;
    PreviewSnapshot snapshot = tick.snapshot;
    snapshot.pos = snapshot.posDes = basePos;
    bridge.setSnapshot(snapshot);
    bridge.setObservation(t, basePos, Vec3::Zero(), Eigen::Matrix3d::Identity(), Vec3::Zero(), Vec3::Zero(), tick.snapshot.contact, q, dq);
    const bool valid = bridge.evaluate(t, 0.1) == MpcBridge::Status::Valid;
    if (valid) {
      bridge.computeBaseReference(tick.snapshot.pFootMeasured, Vec3::UnitZ(), ref);
      if (centroidal) {
        bridge.computeFootReference(feet);
        for (int i = 0; i < 4; i++) finite = finite && feet.pos[i].allFinite() && feet.vel[i].allFinite() && feet.acc[i].allFinite();
        finite = finite && bridge.plannedJointAcc().allFinite();
      }
      finite = finite && ref.acc.allFinite() && ref.domega.allFinite() && ref.vel.allFinite() && ref.omega.allFinite();
    }
    us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - tic).count());
    numValid += valid;
    if (valid && t > 0.2 && t < 0.4) {  // standing
      numStand++;
      Vec3 force = Vec3::Zero();
      for (const auto& fi : ref.forces) force += fi;
      standPos = std::max({standPos, (ref.pos - basePos).norm(), ref.rpy.norm()});
      standVel = std::max({standVel, ref.vel.norm(), ref.omega.norm()});
      standAcc = std::max({standAcc, ref.acc.norm(), ref.domega.norm()});
      standForce = std::max(standForce, (force - Vec3(0.0, 0.0, mp.mass * mp.gravity)).norm());
      if (centroidal) {
        for (int i = 0; i < 4; i++) {
          standFootZ = std::max(standFootZ, std::abs(feet.pos[i].z() - kGround));
          standFootVel = std::max(standFootVel, feet.vel[i].norm());
          standFootAcc = std::max(standFootAcc, feet.acc[i].norm());
          standQ = std::max({standQ, (feet.q[i] - q[i]).cwiseAbs().maxCoeff(), feet.dq[i].cwiseAbs().maxCoeff()});
        }
        standJointAcc = std::max(standJointAcc, bridge.plannedJointAcc().cwiseAbs().maxCoeff());
      }
    }
    next += std::chrono::microseconds(2000);
    std::this_thread::sleep_until(next);
  }
  const auto stats = bridge.getStats();
  std::cout << "  model " << mpcModelName(model) << "\n  bridge calls per control tick [us]: median " << percentile(us, 0.5) << ", p99 "
            << percentile(us, 0.99) << ", max " << percentile(us, 1.0) << " (period 2000)\n  MPC solves " << stats.solveCount << ", failed "
            << stats.failCount << ", mean " << stats.meanSolveMs << " ms, max " << stats.maxSolveMs << " ms, valid ticks " << numValid
            << " / " << ticks.size() << "\n  standing references (" << numStand << " ticks): base pose error " << standPos
            << ", twist " << standVel << ", acceleration " << standAcc << ", sum of forces - weight " << standForce << " N";
  if (centroidal) {
    std::cout << "\n  standing foot references: height error " << standFootZ << " m, velocity " << standFootVel
              << " m/s, acceleration " << standFootAcc << " m/s^2, joints (angle error, velocity) " << standQ
              << ", joint acceleration " << standJointAcc << " rad/s^2";
  }
  std::cout << "\n";
  EXPECT_EQ(stats.failCount, 0u);
  EXPECT_GT(numValid, ticks.size() * 95 / 100);
  EXPECT_LE(percentile(us, 0.99), 500.0);
  EXPECT_GT(numStand, 50u);
  EXPECT_LE(standPos, 2e-3);
  EXPECT_LE(standVel, 1e-2);
  EXPECT_LE(standAcc, 0.1);
  EXPECT_LE(standForce, 1.0);
  EXPECT_LE(standFootZ, 1e-3);
  EXPECT_LE(standFootVel, 1e-2);
  EXPECT_LE(standQ, 1e-2);
  EXPECT_LE(standFootAcc, 0.1);
  EXPECT_LE(standJointAcc, 1.0);
  EXPECT_TRUE(finite);
}

INSTANTIATE_TEST_CASE_P(Models, BridgeTiming, ::testing::Values(MpcModel::Srb, MpcModel::Centroidal));

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
