#include "legged_mpc/MpcBridge.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

#include <ocs2_robotic_tools/common/RotationTransforms.h>

#include "legged_mpc/SrbCost.h"

namespace legged_mpc {

namespace {
Eigen::Matrix3d rotZyx(double yaw, double pitch, double roll) {
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

// Thrown by updateReferences() when the new mode schedule contradicts the one of the previous solve
struct ModeScheduleChanged : std::exception {
  const char* what() const noexcept override { return "mode schedule changed"; }
};

// true if the new schedule continues the old one over the horizon [t0, t1] of the previous solution: after dropping
// the modes of the old schedule that are already over, both have the same mode sequence and event times.
// This is the only case in which OCS2 may safely warm start from the previous solution.
bool continuesPrevious(const ocs2::ModeSchedule& oldSchedule, const ocs2::ModeSchedule& newSchedule, double t0, double t1, double tol) {
  const auto upperBoundIndex = [](const ocs2::scalar_array_t& times, double t) {
    return static_cast<size_t>(std::upper_bound(times.begin(), times.end(), t) - times.begin());
  };
  const size_t oldLast = upperBoundIndex(oldSchedule.eventTimes, t1);
  const size_t newFirst = upperBoundIndex(newSchedule.eventTimes, t0);
  const size_t newLast = upperBoundIndex(newSchedule.eventTimes, t1);

  size_t oldFirst = upperBoundIndex(oldSchedule.eventTimes, t0);
  while (oldFirst <= oldLast && oldSchedule.modeSequence[oldFirst] != newSchedule.modeSequence[newFirst]) oldFirst++;
  if (oldFirst > oldLast || oldLast - oldFirst != newLast - newFirst) return false;

  for (size_t i = 0; i <= oldLast - oldFirst; i++) {
    if (oldSchedule.modeSequence[oldFirst + i] != newSchedule.modeSequence[newFirst + i]) return false;
    if (i < oldLast - oldFirst && std::abs(oldSchedule.eventTimes[oldFirst + i] - newSchedule.eventTimes[newFirst + i]) > tol) return false;
  }
  return true;
}
}  // namespace

MpcBridge::MpcBridge(const std::string& taskFile, const std::string& urdfFile, bool verbose)
    : interface_(new SrbMpcInterface(taskFile, urdfFile, verbose)) {
  mpc_ = interface_->makeMpc();
  mrt_ = std::make_unique<ocs2::MPC_MRT_Interface>(*mpc_);
  previewHorizon_ = interface_->mpcSettings().timeHorizon_;

  observation_.time = 0.0;
  observation_.mode = MODE_STANCE;
  observation_.state = interface_->getNominalState();
  observation_.input = interface_->getNominalInput(MODE_STANCE);
  xOpt_ = observation_.state;
  uOpt_ = observation_.input;

  interface_->getReferenceManagerPtr()->setUpdateCallback(
      [this](ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState, ocs2::TargetTrajectories& targets,
             ocs2::ModeSchedule& modeSchedule, FootholdPlan& footholds) {
        updateReferences(initTime, finalTime, initState, targets, modeSchedule, footholds);
      });
  mrt_->resetMpcNode(makeInitialTargets());

  thread_ = std::thread(&MpcBridge::mpcThreadLoop, this);
}

MpcBridge::~MpcBridge() {
  running_ = false;
  if (thread_.joinable()) thread_.join();
}

void MpcBridge::activate(double time) {
  activationTime_ = time;
  waitFirst_ = true;
  haveRef_ = false;
  lastWarnTime_ = -1e9;
  resetRequested_ = true;
  active_ = true;
}

void MpcBridge::deactivate() { active_ = false; }

void MpcBridge::setSnapshot(const PreviewSnapshot& snapshot) {
  terrainNormal_ = snapshot.groundNormal;  // estimated ground normal, for update() of this tick
  std::unique_lock<std::mutex> lock(snapshotMutex_, std::defer_lock);
  if (waitFirst_) {
    lock.lock();  // first tick after activate(): update() waits for a solution of exactly this snapshot
  } else if (!lock.try_lock()) {
    return;  // MPC thread is copying the previous one; the next tick brings a newer snapshot
  }
  snapshotBuffer_ = snapshot;
  snapshotValid_ = true;
  haveSnapshot_ = true;
}

void MpcBridge::setObservation(double time, const Eigen::Vector3d& basePos, const Eigen::Vector3d& rpy,
                               const Eigen::Matrix3d& rBody2World, const Eigen::Vector3d& baseVelWorld, const Eigen::Vector3d& omegaWorld,
                               const std::array<int, 4>& contact) {
  const Eigen::Vector3d r = rBody2World * interface_->getModelParams().comOffsetBody;  // base -> CoM, world
  auto& x = observation_.state;
  x.segment<3>(IDX_POS) = basePos + r;
  x(IDX_EULER + 0) = rpy(2);  // yaw
  x(IDX_EULER + 1) = rpy(1);  // pitch
  x(IDX_EULER + 2) = rpy(0);  // roll
  x.segment<3>(IDX_VEL) = baseVelWorld + omegaWorld.cross(r);
  x.segment<3>(IDX_OMEGA) = omegaWorld;

  contact_flag_t flags;
  for (size_t i = 0; i < NUM_LEGS; i++) flags[i] = contact[i] == 1;
  contact_ = contact;
  observation_.mode = contactFlagsToMode(flags);
  observation_.time = time;

  mrt_->setCurrentObservation(observation_);
  lastObservationTime_ = time;
  haveObservation_ = true;
}

MpcBridge::Status MpcBridge::evaluate(double time) {
  if (!active_) return Status::Inactive;
  mrt_->updatePolicy();
  if (!mrt_->initialPolicyReceived()) return Status::NoSolution;

  const double t0 = mrt_->getCommand().mpcInitObservation_.time;
  if (t0 < activationTime_) return Status::NoSolution;  // computed before the last activation
  solutionAge_ = time - t0;
  if (lastSolveFailed_) return Status::SolverError;
  if (solutionAge_ > maxSolutionAge_) return Status::TooOld;

  mrt_->evaluatePolicy(time, observation_.state, xOpt_, uOpt_, modeOpt_);
  if (!xOpt_.allFinite() || !uOpt_.allFinite()) return Status::NotFinite;
  return Status::Valid;
}

bool MpcBridge::update(double time, DesiredStates& desStates) {
  Status status = evaluate(time);

  // First call after activate(): the control loop waits here (wall time) until the MPC delivers its first solution.
  if (waitFirst_) {
    waitFirst_ = false;
    const auto waitStart = std::chrono::steady_clock::now();
    const auto elapsed = [&]() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - waitStart).count(); };
    while (status != Status::Valid && status != Status::Inactive && elapsed() < firstSolutionTimeout_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      status = evaluate(time);
    }
    if (status == Status::Valid) {
      std::cerr << "[MpcBridge] first MPC solution after " << elapsed() * 1e3 << " ms" << std::endl;
    } else {
      std::cerr << "[MpcBridge] ERROR: no MPC solution within " << firstSolutionTimeout_ << " s (" << statusName(status)
                << "); trajectory layer references and zero contact forces until one arrives" << std::endl;
    }
  }

  if (status == Status::Valid) {
    computeBaseReference(desStates.pFootWorld_des, terrainNormal_, heldRef_);
    haveRef_ = true;
  } else if (!haveRef_) {
    for (auto& f : contactForces_) f.setZero();  // not the forces of an earlier activation
    return false;  // there has never been a solution since activate()
  } else if (time - lastWarnTime_ > 1.0) {
    // no usable solution this tick: the last valid one is held (heldRef_ is not updated)
    std::cerr << "[MpcBridge] WARNING: no valid MPC solution (" << statusName(status) << ", age " << solutionAge_ * 1e3
              << " ms): holding the last valid one" << std::endl;
    lastWarnTime_ = time;
  }

  desStates.pos_des = heldRef_.pos;
  desStates.rpy_des = heldRef_.rpy;
  desStates.vWorld_des = heldRef_.vel;
  desStates.omegaWorld_des = heldRef_.omega;
  desStates.aWorld_des = heldRef_.acc;
  desStates.domegaWorld_des = heldRef_.domega;
  contactForces_ = heldRef_.forces;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    if (contact_[i] != 1) contactForces_[i].setZero();  // a held solution may be from before this leg lifted off
  }
  return true;
}

const char* MpcBridge::statusName(Status status) {
  switch (status) {
    case Status::Valid: return "valid";
    case Status::NoSolution: return "no solution yet";
    case Status::TooOld: return "solution too old";
    case Status::NotFinite: return "solution not finite";
    case Status::SolverError: return "solver error";
    case Status::Inactive: return "inactive";
  }
  return "?";
}

void MpcBridge::computeBaseReference(const std::array<Eigen::Vector3d, 4>& footPos, const Eigen::Vector3d& terrainNormal,
                                     BaseReference& ref) const {
  const SrbModelParams& mp = interface_->getModelParams();
  const Eigen::Vector3d pCom = xOpt_.segment<3>(IDX_POS);
  const double yaw = xOpt_(IDX_EULER + 0), pitch = xOpt_(IDX_EULER + 1), roll = xOpt_(IDX_EULER + 2);
  const Eigen::Vector3d vCom = xOpt_.segment<3>(IDX_VEL);
  const Eigen::Vector3d omega = xOpt_.segment<3>(IDX_OMEGA);
  const Eigen::Matrix3d R = rotZyx(yaw, pitch, roll);

  // SRB dynamics (same equations as srbFlowMap) at the optimal state and input
  Eigen::Vector3d force = Eigen::Vector3d::Zero(), torque = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < NUM_LEGS; i++) {
    const Eigen::Vector3d f = uOpt_.segment<3>(3 * i);
    const Eigen::Vector3d contactPoint = footPos[i] - footRadius_ * terrainNormal;
    force += f;
    torque += (contactPoint - pCom).cross(f);
    ref.forces[i] = f;
  }
  const Eigen::Matrix3d IW = R * mp.inertiaBody * R.transpose();
  const Eigen::Matrix3d IWinv = R * mp.inertiaBody.inverse() * R.transpose();
  const Eigen::Vector3d aCom = force / mp.mass - Eigen::Vector3d(0.0, 0.0, mp.gravity);
  const Eigen::Vector3d domega = IWinv * (torque - omega.cross(IW * omega));

  // CoM -> base frame origin
  const Eigen::Vector3d r = R * mp.comOffsetBody;
  ref.pos = pCom - r;
  ref.rpy << roll, pitch, yaw;
  ref.vel = vCom - omega.cross(r);
  ref.omega = omega;
  ref.acc = aCom - domega.cross(r) - omega.cross(omega.cross(r));
  ref.domega = domega;
}

MpcBridge::Stats MpcBridge::getStats() const {
  std::lock_guard<std::mutex> lock(statsMutex_);
  return stats_;
}

void MpcBridge::mpcThreadLoop() {
  using clock = std::chrono::steady_clock;
  const double desiredFrequency = interface_->mpcSettings().mpcDesiredFrequency_;
  const auto minPeriod = desiredFrequency > 0.0 ? std::chrono::duration<double>(1.0 / desiredFrequency) : std::chrono::duration<double>(0.0);
  double lastSolvedObservationTime = -1.0;
  double sumMs = 0.0;

  while (running_) {
    if (!active_ || !haveObservation_ || !haveSnapshot_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    if (resetRequested_.exchange(false)) {
      mrt_->resetMpcNode(makeInitialTargets());
      lastModeScheduleValid_ = false;
      lastSolveFailed_ = false;
      lastSolvedObservationTime = -1.0;
    }
    const double tObs = lastObservationTime_;
    if (tObs == lastSolvedObservationTime) {  // nothing new from the control loop
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      continue;
    }

    const auto start = clock::now();
    bool ok = true;
    try {
      try {
        mrt_->advanceMpc();
      } catch (const ModeScheduleChanged&) {
        // The plan changed (gait switch): solve from scratch. Warm starting from the previous solution would make
        // OCS2 adapt it to the new mode sequence (trajectory spreading), which corrupts memory for some sequences.
        std::cerr << "[MpcBridge] mode schedule changed, MPC solver reset\n";
        mrt_->resetMpcNode(makeInitialTargets());
        mrt_->advanceMpc();
      }
    } catch (const std::exception& e) {
      ok = false;
      std::cerr << "[MpcBridge] MPC solve failed: " << e.what() << "\n";
    }
    const double ms = std::chrono::duration<double, std::milli>(clock::now() - start).count();
    lastSolvedObservationTime = tObs;

    lastSolveMs_ = ms;
    lastSolveFailed_ = !ok;
    if (ok) {
      ++solveCount_;
    } else {
      ++failCount_;
    }
    {
      std::lock_guard<std::mutex> lock(statsMutex_);
      stats_.lastSolveMs = ms;
      stats_.maxSolveMs = std::max(stats_.maxSolveMs, ms);
      if (ok) {
        sumMs += ms;
        stats_.solveCount++;
        stats_.meanSolveMs = sumMs / stats_.solveCount;
      } else {
        stats_.failCount++;
      }
    }

    if (minPeriod.count() > 0.0) {
      std::this_thread::sleep_until(start + std::chrono::duration_cast<clock::duration>(minPeriod));
    }
  }
}

ocs2::TargetTrajectories MpcBridge::makeInitialTargets() const {
  return ocs2::TargetTrajectories({0.0}, {interface_->getNominalState()}, {interface_->getNominalInput(MODE_STANCE)});
}

void MpcBridge::updateReferences(ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& /*initState*/,
                                 ocs2::TargetTrajectories& targets, ocs2::ModeSchedule& modeSchedule, FootholdPlan& footholds) {
  {
    std::lock_guard<std::mutex> lock(snapshotMutex_);
    if (!snapshotValid_) return;  // keep the initial (standing) references
    snapshotMpc_ = snapshotBuffer_;
  }
  const PreviewSnapshot& s = snapshotMpc_;
  const double horizon = std::max(finalTime, initTime + previewHorizon_) - s.time + 0.1;
  buildTrajectoryPreview(s, horizon, preview_);

  // mode schedule = contact schedule of the gait scheduler. A contact change predicted for tick k already holds at
  // tick k (conState of that tick), while OCS2's modeAtTime(eventTime) returns the mode before the event: shift the
  // events by half a control period so that the mode at every tick equals the scheduler's contact state.
  modeSchedule.eventTimes = preview_.eventTimes;
  for (auto& te : modeSchedule.eventTimes) te -= 0.5 * s.dT;
  modeSchedule.modeSequence.resize(preview_.contactSequence.size());
  for (size_t k = 0; k < preview_.contactSequence.size(); k++) {
    contact_flag_t flags;
    for (size_t i = 0; i < NUM_LEGS; i++) flags[i] = preview_.contactSequence[k][i] == 1;
    modeSchedule.modeSequence[k] = contactFlagsToMode(flags);
  }

  // The solver warm starts from the previous solution only if the new schedule continues the previous one
  if (lastModeScheduleValid_ && !continuesPrevious(lastModeSchedule_, modeSchedule, lastInitTime_, lastFinalTime_, 0.25 * s.dT)) {
    lastModeScheduleValid_ = false;
    throw ModeScheduleChanged();   // handled in mpcThreadLoop(): solver reset, then this function runs again
  }
  lastModeSchedule_ = modeSchedule;
  lastInitTime_ = initTime;
  lastFinalTime_ = finalTime;
  lastModeScheduleValid_ = true;

  // footholds: contact point = foot sphere center - radius * normal
  // terrain normal from the slope estimate of the trajectory layer (friction pyramid and contact point offset)
  footholds.terrainNormal = s.groundNormal;   // estimated ground normal of the snapshot
  for (size_t i = 0; i < NUM_LEGS; i++) {
    footholds.legs[i].clear();
    for (const auto& st : preview_.stances[i]) {
      footholds.legs[i].push_back({st.tStart, st.tEnd, st.pos - footRadius_ * footholds.terrainNormal});
    }
  }

  // targets: from the desired base pose of this tick, moving with the joystick command (zero in STAND)
  const bool stand = s.gait.getGaitType() == STAND;
  Eigen::Vector3d vBody = stand ? Eigen::Vector3d::Zero() : s.vBodyCmd;
  vBody(2) = 0.0;
  const double wz = stand ? 0.0 : s.wzCmd;
  const double roll = s.rpyDes(0), pitch = s.rpyDes(1);
  const Eigen::Vector3d& comOffset = interface_->getModelParams().comOffsetBody;
  const SrbModelParams& mp = interface_->getModelParams();

  const size_t n = static_cast<size_t>(std::ceil(horizon / targetDt_)) + 1;
  targets.timeTrajectory.resize(n);
  targets.stateTrajectory.resize(n);
  targets.inputTrajectory.resize(n);
  const Eigen::Vector3d& nTerrain = footholds.terrainNormal;
  Eigen::Vector3d basePos = s.posDes;
  double yaw = s.yaw;
  for (size_t k = 0; k < n; k++) {
    const double t = s.time + k * targetDt_;
    const Eigen::Matrix3d R = rotZyx(yaw, pitch, roll);
    const Eigen::Vector3d r = R * comOffset;
    const Eigen::Vector3d omega(0.0, 0.0, wz);
    // commanded velocity, tangent to the terrain plane: on a slope the base climbs with the ground
    Eigen::Vector3d vWorld = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * vBody;
    vWorld(2) = -(nTerrain(0) * vWorld(0) + nTerrain(1) * vWorld(1)) / nTerrain(2);

    ocs2::vector_t x(STATE_DIM);
    x.segment<3>(IDX_POS) = basePos + r;
    x(IDX_EULER + 0) = yaw;
    x(IDX_EULER + 1) = pitch;
    x(IDX_EULER + 2) = roll;
    x.segment<3>(IDX_VEL) = vWorld + omega.cross(r);
    x.segment<3>(IDX_OMEGA) = omega;
    targets.timeTrajectory[k] = t;
    targets.stateTrajectory[k] = std::move(x);
    targets.inputTrajectory[k] = nominalInput(modeSchedule.modeAtTime(t), mp.mass, mp.gravity);

    // advance with the midpoint yaw (exact for constant command up to O(dt^3))
    Eigen::Vector3d step = Eigen::AngleAxisd(yaw + 0.5 * wz * targetDt_, Eigen::Vector3d::UnitZ()) * vBody * targetDt_;
    step(2) = -(nTerrain(0) * step(0) + nTerrain(1) * step(1)) / nTerrain(2);   // stay at the same height above the terrain
    basePos += step;
    yaw += wz * targetDt_;
  }
}

}  // namespace legged_mpc
