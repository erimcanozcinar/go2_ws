#include "legged_mpc/MpcBridge.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <ocs2_robotic_tools/common/RotationTransforms.h>

#include "legged_mpc/CentroidalFlowMap.h"

namespace legged_mpc {

namespace {
Eigen::Matrix3d rotZyx(double yaw, double pitch, double roll) {
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}
}  // namespace

// Definition of the static member: Eigen takes it by reference ("/ kLookahead"), so before C++17 the linker needs it
constexpr double MpcBridge::kLookahead;

MpcBridge::MpcBridge(const std::string& taskFile, const std::string& urdfFile, bool verbose)
    : interface_(new CentroidalMpcInterface(taskFile, urdfFile, verbose)) {
  footRadius_ = interface_->footRadius();
  robotModel_ = RigidBodyModel<double>(urdfFile, ReferenceFrame::GLOBAL);
  const CentroidalQuantities<double> c =
      computeCentroidalQuantities<double>(robotModel_, Eigen::Vector3d(Eigen::Vector3d::Zero()), interface_->nominalJointPos());
  nominalMass_ = c.mass;
  nominalComOffsetBody_ = c.comOffsetWorld;
  nominalInertiaBody_ = c.A.block<3, 3>(0, 0);

  mpc_ = interface_->makeMpc();
  mrt_ = std::make_unique<ocs2::MPC_MRT_Interface>(*mpc_);
  previewHorizon_ = interface_->mpcSettings().timeHorizon_;

  observation_.time = 0.0;
  observation_.mode = MODE_STANCE;
  observation_.state = interface_->getNominalState();
  observation_.input = interface_->getNominalInput(MODE_STANCE);
  xOpt_ = observation_.state;
  uOpt_ = observation_.input;
  xNext_ = xOpt_;
  uNext_ = uOpt_;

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
  prevContact_ = {{1, 1, 1, 1}};
  footholdDevSum_ = footholdDevMax_ = 0.0;
  footholdDevBody_.setZero();
  footholdDevCount_ = 0;
  haveRef_ = false;
  lastWarnTime_ = -1e9;
  jointAcc_.setZero();
  for (auto& a : footAcc_) a.setZero();
  resetRequested_ = true;
  active_ = true;
}

void MpcBridge::deactivate() { active_ = false; }

void MpcBridge::setSnapshot(const PreviewSnapshot& snapshot) {
  terrainNormal_ = snapshot.groundNormal;  // estimated ground normal, for update() of this tick
  // statistics: distance in the ground plane between where a foot landed and the last swing target of FootEndPos
  for (size_t i = 0; i < NUM_LEGS; i++) {
    if (snapshot.contact[i] == 1 && prevContact_[i] == 0) {
      Eigen::Vector3d d = snapshot.pFootMeasured[i] - snapshot.pf[i];
      d -= terrainNormal_ * terrainNormal_.dot(d);
      footholdDevBody_ += Eigen::AngleAxisd(-snapshot.yaw, Eigen::Vector3d::UnitZ()) * d;
      footholdDevSum_ += d.norm();
      footholdDevMax_ = std::max(footholdDevMax_, d.norm());
      footholdDevCount_++;
    }
  }
  prevContact_ = snapshot.contact;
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
                               const Eigen::Vector3d& baseVelWorld, const Eigen::Vector3d& omegaWorld, const std::array<int, 4>& contact,
                               const Eigen::Vector3d (&qJoint)[NUM_LEGS], const Eigen::Vector3d (&dqJoint)[NUM_LEGS]) {
  Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> q, dq;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    q.segment<3>(3 * i) = qJoint[i];
    dq.segment<3>(3 * i) = dqJoint[i];
  }
  centroidalStateFromBase<double>(robotModel_, basePos, Eigen::Vector3d(rpy(2), rpy(1), rpy(0)), omegaWorld, baseVelWorld, q, dq,
                                  observation_.state);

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
  size_t modeNext = modeOpt_;
  mrt_->evaluatePolicy(time + kLookahead, observation_.state, xNext_, uNext_, modeNext);
  nextValid_ = modeNext == modeOpt_ && xNext_.allFinite() && uNext_.allFinite();
  if (nextValid_) {
    jointAcc_ = (uNext_.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ) - uOpt_.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ)) / kLookahead;
  }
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
    computeFootReference(heldFeet_);
    computeBaseReference(terrainNormal_, heldRef_);
    haveRef_ = true;
  } else if (!haveRef_) {
    for (auto& f : contactForces_) f.setZero();  // not the forces of an earlier activation
    return false;  // there has never been a solution since activate()
  } else if (time - lastWarnTime_ > 1.0) {
    // no usable solution this tick: the last valid one is held (heldRef_ / heldFeet_ are not updated)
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
  desStates.pFootWorld_des = heldFeet_.pos;
  desStates.vFootWorld_des = heldFeet_.vel;
  desStates.aFootWorld_des = heldFeet_.acc;
  contactForces_ = heldRef_.forces;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    if (contact_[i] != 1) contactForces_[i].setZero();  // a held solution may be from before this leg lifted off
  }
  return true;
}

bool MpcBridge::getJointReference(Eigen::VectorXd& q, Eigen::VectorXd& dq) const {
  if (!haveRef_) return false;
  for (size_t i = 0; i < NUM_LEGS; i++) {
    q.segment<3>(3 * i) = heldFeet_.q[i];
    dq.segment<3>(3 * i) = heldFeet_.dq[i];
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

void MpcBridge::computeBaseReference(const Eigen::Vector3d& terrainNormal, BaseReference& ref) const {
  // equations 3-5 at the optimal state and input; the contact points come from the state (leg kinematics)
  const Eigen::Vector3d contactOffset = footRadius_ * terrainNormal;
  centroidalBaseAcceleration<double>(robotModel_, xOpt_, uOpt_, jointAcc_, contactOffset, interface_->getModelParams().gravity, ref.omega,
                                     ref.vel, ref.domega, ref.acc);
  ref.pos = xOpt_.segment<3>(IDX_C_POS);
  ref.rpy << xOpt_(IDX_C_EULER + 2), xOpt_(IDX_C_EULER + 1), xOpt_(IDX_C_EULER + 0);
  for (size_t i = 0; i < NUM_LEGS; i++) ref.forces[i] = uOpt_.segment<3>(IDX_C_FORCE + 3 * i);
}

void MpcBridge::computeFootReference(FootReference& ref) {
  Eigen::Matrix<double, 3 * NUM_LEGS, 1> pos, vel;
  centroidalFootKinematics<double>(robotModel_, xOpt_, uOpt_, pos, vel);
  if (nextValid_) {
    Eigen::Matrix<double, 3 * NUM_LEGS, 1> posNext, velNext;
    centroidalFootKinematics<double>(robotModel_, xNext_, uNext_, posNext, velNext);
    for (size_t i = 0; i < NUM_LEGS; i++) footAcc_[i] = (velNext.segment<3>(3 * i) - vel.segment<3>(3 * i)) / kLookahead;
  }
  for (size_t i = 0; i < NUM_LEGS; i++) {
    ref.acc[i] = footAcc_[i];
    ref.pos[i] = pos.segment<3>(3 * i);
    ref.vel[i] = vel.segment<3>(3 * i);
    ref.q[i] = xOpt_.segment<3>(IDX_C_Q + 3 * i);
    ref.dq[i] = uOpt_.segment<3>(IDX_C_DQ + 3 * i);
  }
}

MpcBridge::Stats MpcBridge::getStats() const {
  Stats stats;
  {
    std::lock_guard<std::mutex> lock(statsMutex_);
    stats = stats_;
  }
  stats.touchdownCount = footholdDevCount_;
  stats.footholdDevMean = footholdDevCount_ > 0 ? footholdDevSum_ / footholdDevCount_ : 0.0;
  stats.footholdDevMax = footholdDevMax_;
  if (footholdDevCount_ > 0) stats.footholdDevForward = footholdDevBody_(0) / footholdDevCount_;
  if (footholdDevCount_ > 0) stats.footholdDevLeft = footholdDevBody_(1) / footholdDevCount_;
  return stats;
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
      lastSolveFailed_ = false;
      lastSolvedObservationTime = -1.0;
    }
    const double tObs = lastObservationTime_;
    // An observation from before the last activate() is left from the previous run of the controller: solving it would
    // put the horizon in the past, and the MPC then rejects every new observation that lies behind that horizon.
    if (tObs == lastSolvedObservationTime || tObs < activationTime_) {  // nothing new from the control loop
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      continue;
    }

    const auto start = clock::now();
    bool ok = true;
    try {
      mrt_->advanceMpc();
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
      stats_.histogram[std::min(stats_.histogram.size() - 1, static_cast<size_t>(ms / Stats::kBinMs))]++;
      if (minPeriod.count() > 0.0 && ms > 1e3 * minPeriod.count()) stats_.overPeriodCount++;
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

  buildModeSchedule(s, preview_, modeSchedule);

  // estimated ground normal of the snapshot (friction pyramid, contact point offset and swing heights)
  footholds.terrainNormal = s.groundNormal;
  buildSwingHeights(s, preview_, interface_->swingClearance(), footholds);
  buildFootholds(preview_, footholds);

  // targets: from the desired base pose of this tick, moving with the joystick command (zero in STAND)
  const bool stand = s.gait.getGaitType() == STAND;
  Eigen::Vector3d vBody = stand ? Eigen::Vector3d::Zero() : s.vBodyCmd;
  vBody(2) = 0.0;
  const double wz = stand ? 0.0 : s.wzCmd;
  const double roll = s.rpyDes(0), pitch = s.rpyDes(1);
  const ocs2::vector_t xNominal = interface_->getNominalState();  // joints at the nominal stance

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
    const Eigen::Vector3d r = R * nominalComOffsetBody_;
    const Eigen::Vector3d omega(0.0, 0.0, wz);
    // commanded velocity, tangent to the terrain plane: on a slope the base climbs with the ground
    Eigen::Vector3d vWorld = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * vBody;
    vWorld(2) = -(nTerrain(0) * vWorld(0) + nTerrain(1) * vWorld(1)) / nTerrain(2);

    // momentum of the robot moving as one body in the nominal stance: l / m = v_com, k / m = I_G omega / m
    ocs2::vector_t x = xNominal;
    x.segment<3>(IDX_C_VCOM) = vWorld + omega.cross(r);
    x.segment<3>(IDX_C_ANG) = R * (nominalInertiaBody_ * (R.transpose() * omega)) / nominalMass_;
    x.segment<3>(IDX_C_POS) = basePos;
    x(IDX_C_EULER + 0) = yaw;
    x(IDX_C_EULER + 1) = pitch;
    x(IDX_C_EULER + 2) = roll;
    targets.timeTrajectory[k] = t;
    targets.stateTrajectory[k] = std::move(x);
    targets.inputTrajectory[k] = interface_->getNominalInput(modeSchedule.modeAtTime(t));

    // advance with the midpoint yaw (exact for constant command up to O(dt^3))
    Eigen::Vector3d step = Eigen::AngleAxisd(yaw + 0.5 * wz * targetDt_, Eigen::Vector3d::UnitZ()) * vBody * targetDt_;
    step(2) = -(nTerrain(0) * step(0) + nTerrain(1) * step(1)) / nTerrain(2);   // stay at the same height above the terrain
    basePos += step;
    yaw += wz * targetDt_;
  }
}

}  // namespace legged_mpc
