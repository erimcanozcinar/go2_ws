#include "legged_mpc/MpcBridge.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <ocs2_robotic_tools/common/RotationTransforms.h>

#include "legged_mpc/CentroidalFlowMap.h"
#include "legged_mpc/SrbCost.h"

namespace legged_mpc {

namespace {
Eigen::Matrix3d rotZyx(double yaw, double pitch, double roll) {
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}
}  // namespace

MpcModel mpcModelFromString(const std::string& name) {
  if (name == "srb") return MpcModel::Srb;
  if (name == "centroidal") return MpcModel::Centroidal;
  throw std::runtime_error("[mpcModelFromString] unknown MPC model '" + name + "' (srb | centroidal)");
}

const char* mpcModelName(MpcModel model) { return model == MpcModel::Centroidal ? "centroidal" : "srb"; }

MpcBridge::MpcBridge(const std::string& taskFile, const std::string& urdfFile, bool verbose, MpcModel model) : model_(model) {
  if (model_ == MpcModel::Centroidal) {
    auto centroidal = std::make_unique<CentroidalMpcInterface>(taskFile, urdfFile, verbose);
    centroidal_ = centroidal.get();
    interface_ = std::move(centroidal);
    footRadius_ = centroidal_->footRadius();
    robotModel_ = RigidBodyModel<double>(urdfFile, ReferenceFrame::GLOBAL);
    const CentroidalQuantities<double> c =
        computeCentroidalQuantities<double>(robotModel_, Eigen::Vector3d(Eigen::Vector3d::Zero()), centroidal_->nominalJointPos());
    nominalMass_ = c.mass;
    nominalComOffsetBody_ = c.comOffsetWorld;
    nominalInertiaBody_ = c.A.block<3, 3>(0, 0);
  } else {
    interface_ = std::make_unique<SrbMpcInterface>(taskFile, urdfFile, verbose);
  }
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
  jointAcc_.setZero();
  for (auto& a : footAcc_) a.setZero();
  resetRequested_ = true;
  active_ = true;
}

void MpcBridge::deactivate() { active_ = false; }

void MpcBridge::setSnapshot(const PreviewSnapshot& snapshot) {
  std::unique_lock<std::mutex> lock(snapshotMutex_, std::try_to_lock);
  if (!lock.owns_lock()) return;  // MPC thread is copying the previous one; the next tick brings a newer snapshot
  snapshotBuffer_ = snapshot;
  snapshotValid_ = true;
  haveSnapshot_ = true;
}

void MpcBridge::setObservation(double time, const Eigen::Vector3d& basePos, const Eigen::Vector3d& rpy,
                               const Eigen::Matrix3d& rBody2World, const Eigen::Vector3d& baseVelWorld, const Eigen::Vector3d& omegaWorld,
                               const std::array<int, 4>& contact, const Eigen::Vector3d (&qJoint)[NUM_LEGS],
                               const Eigen::Vector3d (&dqJoint)[NUM_LEGS]) {
  auto& x = observation_.state;
  if (model_ == MpcModel::Centroidal) {
    Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> q, dq;
    for (size_t i = 0; i < NUM_LEGS; i++) {
      q.segment<3>(3 * i) = qJoint[i];
      dq.segment<3>(3 * i) = dqJoint[i];
    }
    centroidalStateFromBase<double>(robotModel_, basePos, Eigen::Vector3d(rpy(2), rpy(1), rpy(0)), omegaWorld, baseVelWorld, q, dq, x);
  } else {
    const Eigen::Vector3d r = rBody2World * interface_->getModelParams().comOffsetBody;  // base -> CoM, world
    x.segment<3>(IDX_POS) = basePos + r;
    x(IDX_EULER + 0) = rpy(2);  // yaw
    x(IDX_EULER + 1) = rpy(1);  // pitch
    x(IDX_EULER + 2) = rpy(0);  // roll
    x.segment<3>(IDX_VEL) = baseVelWorld + omegaWorld.cross(r);
    x.segment<3>(IDX_OMEGA) = omegaWorld;
  }

  contact_flag_t flags;
  for (size_t i = 0; i < NUM_LEGS; i++) flags[i] = contact[i] == 1;
  observation_.mode = contactFlagsToMode(flags);
  observation_.time = time;

  mrt_->setCurrentObservation(observation_);
  lastObservationTime_ = time;
  haveObservation_ = true;
}

MpcBridge::Status MpcBridge::evaluate(double time, double maxSolutionAge) {
  if (!active_) return Status::Inactive;
  mrt_->updatePolicy();
  if (!mrt_->initialPolicyReceived()) return Status::NoSolution;

  const double t0 = mrt_->getCommand().mpcInitObservation_.time;
  if (t0 < activationTime_) return Status::NoSolution;  // computed before the last activation
  solutionAge_ = time - t0;
  if (lastSolveFailed_) return Status::SolverError;
  if (solutionAge_ > maxSolutionAge) return Status::TooOld;

  mrt_->evaluatePolicy(time, observation_.state, xOpt_, uOpt_, modeOpt_);
  if (!xOpt_.allFinite() || !uOpt_.allFinite()) return Status::NotFinite;
  if (model_ == MpcModel::Centroidal) {
    size_t modeNext = modeOpt_;
    mrt_->evaluatePolicy(time + kLookahead, observation_.state, xNext_, uNext_, modeNext);
    nextValid_ = modeNext == modeOpt_ && xNext_.allFinite() && uNext_.allFinite();
    if (nextValid_) {
      jointAcc_ = (uNext_.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ) - uOpt_.segment<CENTROIDAL_NUM_JOINTS>(IDX_C_DQ)) / kLookahead;
    }
  }
  return Status::Valid;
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

Eigen::Vector3d MpcBridge::terrainNormalFromSlope(double roll, double pitch, double yaw) {
  // plane z = a0 + a1 x + a2 y in the yaw frame with roll = atan(a2), pitch = atan(-a1)  =>  n ~ (-a1, -a2, 1)
  const Eigen::Vector3d nYaw = Eigen::Vector3d(std::tan(pitch), -std::tan(roll), 1.0).normalized();
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * nYaw;
}

void MpcBridge::computeBaseReference(const std::array<Eigen::Vector3d, 4>& footPos, const Eigen::Vector3d& terrainNormal,
                                     BaseReference& ref) const {
  if (model_ == MpcModel::Centroidal) {
    // equations 3-5 at the optimal state and input; the contact points come from the state (leg kinematics)
    const Eigen::Vector3d contactOffset = footRadius_ * terrainNormal;
    centroidalBaseAcceleration<double>(robotModel_, xOpt_, uOpt_, jointAcc_, contactOffset, interface_->getModelParams().gravity,
                                       ref.omega, ref.vel, ref.domega, ref.acc);
    ref.pos = xOpt_.segment<3>(IDX_C_POS);
    ref.rpy << xOpt_(IDX_C_EULER + 2), xOpt_(IDX_C_EULER + 1), xOpt_(IDX_C_EULER + 0);
    for (size_t i = 0; i < NUM_LEGS; i++) ref.forces[i] = uOpt_.segment<3>(IDX_C_FORCE + 3 * i);
    return;
  }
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

void MpcBridge::computeFootReference(FootReference& ref) {
  if (model_ != MpcModel::Centroidal) throw std::logic_error("[MpcBridge::computeFootReference] centroidal model only");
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

  // terrain normal from the slope estimate of the trajectory layer (friction pyramid and contact point offset)
  footholds.terrainNormal = terrainNormalFromSlope(s.rpyDes(0), s.rpyDes(1), s.yaw);
  if (model_ == MpcModel::Centroidal) {
    buildSwingHeights(s, preview_, interface_->swingClearance(), footholds);
  } else {
    // footholds: contact point = foot sphere center - radius * normal
    for (size_t i = 0; i < NUM_LEGS; i++) {
      footholds.legs[i].clear();
      for (const auto& st : preview_.stances[i]) {
        footholds.legs[i].push_back({st.tStart, st.tEnd, st.pos - footRadius_ * footholds.terrainNormal});
      }
    }
  }

  // targets: from the desired base pose of this tick, moving with the joystick command (zero in STAND)
  const bool stand = s.gait.getGaitType() == STAND;
  Eigen::Vector3d vBody = stand ? Eigen::Vector3d::Zero() : s.vBodyCmd;
  vBody(2) = 0.0;
  const double wz = stand ? 0.0 : s.wzCmd;
  const double roll = s.rpyDes(0), pitch = s.rpyDes(1);
  const bool centroidal = model_ == MpcModel::Centroidal;
  const Eigen::Vector3d& comOffset = centroidal ? nominalComOffsetBody_ : interface_->getModelParams().comOffsetBody;
  const ocs2::vector_t xNominal = interface_->getNominalState();  // Centroidal: joints at the nominal stance

  const size_t n = static_cast<size_t>(std::ceil(horizon / targetDt_)) + 1;
  targets.timeTrajectory.resize(n);
  targets.stateTrajectory.resize(n);
  targets.inputTrajectory.resize(n);
  Eigen::Vector3d basePos = s.posDes;
  double yaw = s.yaw;
  for (size_t k = 0; k < n; k++) {
    const double t = s.time + k * targetDt_;
    const Eigen::Matrix3d R = rotZyx(yaw, pitch, roll);
    const Eigen::Vector3d r = R * comOffset;
    const Eigen::Vector3d omega(0.0, 0.0, wz);
    const Eigen::Vector3d vWorld = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * vBody;

    ocs2::vector_t x = xNominal;
    if (centroidal) {
      // momentum of the robot moving as one body in the nominal stance: l / m = v_com, k / m = I_G omega / m
      x.segment<3>(IDX_C_VCOM) = vWorld + omega.cross(r);
      x.segment<3>(IDX_C_ANG) = R * (nominalInertiaBody_ * (R.transpose() * omega)) / nominalMass_;
      x.segment<3>(IDX_C_POS) = basePos;
      x(IDX_C_EULER + 0) = yaw;
      x(IDX_C_EULER + 1) = pitch;
      x(IDX_C_EULER + 2) = roll;
    } else {
      x.segment<3>(IDX_POS) = basePos + r;
      x(IDX_EULER + 0) = yaw;
      x(IDX_EULER + 1) = pitch;
      x(IDX_EULER + 2) = roll;
      x.segment<3>(IDX_VEL) = vWorld + omega.cross(r);
      x.segment<3>(IDX_OMEGA) = omega;
    }
    targets.timeTrajectory[k] = t;
    targets.stateTrajectory[k] = std::move(x);
    targets.inputTrajectory[k] = interface_->getNominalInput(modeSchedule.modeAtTime(t));

    // advance with the midpoint yaw (exact for constant command up to O(dt^3))
    basePos += Eigen::AngleAxisd(yaw + 0.5 * wz * targetDt_, Eigen::Vector3d::UnitZ()) * vBody * targetDt_;
    yaw += wz * targetDt_;
  }
}

}  // namespace legged_mpc
