#pragma once

#include <array>
#include <cstdint>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <Eigen/Dense>

#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_sqp/SqpMpc.h>

#include <rbdyn/RigidBodyModel.hpp>

#include "legged_mpc/CentroidalMpcInterface.h"
#include "legged_mpc/SrbMpcInterface.h"
#include "legged_trajectory/TrajectoryPreview.hpp"

namespace legged_mpc {

/**
 * Srb: single rigid body, footholds from the trajectory layer (12 states, SrbDefinitions.h).
 * Centroidal: centroidal dynamics with joints, the MPC chooses the footholds (24 states, CentroidalDefinitions.h).
 */
enum class MpcModel { Srb, Centroidal };

/** "srb" or "centroidal"; throws on anything else. */
MpcModel mpcModelFromString(const std::string& name);
const char* mpcModelName(MpcModel model);

/**
 * Connects the 500 Hz control loop with the MPC (either model) running in its own thread (one process, no ROS).
 *
 * Control thread (real time, never waits for the MPC):
 *   setSnapshot()    try_lock copy of the fixed size trajectory snapshot (skipped this tick if the MPC thread holds it)
 *   setObservation() base state and joints -> MPC state, OCS2 short lock_guard
 *   evaluate()       updatePolicy (try_lock) + evaluatePolicy at the current time
 *
 * MPC thread: advanceMpc() in a loop. Inside the solver's preSolverRun() the reference manager callback copies the
 * latest snapshot and builds mode schedule, foothold plan (Srb: contact points, Centroidal: swing heights) and target
 * trajectories from it, so all three are fixed for the whole solve (OCS2 solver synchronized references).
 *
 * Time base: the controller time given with the snapshot and the observation (same clock).
 */
class MpcBridge {
 public:
  struct Stats {
    double lastSolveMs = 0.0;
    double maxSolveMs = 0.0;
    double meanSolveMs = 0.0;
    size_t solveCount = 0;
    size_t failCount = 0;
    size_t overPeriodCount = 0;   // solves that took longer than the MPC period (1 / mpcDesiredFrequency)
    // histogram of the solve times, bins of kBinMs; the last bin also holds everything above
    static constexpr double kBinMs = 0.25;
    std::array<uint32_t, 240> histogram{};
    /** Solve time below which the fraction p of the solves lies (upper edge of the histogram bin) [ms]. */
    double percentileMs(double p) const {
      size_t total = 0, sum = 0;
      for (uint32_t c : histogram) total += c;
      for (size_t i = 0; i < histogram.size(); i++) {
        sum += histogram[i];
        if (sum >= p * total && sum > 0) return (i + 1) * kBinMs;
      }
      return 0.0;
    }
  };

  MpcBridge(const std::string& taskFile, const std::string& urdfFile, bool verbose = true, MpcModel model = MpcModel::Srb);
  ~MpcBridge();

  MpcBridge(const MpcBridge&) = delete;
  MpcBridge& operator=(const MpcBridge&) = delete;

  /** Starts / stops using the MPC (control thread; no waiting). Solutions computed before activate() are ignored. */
  void activate(double time);
  void deactivate();

  /** Control thread: latest trajectory snapshot (try_lock, no allocation). */
  void setSnapshot(const PreviewSnapshot& snapshot);

  /**
   * Control thread: current measured state. Base pose/twist in the world frame (rpy unwrapped, ZYX), contact flags of
   * the gait scheduler (planned contact, legs RF, LF, RH, LH), measured joint angles and velocities (HAA, HFE, KFE per
   * leg; used by the centroidal model only: momentum h = A(q) [omega; v_base; dq]).
   */
  void setObservation(double time, const Eigen::Vector3d& basePos, const Eigen::Vector3d& rpy, const Eigen::Matrix3d& rBody2World,
                      const Eigen::Vector3d& baseVelWorld, const Eigen::Vector3d& omegaWorld, const std::array<int, 4>& contact,
                      const Eigen::Vector3d (&qJoint)[NUM_LEGS], const Eigen::Vector3d (&dqJoint)[NUM_LEGS]);

  /**
   * Control thread: takes the newest policy and evaluates it at time. Returns true if a usable solution exists
   * (received after activate(), finite, not older than maxSolutionAge); the outputs below are then valid.
   */
  enum class Status { Valid = 0, NoSolution = 1, TooOld = 2, NotFinite = 3, SolverError = 4, Inactive = 5 };
  Status evaluate(double time, double maxSolutionAge);
  static const char* statusName(Status status);

  /** Base (body frame origin) references from the evaluated MPC solution, world frame. */
  struct BaseReference {
    Eigen::Vector3d pos, rpy, vel, omega;  // rpy: roll, pitch, yaw (yaw unwrapped as the state)
    Eigen::Vector3d acc, domega;           // model dynamics at the optimal state and input (Centroidal: with the planned joint accelerations)
    std::array<Eigen::Vector3d, 4> forces; // MPC contact forces, legs RF, LF, RH, LH
  };
  /**
   * Control thread, after evaluate() returned Valid. footPos: foot points of the trajectory layer (sphere centers,
   * world); the contact point is footPos - footRadius * terrainNormal (Srb only: the centroidal model has the feet in
   * its state). Srb: fixed size math only (no allocation); Centroidal: rbdyn calls as in the WBC.
   */
  void computeBaseReference(const std::array<Eigen::Vector3d, 4>& footPos, const Eigen::Vector3d& terrainNormal,
                            BaseReference& ref) const;

  /** Foot points (sphere centers) and joints from the evaluated MPC solution, centroidal model only. */
  struct FootReference {
    std::array<Eigen::Vector3d, 4> pos, vel;  // world, legs RF, LF, RH, LH
    std::array<Eigen::Vector3d, 4> acc;       // slope of the planned foot velocity (see plannedJointAcc())
    std::array<Eigen::Vector3d, 4> q, dq;     // HAA, HFE, KFE
  };
  /** Control thread, after evaluate() returned Valid. */
  void computeFootReference(FootReference& ref);

  /**
   * Centroidal model: joint accelerations of the plan. The joint velocities are inputs, linear between the nodes of
   * the solution: slope from the policy at time and time + 2 ms. If a contact change lies in between (the inputs jump
   * there), the value of the previous control tick is kept.
   */
  const Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>& plannedJointAcc() const { return jointAcc_; }

  /** Terrain normal (world) from the slope estimate of the trajectory layer (roll, pitch of the plane in the yaw frame). */
  static Eigen::Vector3d terrainNormalFromSlope(double roll, double pitch, double yaw);

  const ocs2::vector_t& getOptimalState() const { return xOpt_; }  // MPC state at time (layout of the selected model)
  const ocs2::vector_t& getOptimalInput() const { return uOpt_; }  // contact forces, world, legs RF, LF, RH, LH
  size_t getOptimalMode() const { return modeOpt_; }
  double getSolutionAge() const { return solutionAge_; }          // time - start time of the used solution [s]
  const ocs2::vector_t& getObservationState() const { return observation_.state; }
  size_t getObservationMode() const { return observation_.mode; }
  Stats getStats() const;

  MpcModel getModel() const { return model_; }
  const SrbMpcInterface& getInterface() const { return *interface_; }

 private:
  void mpcThreadLoop();
  void updateReferences(ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState,
                        ocs2::TargetTrajectories& targetTrajectories, ocs2::ModeSchedule& modeSchedule, FootholdPlan& footholdPlan);
  ocs2::TargetTrajectories makeInitialTargets() const;

  const MpcModel model_;
  std::unique_ptr<SrbMpcInterface> interface_;
  const CentroidalMpcInterface* centroidal_ = nullptr;  // interface_ when model_ is Centroidal

  // Centroidal model, control thread only (rbdyn caches its state): observation and references
  mutable RigidBodyModel<double> robotModel_;
  // Centroidal model, nominal stance in the base frame (targets, read by the MPC thread)
  double nominalMass_ = 0.0;
  Eigen::Vector3d nominalComOffsetBody_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d nominalInertiaBody_ = Eigen::Matrix3d::Identity();
  std::unique_ptr<ocs2::SqpMpc> mpc_;
  std::unique_ptr<ocs2::MPC_MRT_Interface> mrt_;

  double previewHorizon_;
  double targetDt_ = 0.05;
  double footRadius_ = 0.02;   // trajectory layer foot point = sphere center; contact point = center - r * normal

  // snapshot exchange (control thread writes, MPC thread reads)
  std::mutex snapshotMutex_;
  PreviewSnapshot snapshotBuffer_;
  bool snapshotValid_ = false;   // guarded by snapshotMutex_
  PreviewSnapshot snapshotMpc_;  // MPC thread copy
  TrajectoryPreview preview_;    // MPC thread

  // control thread state
  ocs2::SystemObservation observation_;
  ocs2::vector_t xOpt_, uOpt_;
  // Centroidal: policy one control period ahead, for the slopes of the planned joint and foot velocities
  static constexpr double kLookahead = 0.002;
  ocs2::vector_t xNext_, uNext_;
  bool nextValid_ = false;   // same mode at time and time + kLookahead
  Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> jointAcc_ = Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>::Zero();
  std::array<Eigen::Vector3d, 4> footAcc_{{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
  size_t modeOpt_ = MODE_STANCE;
  double solutionAge_ = 1e9;
  double activationTime_ = 0.0;

  // thread control
  std::atomic<bool> running_{true};
  std::atomic<bool> active_{false};
  std::atomic<bool> resetRequested_{false};
  std::atomic<bool> haveObservation_{false};
  std::atomic<bool> haveSnapshot_{false};
  std::atomic<double> lastObservationTime_{-1.0};
  std::thread thread_;

  mutable std::mutex statsMutex_;   // MPC thread writes, getStats() copies (not called in the real-time path)
  Stats stats_;
  std::atomic<double> lastSolveMs_{0.0};
  std::atomic<size_t> solveCount_{0};
  std::atomic<size_t> failCount_{0};
  std::atomic<bool> lastSolveFailed_{false};

 public:
  // lock free counters for the real-time log
  double lastSolveMs() const { return lastSolveMs_.load(); }
  size_t solveCount() const { return solveCount_.load(); }
  size_t failCount() const { return failCount_.load(); }
};

}  // namespace legged_mpc
