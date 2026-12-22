#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <Eigen/Dense>

#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_sqp/SqpMpc.h>

#include "legged_common/DataTypes.hpp"
#include "legged_mpc/SrbMpcInterface.h"
#include "legged_trajectory/TrajectoryPreview.hpp"

namespace legged_mpc {

/**
 * Connects the 500 Hz control loop with the SRB MPC running in its own thread (one process, no ROS).
 *
 * Control thread (real time; waits for the MPC only in the first update() after activate()):
 *   setSnapshot()    try_lock copy of the fixed size trajectory snapshot (skipped this tick if the MPC thread holds it)
 *   setObservation() base state -> SRB state (CoM), OCS2 short lock_guard
 *   update()         updatePolicy (try_lock) + evaluatePolicy at the current time -> base references and contact forces
 *
 * Safety (all inside update()): the first call after activate() blocks until the first solution arrives (wall time
 * timeout); later, when a tick has no usable solution (too old, solver error, not finite), the last valid reference
 * is held; forces of legs that are not in contact are set to zero.
 *
 * MPC thread: advanceMpc() in a loop. Inside the solver's preSolverRun() the reference manager callback copies the
 * latest snapshot and builds mode schedule, foothold plan and target trajectories from it, so all three are fixed
 * for the whole solve (OCS2 solver synchronized references).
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
  };

  MpcBridge(const std::string& taskFile, const std::string& urdfFile, bool verbose = true);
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
   * the gait scheduler (planned contact, legs RF, LF, RH, LH).
   */
  void setObservation(double time, const Eigen::Vector3d& basePos, const Eigen::Vector3d& rpy, const Eigen::Matrix3d& rBody2World,
                      const Eigen::Vector3d& baseVelWorld, const Eigen::Vector3d& omegaWorld, const std::array<int, 4>& contact);

  enum class Status { Valid = 0, NoSolution = 1, TooOld = 2, NotFinite = 3, SolverError = 4, Inactive = 5 };
  static const char* statusName(Status status);

  /**
   * Control thread, once per tick after setSnapshot() and setObservation(): takes the newest policy, evaluates it at
   * time and writes the base references of the MPC (body frame origin, world frame) into desStates: pos_des, rpy_des,
   * vWorld_des, omegaWorld_des, aWorld_des, domegaWorld_des (see "Safety" above). Reads desStates.pFootWorld_des
   * (foot points of the trajectory layer, sphere centers; the contact point is footPos - footRadius * terrain normal,
   * the normal is the estimated ground normal of the last snapshot given to setSnapshot()).
   * Returns false if there has been no solution at all since activate(): desStates is then not changed (it keeps
   * the references of the trajectory layer) and getContactForces() gives zero.
   */
  bool update(double time, DesiredStates& desStates);
  /** MPC contact forces of the last update(), world frame, legs RF, LF, RH, LH (zero for legs not in contact). */
  const std::array<Eigen::Vector3d, 4>& getContactForces() const { return contactForces_; }

  const ocs2::vector_t& getOptimalState() const { return xOpt_; }  // SRB state at time (CoM, ZYX, v_com, omega)
  const ocs2::vector_t& getOptimalInput() const { return uOpt_; }  // contact forces, world, legs RF, LF, RH, LH
  size_t getOptimalMode() const { return modeOpt_; }
  double getSolutionAge() const { return solutionAge_; }          // time - start time of the used solution [s]
  const ocs2::vector_t& getObservationState() const { return observation_.state; }
  size_t getObservationMode() const { return observation_.mode; }
  Stats getStats() const;

  const SrbMpcInterface& getInterface() const { return *interface_; }

 private:
  /** Base (body frame origin) references from the evaluated MPC solution, world frame. */
  struct BaseReference {
    Eigen::Vector3d pos, rpy, vel, omega;  // rpy: roll, pitch, yaw (yaw unwrapped as the state)
    Eigen::Vector3d acc, domega;           // SRB dynamics at the optimal state and input, CoM -> base origin
    std::array<Eigen::Vector3d, 4> forces; // MPC contact forces, legs RF, LF, RH, LH
  };
  /** Takes the newest policy and evaluates it at time (xOpt_, uOpt_ valid if the result is Status::Valid). */
  Status evaluate(double time);
  /** After evaluate() returned Valid. Fixed size math only (no allocation). */
  void computeBaseReference(const std::array<Eigen::Vector3d, 4>& footPos, const Eigen::Vector3d& terrainNormal,
                            BaseReference& ref) const;
  void mpcThreadLoop();
  void updateReferences(ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState,
                        ocs2::TargetTrajectories& targetTrajectories, ocs2::ModeSchedule& modeSchedule, FootholdPlan& footholdPlan);
  ocs2::TargetTrajectories makeInitialTargets() const;

  std::unique_ptr<SrbMpcInterface> interface_;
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

  // mode schedule given to the solver at the previous solve (MPC thread), see updateReferences()
  ocs2::ModeSchedule lastModeSchedule_;
  double lastInitTime_ = 0.0, lastFinalTime_ = 0.0;   // horizon of that solve
  bool lastModeScheduleValid_ = false;

  // control thread state
  ocs2::SystemObservation observation_;
  ocs2::vector_t xOpt_, uOpt_;
  size_t modeOpt_ = MODE_STANCE;
  double solutionAge_ = 1e9;
  double activationTime_ = 0.0;
  Eigen::Vector3d terrainNormal_ = Eigen::Vector3d::UnitZ();   // world, ground normal of the last snapshot given to setSnapshot()
  std::array<int, 4> contact_{{1, 1, 1, 1}};   // contact flags of the last observation

  // safety (control thread)
  const double maxSolutionAge_ = 0.1;           // [s] older solutions are not used
  const double firstSolutionTimeout_ = 2.0;     // [s] wall time, first update() after activate()
  bool waitFirst_ = false;                      // set by activate(): the next update() waits for the first solution
  bool haveRef_ = false;                        // heldRef_ is a valid solution received since activate()
  BaseReference heldRef_;                       // last valid reference
  std::array<Eigen::Vector3d, 4> contactForces_{{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
  double lastWarnTime_ = -1e9;                  // throttles the "holding" warning to 1 Hz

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
