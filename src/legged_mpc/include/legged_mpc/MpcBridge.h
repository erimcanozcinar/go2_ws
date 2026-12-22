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

#include "legged_common/DataTypes.hpp"
#include "legged_mpc/CentroidalMpcInterface.h"
#include "legged_trajectory/TrajectoryPreview.hpp"

namespace legged_mpc {

/**
 * Connects the 500 Hz control loop with the centroidal MPC running in its own thread (one process, no ROS).
 *
 * Control thread (real time; waits for the MPC only in the first update() after activate()):
 *   setSnapshot()    try_lock copy of the fixed size trajectory snapshot (skipped this tick if the MPC thread holds it)
 *   setObservation() base state and joints -> MPC state, OCS2 short lock_guard
 *   update()         updatePolicy (try_lock) + evaluatePolicy at the current time -> base, foot and joint references
 *                    and contact forces
 *
 * Safety (all inside update()): the first call after activate() blocks until the first solution arrives (wall time
 * timeout); later, when a tick has no usable solution (too old, solver error, not finite), the last valid reference
 * is held; forces of legs that are not in contact are set to zero.
 *
 * MPC thread: advanceMpc() in a loop. Inside the solver's preSolverRun() the reference manager callback copies the
 * latest snapshot and builds mode schedule, swing height profiles and target trajectories
 * from it, so all three are fixed for the whole solve (OCS2 solver synchronized references).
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
    // distance in the ground plane between where a foot landed and the last swing target of the trajectory layer's
    // FootEndPos (the "offset" the MPC chose), over all touchdowns [m]
    size_t touchdownCount = 0;
    double footholdDevMean = 0.0;
    double footholdDevMax = 0.0;
    double footholdDevForward = 0.0, footholdDevLeft = 0.0;   // mean of the signed difference in the yaw frame (landed - target)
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
   * the gait scheduler (planned contact, legs RF, LF, RH, LH), measured joint angles and velocities (HAA, HFE, KFE per
   * leg). The momentum part of the state is h = A(q) [omega; v_base; dq].
   */
  void setObservation(double time, const Eigen::Vector3d& basePos, const Eigen::Vector3d& rpy, const Eigen::Vector3d& baseVelWorld,
                      const Eigen::Vector3d& omegaWorld, const std::array<int, 4>& contact, const Eigen::Vector3d (&qJoint)[NUM_LEGS],
                      const Eigen::Vector3d (&dqJoint)[NUM_LEGS]);

  enum class Status { Valid = 0, NoSolution = 1, TooOld = 2, NotFinite = 3, SolverError = 4, Inactive = 5 };
  static const char* statusName(Status status);

  /**
   * Control thread, once per tick after setSnapshot() and setObservation(): takes the newest policy, evaluates it at
   * time and writes the references of the MPC (world frame) into desStates (see "Safety" above):
   *   base (body frame origin): pos_des, rpy_des, vWorld_des, omegaWorld_des, aWorld_des, domegaWorld_des
   *   feet (the MPC plans them itself): pFootWorld_des, vFootWorld_des, aFootWorld_des
   * The contact points are the foot points of the MPC state minus footRadius * terrain normal (the estimated ground
   * normal of the last snapshot given to setSnapshot()).
   * Returns false if there has been no solution at all since activate(): desStates is then not changed (it keeps
   * the references of the trajectory layer), getContactForces() gives zero and getJointReference() does nothing.
   */
  bool update(double time, DesiredStates& desStates);
  /** MPC contact forces of the last update(), world frame, legs RF, LF, RH, LH (zero for legs not in contact). */
  const std::array<Eigen::Vector3d, 4>& getContactForces() const { return contactForces_; }
  /**
   * Joint references of the last update() (joint angles are states of the MPC, joint velocities inputs), 12 values:
   * HAA, HFE, KFE of the legs RF, LF, RH, LH. Returns false and leaves q and dq untouched if the last update()
   * returned false.
   */
  bool getJointReference(Eigen::VectorXd& q, Eigen::VectorXd& dq) const;

  /**
   * Joint accelerations of the plan. The joint velocities are inputs, linear between the nodes of
   * the solution: slope from the policy at time and time + 2 ms. If a contact change lies in between (the inputs jump
   * there), the value of the previous control tick is kept.
   */
  const Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>& plannedJointAcc() const { return jointAcc_; }

  const ocs2::vector_t& getOptimalState() const { return xOpt_; }  // MPC state at time (CentroidalDefinitions.h)
  const ocs2::vector_t& getOptimalInput() const { return uOpt_; }  // contact forces (world, legs RF, LF, RH, LH), joint velocities
  size_t getOptimalMode() const { return modeOpt_; }
  double getSolutionAge() const { return solutionAge_; }          // time - start time of the used solution [s]
  const ocs2::vector_t& getObservationState() const { return observation_.state; }
  size_t getObservationMode() const { return observation_.mode; }
  Stats getStats() const;

  const CentroidalMpcInterface& getInterface() const { return *interface_; }

 private:
  /** Base (body frame origin) references from the evaluated MPC solution, world frame. */
  struct BaseReference {
    Eigen::Vector3d pos, rpy, vel, omega;  // rpy: roll, pitch, yaw (yaw unwrapped as the state)
    Eigen::Vector3d acc, domega;           // equations 3-5 at the optimal state and input, with the planned joint accelerations
    std::array<Eigen::Vector3d, 4> forces; // MPC contact forces, legs RF, LF, RH, LH
  };
  /** Foot points (sphere centers) and joints from the evaluated MPC solution. */
  struct FootReference {
    std::array<Eigen::Vector3d, 4> pos, vel;  // world, legs RF, LF, RH, LH
    std::array<Eigen::Vector3d, 4> acc;       // slope of the planned foot velocity (see plannedJointAcc())
    std::array<Eigen::Vector3d, 4> q, dq;     // HAA, HFE, KFE
  };
  /** Takes the newest policy and evaluates it at time (xOpt_, uOpt_ valid if the result is Status::Valid). */
  Status evaluate(double time);
  /**
   * After evaluate() returned Valid. The contact points are the foot points of the state minus
   * footRadius * terrainNormal. rbdyn calls as in the WBC.
   */
  void computeBaseReference(const Eigen::Vector3d& terrainNormal, BaseReference& ref) const;
  /** After evaluate() returned Valid. */
  void computeFootReference(FootReference& ref);
  void mpcThreadLoop();
  void updateReferences(ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t& initState,
                        ocs2::TargetTrajectories& targetTrajectories, ocs2::ModeSchedule& modeSchedule, FootholdPlan& footholdPlan);
  ocs2::TargetTrajectories makeInitialTargets() const;

  std::unique_ptr<CentroidalMpcInterface> interface_;

  // Control thread only (rbdyn caches its state): observation and references
  mutable RigidBodyModel<double> robotModel_;
  // Nominal stance in the base frame (targets, read by the MPC thread)
  double nominalMass_ = 0.0;
  Eigen::Vector3d nominalComOffsetBody_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d nominalInertiaBody_ = Eigen::Matrix3d::Identity();
  std::unique_ptr<ocs2::SqpMpc> mpc_;
  std::unique_ptr<ocs2::MPC_MRT_Interface> mrt_;

  double previewHorizon_;
  double targetDt_ = 0.05;
  double footRadius_ = 0.02;   // foot point = sphere center; contact point = center - r * normal

  // snapshot exchange (control thread writes, MPC thread reads)
  std::mutex snapshotMutex_;
  PreviewSnapshot snapshotBuffer_;
  bool snapshotValid_ = false;   // guarded by snapshotMutex_
  PreviewSnapshot snapshotMpc_;  // MPC thread copy
  TrajectoryPreview preview_;    // MPC thread

  // control thread state
  ocs2::SystemObservation observation_;
  ocs2::vector_t xOpt_, uOpt_;
  // Policy one control period ahead, for the slopes of the planned joint and foot velocities
  static constexpr double kLookahead = 0.002;
  ocs2::vector_t xNext_, uNext_;
  bool nextValid_ = false;   // same mode at time and time + kLookahead
  Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1> jointAcc_ = Eigen::Matrix<double, CENTROIDAL_NUM_JOINTS, 1>::Zero();
  std::array<Eigen::Vector3d, 4> footAcc_{{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
  size_t modeOpt_ = MODE_STANCE;
  double solutionAge_ = 1e9;
  std::atomic<double> activationTime_{0.0};   // written by activate(), read by the MPC thread
  Eigen::Vector3d terrainNormal_ = Eigen::Vector3d::UnitZ();   // world, ground normal of the last snapshot given to setSnapshot()
  std::array<int, 4> contact_{{1, 1, 1, 1}};   // contact flags of the last observation

  // safety (control thread)
  const double maxSolutionAge_ = 0.1;           // [s] older solutions are not used
  const double firstSolutionTimeout_ = 2.0;     // [s] wall time, first update() after activate()
  bool waitFirst_ = false;                      // set by activate(): the next update() waits for the first solution
  bool haveRef_ = false;                        // heldRef_ / heldFeet_ are a valid solution received since activate()
  BaseReference heldRef_;                       // last valid references
  FootReference heldFeet_;
  std::array<Eigen::Vector3d, 4> contactForces_{{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
  double lastWarnTime_ = -1e9;                  // throttles the "holding" warning to 1 Hz

  // foothold statistics (control thread, see Stats)
  std::array<int, 4> prevContact_{{1, 1, 1, 1}};
  double footholdDevSum_ = 0.0, footholdDevMax_ = 0.0;
  size_t footholdDevCount_ = 0;
  Eigen::Vector3d footholdDevBody_ = Eigen::Vector3d::Zero();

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
