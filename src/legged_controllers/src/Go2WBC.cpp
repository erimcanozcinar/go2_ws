#include <legged_controllers/Go2WBC.h>
#include <pluginlib/class_list_macros.hpp>
#include <ros/package.h>

namespace legged
{

  /**
   * \brief Forward command controller for a set of effort controlled joints (torque or force).
   *
   * This class forwards the commanded efforts down to a set of joints.
   *
   * \section ROS interface
   *
   * \param type Must be "JointGroupEffortController".
   * \param joints List of names of the joints to control.
   *
   * Subscribes to:
   * - \b command (std_msgs::Float64MultiArray) : The joint efforts to apply
   */
  Go2WBC::Go2WBC() {}
  Go2WBC::~Go2WBC() {
    mpcBridge.reset();   // joins the MPC thread
    delete unitreeGo2;
    delete traj;
    delete estimator;
    delete wbc;
  }//sub_command_.shutdown(); }

  bool Go2WBC::init(hardware_interface::RobotHW *robot_hw, ros::NodeHandle &n)
  {
    ROS_INFO("TabletController | Init");
    const std::string taskFile = ros::package::getPath("legged_mpc") + "/config/go2/task_centroidal.info";
    const std::string urdfFile = ros::package::getPath("legged_unitree_description") + "/urdf/go2/go2.urdf";

    go2Model = RigidBodyModel<double>(urdfFile, ReferenceFrame::GLOBAL);
    unitreeGo2 = new Robot<double>();
    estimator = new Estimator(unitreeGo2, 0.002);
    estResult = estimator->getResult();   // initial estimator state: the trajectory constructor reads it
    traj = new Trajectory(unitreeGo2, &estResult);
    wbc = new WBC(unitreeGo2, &go2Model, &desStates, &estResult, &lowStates);

    
    try {
      mpcBridge.reset(new legged_mpc::MpcBridge(taskFile, urdfFile, true));
    } catch (const std::exception& e) {
      ROS_ERROR("Go2WBC | MPC bridge could not be created: %s", e.what());
      return false;
    }
    ROS_INFO("Go2WBC | MPC bridge created, task file %s", taskFile.c_str());
    
    lowStates.imu.acc.setZero();
    lowStates.imu.gyro.setZero();
    lowStates.imu.orientation.setZero();
    lowStates.imu.rotationMatrix.setIdentity();

    for(int i=0; i<4; i++) {
        lowStates.qJoint[i].setZero();
        lowStates.dqJoint[i].setZero();
    }

    tauFF.resize(12);
    tauFF.setZero();
    dqRef.resize(12);
    dqRef.setZero();
    qRef.resize(12);
    qRef.setZero();
    genCoord.resize(19);
    genCoord.setZero();
    genVel.resize(18);
    genVel.setZero();

    hw_eff = robot_hw->get<HybridJointInterface>();

    joint_names_.push_back("RF_HAA");
    joint_names_.push_back("RF_HFE");
    joint_names_.push_back("RF_KFE");

    joint_names_.push_back("LF_HAA");
    joint_names_.push_back("LF_HFE");
    joint_names_.push_back("LF_KFE");

    joint_names_.push_back("RH_HAA");
    joint_names_.push_back("RH_HFE");
    joint_names_.push_back("RH_KFE");

    joint_names_.push_back("LH_HAA");
    joint_names_.push_back("LH_HFE");
    joint_names_.push_back("LH_KFE");

    n_joints_ = joint_names_.size();

    for (unsigned int i = 0; i < n_joints_; i++)
    {
      const auto &joint_name = joint_names_[i];

      try
      {
        joints_.push_back(hw_eff->getHandle(joint_name));
      }
      catch (const hardware_interface::HardwareInterfaceException &e)
      {
        ROS_ERROR_STREAM("Exception thrown: " << e.what());
        return false;
      }
    }

    ROS_INFO("Contact Init!");

    auto *contactInterface = robot_hw->get<ContactSensorInterface>();

    loadcells_.push_back(contactInterface->getHandle("LF_FOOT"));
    loadcells_.push_back(contactInterface->getHandle("RF_FOOT"));
    loadcells_.push_back(contactInterface->getHandle("LH_FOOT"));
    loadcells_.push_back(contactInterface->getHandle("RH_FOOT"));

    imu_ = robot_hw->get<hardware_interface::ImuSensorInterface>()->getHandle("base_imu");

    ROS_INFO("IMU Done!");

    
    return true;
  }

  void Go2WBC::starting(const ros::Time &time)
  {
    ROS_INFO("TabletController | Starting");

    lowStates.imu.orientation = estimator->orientationOffset(Quat(imu_.getOrientation()[3], 
                                                                 imu_.getOrientation()[0], 
                                                                 imu_.getOrientation()[1], 
                                                                 imu_.getOrientation()[2]));
    lowStates.imu.rotationMatrix = quaternionToRotationMatrix(lowStates.imu.orientation);
    lowStates.imu.acc << imu_.getLinearAcceleration()[0], imu_.getLinearAcceleration()[1], imu_.getLinearAcceleration()[2];
    lowStates.imu.gyro << imu_.getAngularVelocity()[0], imu_.getAngularVelocity()[1], imu_.getAngularVelocity()[2];
    lowStates.qJoint[0] << joints_[0].getPosition(), joints_[1].getPosition(), joints_[2].getPosition();   // RF
    lowStates.qJoint[1] << joints_[3].getPosition(), joints_[4].getPosition(), joints_[5].getPosition();   // LF
    lowStates.qJoint[2] << joints_[6].getPosition(), joints_[7].getPosition(), joints_[8].getPosition();   // RB
    lowStates.qJoint[3] << joints_[9].getPosition(), joints_[10].getPosition(), joints_[11].getPosition(); // LB
    lowStates.dqJoint[0] << joints_[0].getVelocity(), joints_[1].getVelocity(), joints_[2].getVelocity();   // RF
    lowStates.dqJoint[1] << joints_[3].getVelocity(), joints_[4].getVelocity(), joints_[5].getVelocity();   // LF
    lowStates.dqJoint[2] << joints_[6].getVelocity(), joints_[7].getVelocity(), joints_[8].getVelocity();   // RB
    lowStates.dqJoint[3] << joints_[9].getVelocity(), joints_[10].getVelocity(), joints_[11].getVelocity(); // LB

    genCoord << estResult.orientation, estResult.pos, lowStates.qJoint[0], lowStates.qJoint[1], lowStates.qJoint[2], lowStates.qJoint[3];
    genVel << estResult.omegaWorld, estResult.vWorld, lowStates.dqJoint[0], lowStates.dqJoint[1], lowStates.dqJoint[2], lowStates.dqJoint[3];
    
    traj->init();

    initial_time = ros::Time::now();
    params_last_published = ros::Time::now();

    mpcBridge->activate(time.toSec());
  }

  void Go2WBC::stopping(const ros::Time &time)
  {
    mpcBridge->deactivate();
    const legged_mpc::MpcBridge::Stats st = mpcBridge->getStats();
    ROS_INFO("Go2WBC | MPC solves %zu (failed %zu, longer than the MPC period %zu), solve time [ms]: mean %.2f, median %.2f, p99 %.2f, max %.2f",
             st.solveCount, st.failCount, st.overPeriodCount, st.meanSolveMs, st.percentileMs(0.5), st.percentileMs(0.99), st.maxSolveMs);
    ROS_INFO("Go2WBC | MPC footholds: %zu touchdowns, distance to the FootEndPos target [mm]: mean %.1f, max %.1f (mean forward %.1f, left %.1f)",
             st.touchdownCount, st.footholdDevMean*1e3, st.footholdDevMax*1e3, st.footholdDevForward*1e3, st.footholdDevLeft*1e3);
  }

  void Go2WBC::update(const ros::Time &time, const ros::Duration &period)
  {
    // std::vector<double> &commands = *commands_buffer_.readFromRT();
    real_time = (time - initial_time).toSec();
    
    /* #region: Get sensor data*/
    lowStates.imu.orientation = estimator->orientationOffset(Quat(imu_.getOrientation()[3], 
                                                                 imu_.getOrientation()[0], 
                                                                 imu_.getOrientation()[1], 
                                                                 imu_.getOrientation()[2]));
    lowStates.imu.rotationMatrix = quaternionToRotationMatrix(lowStates.imu.orientation);
    lowStates.imu.acc << imu_.getLinearAcceleration()[0], imu_.getLinearAcceleration()[1], imu_.getLinearAcceleration()[2];
    lowStates.imu.gyro << imu_.getAngularVelocity()[0], imu_.getAngularVelocity()[1], imu_.getAngularVelocity()[2];
    lowStates.qJoint[0] << joints_[0].getPosition(), joints_[1].getPosition(), joints_[2].getPosition();   // RF
    lowStates.qJoint[1] << joints_[3].getPosition(), joints_[4].getPosition(), joints_[5].getPosition();   // LF
    lowStates.qJoint[2] << joints_[6].getPosition(), joints_[7].getPosition(), joints_[8].getPosition();   // RB
    lowStates.qJoint[3] << joints_[9].getPosition(), joints_[10].getPosition(), joints_[11].getPosition(); // LB
    lowStates.dqJoint[0] << joints_[0].getVelocity(), joints_[1].getVelocity(), joints_[2].getVelocity();   // RF
    lowStates.dqJoint[1] << joints_[3].getVelocity(), joints_[4].getVelocity(), joints_[5].getVelocity();   // LF
    lowStates.dqJoint[2] << joints_[6].getVelocity(), joints_[7].getVelocity(), joints_[8].getVelocity();   // RB
    lowStates.dqJoint[3] << joints_[9].getVelocity(), joints_[10].getVelocity(), joints_[11].getVelocity(); // LB
    /* #endregion */

    /* #region: STATE ESTIMATOR */
    estimator->run(lowStates, traj->contacts);
    estResult = estimator->getResult();
    genCoord << estResult.orientation, estResult.pos, lowStates.qJoint[0], lowStates.qJoint[1], lowStates.qJoint[2], lowStates.qJoint[3];
    genVel << estResult.omegaWorld, estResult.vWorld, lowStates.dqJoint[0], lowStates.dqJoint[1], lowStates.dqJoint[2], lowStates.dqJoint[3];
    /* #endregion */ 

    /* #region: TRAJECTORY GENERATION WITH JOYSTICK */
    traj->run(0.002);
    desStates = traj->getDesiredStates();
    /* #endregion */

    /* #region: MPC bridge (base and swing foot references and contact forces from the MPC) */
    {
      const double tMpc = time.toSec();   // monotonic across controller restarts
      traj->getPreviewSnapshot(mpcSnapshot, tMpc);
      mpcBridge->setSnapshot(mpcSnapshot);
      mpcBridge->setObservation(tMpc, estResult.pos, estResult.rpy, estResult.vWorld, estResult.omegaWorld,
                                desStates.contactStates, lowStates.qJoint, lowStates.dqJoint);
      mpcBridge->update(tMpc, desStates);   // false: no MPC solution since starting(), desStates stays as the trajectory layer wrote it
      wbc->setDesiredContactForces(mpcBridge->getContactForces());
    }
    /* #endregion */

    /* #region: Inverse Kinematics */
    qRef.segment(0,3) = unitreeGo2->_RF.calcJointPos(desStates.pFoot_des[0]);
    qRef.segment(3,3) = unitreeGo2->_LF.calcJointPos(desStates.pFoot_des[1]);
    qRef.segment(6,3) = unitreeGo2->_RB.calcJointPos(desStates.pFoot_des[2]);
    qRef.segment(9,3) = unitreeGo2->_LB.calcJointPos(desStates.pFoot_des[3]);
    // dqRef.segment(0,3) = unitreeGo2->_RF.calcJointVel(desStates.vFoot_des[0], qRef.segment(0,3));
    // dqRef.segment(3,3) = unitreeGo2->_LF.calcJointVel(desStates.vFoot_des[1], qRef.segment(3,3));
    // dqRef.segment(6,3) = unitreeGo2->_RB.calcJointVel(desStates.vFoot_des[2], qRef.segment(6,3));
    // dqRef.segment(9,3) = unitreeGo2->_LB.calcJointVel(desStates.vFoot_des[3], qRef.segment(9,3));
    /* #endregion */

    /* #region: WBC */
    wbc->run(genCoord, genVel);
    tauFF << wbc->getJointTorques()[0], wbc->getJointTorques()[1], wbc->getJointTorques()[2], wbc->getJointTorques()[3];
    dqRef << wbc->getJointVelDes()[0], wbc->getJointVelDes()[1], wbc->getJointVelDes()[2], wbc->getJointVelDes()[3];
    mpcBridge->getJointReference(qRef, dqRef);   // joint PD references from the plan of the MPC (unchanged if it has no solution)
    /* #endregion */
    
    for (int i = 0; i < 12; i++) {   
      // setCommand(pos_des, vel_des, Kp, Kd, tauFF);
      if(desStates.contactStates[i/3] == 1) {
        joints_[i].setCommand(qRef(i), dqRef(i), 0.0, 1.5, tauFF(i));
      } else {
        joints_[i].setCommand(qRef(i), dqRef(i), 5.0, 1.5, tauFF(i));
      }
      // joints_[i].setCommand(qRef(i), dqRef(i), 5, 1.5, tauFF(i));
    }

  }

} // legged

PLUGINLIB_EXPORT_CLASS(legged::Go2WBC, controller_interface::ControllerBase)