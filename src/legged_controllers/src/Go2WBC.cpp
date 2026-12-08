#include <legged_controllers/Go2WBC.h>
#include <pluginlib/class_list_macros.hpp>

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
    delete unitreeGo2;
    delete traj;
    delete estimator;
    delete wbc;
  }//sub_command_.shutdown(); }

  bool Go2WBC::init(hardware_interface::RobotHW *robot_hw, ros::NodeHandle &n)
  {
    ROS_INFO("TabletController | Init");

    go2Model = RigidBodyModel<double>("/home/erim/go2_ws/src/legged_examples/legged_unitree/legged_unitree_description/urdf/go2/go2.urdf", ReferenceFrame::GLOBAL);
    unitreeGo2 = new Robot();
    traj = new Trajectory(&estResult, 0.002);
    estimator = new Estimator(unitreeGo2, 0.002);
    wbc = new WBC(unitreeGo2, &go2Model, &desStates, &estResult, &lowStates);
    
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
    
    initial_time = ros::Time::now();
    params_last_published = ros::Time::now();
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
    estimator->run(lowStates, traj->conState);
    estResult = estimator->getResult();
    genCoord << estResult.orientation, estResult.pos, lowStates.qJoint[0], lowStates.qJoint[1], lowStates.qJoint[2], lowStates.qJoint[3];
    genVel << estResult.omegaWorld, estResult.vWorld, lowStates.dqJoint[0], lowStates.dqJoint[1], lowStates.dqJoint[2], lowStates.dqJoint[3];
    /* #endregion */ 

    /* #region: TRAJECTORY GENERATION WITH JOYSTICK */
    traj->trajGeneration();
    desStates = traj->getDesiredStates();
    // traj->trajGeneration(traj->Vcom_des, traj->pFoot, traj->Pcom_des, estResult.rWorld2Body);
    /* #endregion */

    /* #region: WBC */
    wbc->run(genCoord, genVel);
    tauFF << wbc->getJointTorques()[0], wbc->getJointTorques()[1], wbc->getJointTorques()[2], wbc->getJointTorques()[3];
    /* #endregion */

    /* #region: DAMPING MODE */
    if(std::fabs(estResult.rpy(0)) > 70*M_PI/180 || std::fabs(estResult.rpy(1)) > 70*M_PI/180){
      dampingMode = true;
      ROS_WARN_ONCE("Damping mode enabled");
    }
    /* #endregion */
    
    for (int i = 0; i < 12; i++) {      
      if(dampingMode) {
        joints_[i].setCommand(0, 0, 0, 2, 0);
      } else {
        joints_[i].setCommand(0, 0, 0, 0, tauFF(i));
      }
    }

  }

} // legged

PLUGINLIB_EXPORT_CLASS(legged::Go2WBC, controller_interface::ControllerBase)