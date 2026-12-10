#include <legged_controllers/Go2DampingMode.h>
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
  Go2DampingMode::Go2DampingMode() {}
  Go2DampingMode::~Go2DampingMode() {};
  bool Go2DampingMode::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle &n)
  {
    ROS_INFO("DampingMode Go2 | Init");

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

    for(unsigned int i=0; i<n_joints_; i++)
    {
      const auto& joint_name = joint_names_[i];

      try
      {
        joints_.push_back(hw_eff->getHandle(joint_name));
      }
      catch (const hardware_interface::HardwareInterfaceException& e)
      {
        ROS_ERROR_STREAM("Exception thrown: " << e.what());
        return false;
      }

    }


    return true;
  }

  void Go2DampingMode::starting(const ros::Time& time)
  {
    ROS_INFO("DampingMode Go2 | Starting");

    // initial_time = ros::Time::now();
  }

  void Go2DampingMode::update(const ros::Time& time, const ros::Duration& period)
  {
    // real_time = (time - initial_time).toSec();
    for(unsigned int i=0; i<n_joints_; i++) {
      // if(i == 2 || i == 5) joints_[i].setCommand(0.0, 0.0, 0.0, 5.0, 0);
      // else joints_[i].setCommand(0.0, 0.0, 0.0, 2.0, 0);
      joints_[i].setCommand(0.0, 0.0, 0.0, 2.0, 0);
    }      
  }

} // legged


PLUGINLIB_EXPORT_CLASS( legged::Go2DampingMode, controller_interface::ControllerBase)