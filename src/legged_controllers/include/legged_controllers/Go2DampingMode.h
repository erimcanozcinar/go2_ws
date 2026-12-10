#ifndef DAMPING_MODE_H
#define DAMPING_MODE_H

// ROS Control includes
#include <controller_interface/multi_interface_controller.h>
#include <legged_common/hardware_interface/HybridJointInterface.h>

#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/joint_state_interface.h>

// Other includes
#include <pluginlib/class_list_macros.h>
#include <ros/ros.h>
#include <vector>

// Publishing and msgs
#include <realtime_tools/realtime_publisher.h>
#include <realtime_tools/realtime_buffer.h>
#include <ros/node_handle.h>
#include <ros/time.h>

#include <std_msgs/Float64MultiArray.h>
#include <sensor_msgs/Joy.h>

#include <eigen3/Eigen/Dense>

#include <cassert>
#include <ctime>
#include <memory>

#include <chrono>

namespace legged
{
class Go2DampingMode : public controller_interface::MultiInterfaceController<HybridJointInterface>
{

typedef Eigen::Matrix<double, 12, 1> Vec12;

public:
    Go2DampingMode();
    ~Go2DampingMode();

    bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle &n);
    void update(const ros::Time& time, const ros::Duration& dt);
    void starting(const ros::Time& time);

private:

    legged::HybridJointInterface* hw_eff;
    std::vector<HybridJointHandle> joints_;
    std::vector< std::string > joint_names_;
    unsigned int n_joints_;


}; // class

} // namespace

#endif // LEGGED_SQUAT_CONTROLLER_H