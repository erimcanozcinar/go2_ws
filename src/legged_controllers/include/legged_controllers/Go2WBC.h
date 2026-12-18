#ifndef GO2_WBC_H
#define GO2_WBC_H

// ROS Control includes
#include <legged_common/hardware_interface/HybridJointInterface.h>
#include <legged_common/hardware_interface/ContactSensorInterface.h>
#include <controller_interface/multi_interface_controller.h>
// #include <controller_interface/controller.h>
// #include <hardware_interface/robot_hw.h>

#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/joint_state_interface.h>
#include <hardware_interface/imu_sensor_interface.h>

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

#include <eigen3/Eigen/Dense>

#include "legged_trajectory/Trajectory.hpp"
#include "legged_estimator/StateEstimator.hpp"
#include "legged_controllers/WBC/WBC.hpp"
#include "rbdyn/RigidBodyModel.hpp"
#include "legged_trajectory/TrajectoryPreview.hpp"
#include "legged_mpc/MpcBridge.h"

#include <cassert>
#include <ctime>
#include <memory>
#include <thread>
#include <mutex>
#include <atomic>

#include <chrono>

namespace legged
{
class Go2WBC : public controller_interface::MultiInterfaceController<HybridJointInterface, hardware_interface::ImuSensorInterface, ContactSensorInterface>
{

typedef Eigen::Matrix<double, 12, 1> Vec12;

public:
    Go2WBC();
    ~Go2WBC();

    bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle &n);
    void update(const ros::Time& time, const ros::Duration& dt);
    void starting(const ros::Time& time);
    void stopping(const ros::Time& time);

    std::vector< std::string > joint_names_;

    std::vector<HybridJointHandle> joints_;
    std::vector<ContactSensorHandle> loadcells_;
    hardware_interface::ImuSensorHandle imu_;

    unsigned int n_joints_;

    ros::ServiceClient client;

private:
    ros::Time initial_time;
    ros::Time params_last_published;
    double real_time;

    legged::HybridJointInterface* hw_eff;

    /*#region: Declerations*/
    RigidBodyModel<double> go2Model;
    RobotStates lowStates;
    EstimatorData estResult;
    DesiredStates desStates;
    
    Robot<double>* unitreeGo2 = nullptr;
    Trajectory* traj = nullptr;    
    Estimator* estimator = nullptr;
    WBC* wbc = nullptr;

    Eigen::VectorXd tauFF, qRef,dqRef;
    Eigen::VectorXd genCoord, genVel;

    bool useMpc = false;    // ROS param "use_mpc" of the controller (default false)

    // MPC bridge (created when use_mpc is true): the SRB MPC runs in its own thread, follows the trajectory layer
    // and gives the WBC its base references and contact forces; safety fallback to the old behaviour per tick.
    double mpcMaxSolutionAge = 0.1;                       // [s] older solutions are treated as invalid
    std::unique_ptr<legged_mpc::MpcBridge> mpcBridge;
    PreviewSnapshot mpcSnapshot;
    legged_mpc::MpcBridge::BaseReference mpcRef;
    legged_mpc::MpcBridge::FootReference mpcFeet;   // mpc_model: centroidal
    bool mpcFallback = false;          // use_mpc: last tick ran the old behaviour
    ros::Time mpcLastWarn;

    bool dampingMode = false;
    bool first = false;

    /*#endregion*/

    void commandCB(const std_msgs::Float64MultiArray& msg);
}; // class

} // namespace

#endif 