// Trajectory test node
//
// Runs the Trajectory generator without a robot: the gamepad (/joy, through GamePad) gives the
// velocity commands, a kinematic "ideal tracking" simulation stands in for the state estimator,
// and every cycle the contents of DesiredStates are published on the "trajectory" topic.
//
// Simulation model (no dynamics):
//   ground : z = tan(slope) * x  (~slope_deg, default 0 = flat)
//   body   : follows the commanded velocity / yaw rate exactly, stays ~body_height above the
//            ground, roll/pitch parallel to the ground
//   feet   : swing -> follow the desired foot trajectory, but never below the ground
//            stance -> stay where they touched down
//
// Parameters (private): ~rate [Hz] (default 500), ~slope_deg (default 0), ~body_height (default initZc)

#include <ros/ros.h>
#include <cmath>
#include <algorithm>
#include "legged_trajectory/Trajectory.hpp"
#include "legged_trajectory/DesiredStates.h"

namespace {

void toMsg(const Eigen::Vector3d& v, geometry_msgs::Vector3& m) {
    m.x = v(0); m.y = v(1); m.z = v(2);
}

void toMsg(const std::array<Eigen::Vector3d, 4>& v, boost::array<geometry_msgs::Vector3, 4>& m) {
    for (int i = 0; i < 4; i++) toMsg(v[i], m[i]);
}

class KinematicSim {
public:
    KinematicSim(double slopeDeg, double bodyHeight) : tanSlope_(std::tan(slopeDeg * M_PI / 180.0)), h_(bodyHeight) {}

    double groundZ(double x) const { return tanSlope_ * x; }

    // Body orientation parallel to the ground for the given yaw
    Eigen::Vector3d rpy(double yaw) const {
        const double gx =  tanSlope_ * std::cos(yaw);   // slope along the heading
        const double gy = -tanSlope_ * std::sin(yaw);   // slope to the left
        return Eigen::Vector3d(std::atan(gy), -std::atan(gx), yaw);
    }

    void init(EstimatorData& est, const Trajectory& traj) {
        pos_ << 0.0, 0.0, groundZ(0.0) + h_;
        yaw_ = 0.0;
        vWorld_.setZero();
        wz_ = 0.0;
        const std::array<Eigen::Vector3d, 4> pHip = {traj._RF.pHip2Body, traj._LF.pHip2Body,
                                                     traj._RB.pHip2Body, traj._LB.pHip2Body};
        for (int i = 0; i < 4; i++) {
            pHip_[i] = pHip[i];
            Eigen::Vector3d p = pos_ + pHip[i] + traj.pFoot_initial[i];
            foot_[i] << p(0), p(1), groundZ(p(0));
            contactPrev_[i] = 1;
        }
        fillEstimator(est);
    }

    // Advance the simulated robot using the last desired states
    void step(const DesiredStates& des, double dt, EstimatorData& est) {
        // body: ideal tracking of the commanded planar velocity and yaw rate
        vWorld_ << des.vWorld_des(0), des.vWorld_des(1), 0.0;
        vWorld_(2) = tanSlope_ * vWorld_(0);
        wz_ = des.omegaBody_des(2);
        pos_ += vWorld_ * dt;
        pos_(2) = groundZ(pos_(0)) + h_;
        yaw_ += wz_ * dt;

        // feet
        for (int i = 0; i < 4; i++) {
            const int c = des.contactStates[i];
            if (c == 0) {
                foot_[i] = des.pFootWorld_des[i];
                foot_[i](2) = std::max(foot_[i](2), groundZ(foot_[i](0)));
            } else if (contactPrev_[i] == 0) {
                foot_[i](2) = groundZ(foot_[i](0));    // touchdown: drop onto the ground
            }
            contactPrev_[i] = c;
        }
        fillEstimator(est);
    }

private:
    void fillEstimator(EstimatorData& est) const {
        const Eigen::Vector3d rpyNow = rpy(yaw_);
        const Eigen::Matrix3d R = (Eigen::AngleAxisd(rpyNow(2), Eigen::Vector3d::UnitZ()) *
                                   Eigen::AngleAxisd(rpyNow(1), Eigen::Vector3d::UnitY()) *
                                   Eigen::AngleAxisd(rpyNow(0), Eigen::Vector3d::UnitX())).toRotationMatrix();
        est.rpy = rpyNow;
        est.rBody2World = R;
        est.rWorld2Body = R.transpose();
        est.drBody2World.setZero();
        est.drWorld2Body.setZero();
        est.pos = pos_;
        est.vWorld = vWorld_;
        est.vBody = R.transpose() * vWorld_;
        est.aWorld.setZero();
        est.aBody.setZero();
        est.omegaWorld << 0.0, 0.0, wz_;
        est.omegaBody = R.transpose() * est.omegaWorld;
        est.domegaWorld.setZero();
        est.domegaBody.setZero();
        for (int i = 0; i < 4; i++) {
            est.pFootBody[i] = R.transpose() * (foot_[i] - pos_);
            est.pFoot[i] = est.pFootBody[i] - pHip_[i];
            est.vFoot[i].setZero();
            est.vFootBody[i].setZero();
            est.ddqJoint[i].setZero();
        }
    }

    double tanSlope_, h_;
    Eigen::Vector3d pos_ = Eigen::Vector3d::Zero(), vWorld_ = Eigen::Vector3d::Zero();
    double yaw_ = 0.0, wz_ = 0.0;
    std::array<Eigen::Vector3d, 4> foot_, pHip_;
    std::array<int, 4> contactPrev_ = {1, 1, 1, 1};
};

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "trajectory_test_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    double rate, slopeDeg, bodyHeight;
    pnh.param("rate", rate, 500.0);
    pnh.param("slope_deg", slopeDeg, 0.0);
    pnh.param("body_height", bodyHeight, static_cast<double>(initZc));
    const double dt = 1.0 / rate;

    ros::Publisher pub = nh.advertise<legged_trajectory::DesiredStates>("trajectory", 10);

    EstimatorData est{};
    est.rBody2World.setIdentity();
    est.rWorld2Body.setIdentity();
    est.pos << 0.0, 0.0, bodyHeight;

    // GamePad (inside Trajectory) subscribes to /joy, so it must be created after ros::init
    Trajectory traj(&est, dt);
    KinematicSim sim(slopeDeg, bodyHeight);
    sim.init(est, traj);

    ROS_INFO("trajectory_test_node: %.0f Hz, slope %.1f deg. Start button toggles walking, D-pad selects the gait.",
             rate, slopeDeg);

    legged_trajectory::DesiredStates msg;
    ros::Rate loop(rate);
    while (ros::ok()) {
        ros::spinOnce();

        traj.trajGeneration();
        const DesiredStates des = traj.getDesiredStates();

        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "world";
        msg.gait_name = traj.gait->getGaitName();
        toMsg(des.rpy_des, msg.rpy_des);
        toMsg(des.pos_des, msg.pos_des);
        toMsg(des.vWorld_des, msg.vWorld_des);
        toMsg(des.aWorld_des, msg.aWorld_des);
        toMsg(des.omegaWorld_des, msg.omegaWorld_des);
        toMsg(des.domegaWorld_des, msg.domegaWorld_des);
        toMsg(des.pFootWorld_des, msg.pFootWorld_des);
        toMsg(des.vFootWorld_des, msg.vFootWorld_des);
        toMsg(des.aFootWorld_des, msg.aFootWorld_des);
        toMsg(des.vBody_des, msg.vBody_des);
        toMsg(des.aBody_des, msg.aBody_des);
        toMsg(des.omegaBody_des, msg.omegaBody_des);
        toMsg(des.domegaBody_des, msg.domegaBody_des);
        toMsg(des.pFoot_des, msg.pFoot_des);
        toMsg(des.vFoot_des, msg.vFoot_des);
        toMsg(des.aFoot_des, msg.aFoot_des);
        for (int i = 0; i < 4; i++) msg.contactStates[i] = static_cast<int8_t>(des.contactStates[i]);
        pub.publish(msg);

        sim.step(des, dt, est);
        loop.sleep();
    }
    return 0;
}
