# Mirror of the DesiredStates struct (legged_common/DataTypes.hpp) produced by Trajectory.
# Foot arrays are ordered RF, LF, RB, LB.
Header header
string gait_name

geometry_msgs/Vector3 rpy_des
geometry_msgs/Vector3 pos_des

# World frame
geometry_msgs/Vector3 vWorld_des
geometry_msgs/Vector3 aWorld_des
geometry_msgs/Vector3 omegaWorld_des
geometry_msgs/Vector3 domegaWorld_des
geometry_msgs/Vector3[4] pFootWorld_des
geometry_msgs/Vector3[4] vFootWorld_des
geometry_msgs/Vector3[4] aFootWorld_des

# Body frame (pFoot_des / vFoot_des / aFoot_des are relative to each hip)
geometry_msgs/Vector3 vBody_des
geometry_msgs/Vector3 aBody_des
geometry_msgs/Vector3 omegaBody_des
geometry_msgs/Vector3 domegaBody_des
geometry_msgs/Vector3[4] pFoot_des
geometry_msgs/Vector3[4] vFoot_des
geometry_msgs/Vector3[4] aFoot_des

int8[4] contactStates
