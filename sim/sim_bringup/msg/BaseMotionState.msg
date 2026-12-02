# All vectors and the base_link pose are expressed in header.frame_id (world).
# Pose and twist come from Gazebo at its physics timestamp. Linear motion is
# evaluated at the base_link origin. Acceleration is derived from twist samples.
std_msgs/Header header
string child_frame_id
geometry_msgs/Pose pose
geometry_msgs/Twist twist
geometry_msgs/Accel acceleration
bool acceleration_valid
