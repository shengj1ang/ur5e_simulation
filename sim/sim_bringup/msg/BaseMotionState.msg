# All vectors and the base_link pose are expressed in header.frame_id (world).
# Linear motion is evaluated at the base_link origin, which is not the gimbal
# pivot - the six-axis model keeps associate_joint, so the two differ under
# tilt.
#
# `pose` is Gazebo's, at its physics timestamp. `twist` and `acceleration` are
# fitted from the pose over a short symmetric window, NOT taken from Gazebo's
# reported twist and not differenced from it. That combination came out at up
# to 88x the commanded peak with 99.6 % of its power above 10 Hz; see
# base_motion_state.py for why and docs/experiments/multisine_xyz/six_dof.md
# for the measurements. Fitted from the pose instead, over the same six cases:
#
#            peak / commanded peak        power above 10 Hz
#   linear        0.89 to 1.20                <= 0.7 %
#   rotation      1.25 to 1.89                <= 25 %
#
# with one outlier, roll in the mixed case, at 4.44x and 46 %.
#
# Consequences of the fit worth knowing:
#  - The three are consistent: the velocity is the derivative of the published
#    position and the acceleration the derivative of that velocity.
#  - Zero phase error, because the window is centred on the sample being
#    reported. The stamp is that sample's, so the values are correctly
#    timestamped, but they arrive (window-1)/2 samples late - 35 ms at the
#    15-sample, 200 Hz default. Read /base_pose_ground_truth for the newest
#    pose. That window costs 1.2 % of gain at 1.75 Hz and 23 % at 8 Hz, so it
#    is sized for rotation work; shorten it for a disturbance reaching 8 Hz.
#  - The angular fields carry the world angular velocity and acceleration,
#    including the cross terms between the moving roll, pitch and yaw axes,
#    not the Euler angle rates.
#  - `acceleration_valid` covers time continuity only: false until the window
#    is full, and after a sample gap over `max_interval` restarts it. It says
#    nothing about the accuracy above.
#
# For a feedforward input prefer /gantry/target_angular_acceleration and
# /gantry/base_linear_acceleration, which are analytic rather than measured.
std_msgs/Header header
string child_frame_id
geometry_msgs/Pose pose
geometry_msgs/Twist twist
geometry_msgs/Accel acceleration
bool acceleration_valid
