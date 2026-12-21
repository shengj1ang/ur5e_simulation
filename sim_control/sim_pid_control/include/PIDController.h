#ifndef PIDCONTROLLER_H
#define PIDCONTROLLER_H

#include "ros/ros.h"
#include "geometry_msgs/WrenchStamped.h"
#include "geometry_msgs/TwistStamped.h"
#include "geometry_msgs/Vector3Stamped.h"
#include "nav_msgs/Odometry.h"
#include <tf/transform_datatypes.h>
#include <tf_conversions/tf_eigen.h>
#include <tf/transform_listener.h>

#include "eigen3/Eigen/Core"
#include "eigen3/Eigen/Geometry"
#include "eigen3/Eigen/Dense"

#include "std_msgs/Float32.h"

#include "std_srvs/Trigger.h"

#include "sim_cartesian_velocity_control/OperationalSpaceDynamics.h"
#include "sim_bringup/BaseMotionState.h"

using namespace Eigen;

typedef Matrix<double, 7, 1> Vector7d;
typedef Matrix<double, 6, 1> Vector6d;
typedef Matrix<double, 6, 6> Matrix6d;
typedef Matrix<double, 3, 1> Vector3d;
typedef Matrix<double, 3, 3> Matrix3d;
typedef Matrix<double, 6, 6> Matrix6d;
typedef Matrix<double, 3, 6> Matrix3_6d;
typedef Matrix<double, 6, 3> Matrix6_3d;

class PIDController
{
protected:
  ////// ROS VARIABLES:
  // A handle to the node in ros
  ros::NodeHandle nh_;
  // Rate of the run loop
  ros::Rate loop_rate_;

  ///// Subscribers:
  // Subscriber for the arm state
  ros::Subscriber sub_arm_state_;
  ros::Subscriber sub_base_state_;
  ros::Subscriber sub_base_motion_;
  ros::Subscriber sub_ee_ground_truth_;
  ros::Subscriber sub_now_equilibrium_;
  ros::Subscriber sub_presuppose_;
  ros::Subscriber sub_ee_dynamics_;
  ros::Subscriber sub_commanded_rotation_;
  ////// Publishers:
  // Publisher for the twist of arm endeffector
  ros::Publisher pub_arm_cmd_;
  ros::Publisher pub_feedback_;
  /////// ADMITTANCE PARAMETERS:
  // M_a_ -> Desired mass of arm
  // D_a_ -> Desired damping of arm
  // K_ -> Desired Stiffness of the coupling
  Matrix6d K_p_, K_i_, K_d_;
  Matrix6d N_p_, N_d_;
  // Admittances through which the three model wrenches are turned into a
  // velocity contribution, in (m/s)/N and (rad/s)/(N m). Zero disables the
  // term, which is the default - see compute_pid().
  Matrix6d A_inertia_, A_coriolis_, A_gravity_;
  // Accumulated pose error for the integral term, and the anti-windup bound on
  // the term it produces (in m/s and rad/s, i.e. the unit of the output).
  Vector6d error_integral_;
  double integral_limit_;
  // equilibrium position of the coupling spring
  Vector3d equilibrium_position_;
  // equilibrium orientation of the coupling spring
  Quaterniond equilibrium_orientation_;

  // The same equilibrium carried into the world frame at the moment it was
  // received, which is what regulate_in_world_ regulates against. See
  // latch_equilibrium_in_world() and compute_pid().
  bool regulate_in_world_;
  Vector3d equilibrium_world_position_;
  Quaterniond equilibrium_world_orientation_;
  bool equilibrium_world_valid_;
  // True once /base_pose_ground_truth has been heard. Without it there is no
  // base pose to carry anything into world with.
  bool have_base_state_;

  // MANIPULATOR DYNAMICS, from sim_cartesian_dynamics_controller
  Matrix6d op_inertia_;      // Lambda
  Vector6d op_coriolis_;     // mu
  Vector6d op_gravity_;      // p
  bool dynamics_valid_;      // the publisher's own validity flag
  ros::Time last_dynamics_time_;
  bool model_feedforward_enabled_;  // any of the three admittances is nonzero

  // INPUT MODEL
  // Where the base's angular rate comes from, for the lever-arm term in the
  // feedforward's linear rows and for its rotational rows.
  //
  //   Measured  the rate the base pose reports. Reproduces every archived
  //             result, and is unusable at a nonzero N_p on the compliant
  //             six-axis base: its rotational joints give way, so the arm's
  //             own reaction torque rotates the base, the feedforward reads
  //             that rotation and commands more arm motion, which is more
  //             reaction torque. The rigid four-axis base has no such path,
  //             which is why N_p was usable there.
  //   None      drop the term. Leaves the feedforward reading the base's
  //             linear twist, which the arm cannot move.
  //   Commanded the rate the disturbance generator says it asked for. Carries
  //             the rotation that was actually commanded without carrying the
  //             arm's reaction to itself, so it compensates a commanded base
  //             rotation and still cuts the loop.
  enum class OmegaLever { Measured, None, Commanded };
  OmegaLever omega_lever_;
  // The commanded rate, in the frame the base pose reports its own twist in,
  // and when it arrived. Treated as zero once older than max_input_gap_: the
  // generator only publishes it for a case that commands a rotation.
  Vector3d commanded_omega_;
  ros::Time commanded_omega_time_;
  Vector6d model_affect_ee_twist_;
  Vector6d last_model_effect_ee_twist_;
  Vector6d model_affect_ee_acc_;
  Vector6d model_real_;

  // OUTPUT COMMANDS
  // final arm desired velocity
  Vector6d arm_desired_twist_final_;
  Vector6d last_arm_desired_twist_final_;

  Vector6d last_error_;

  // Vector6d total_error_;
  // Vector6d last_arm_real_twist_;

  // limiting the workspace of the arm
  Vector6d workspace_limits_;
  double arm_max_vel_;
  double arm_acc_upper_limit_;
  double arm_acc_lower_limit_;
  double frequency;
  double eps_;

  ////// TIMING
  // Every derivative and integral in here uses measured elapsed time, not the
  // nominal loop period: the control loop and the three input streams run at
  // different rates (loop 250 Hz, ee_state 125 Hz, base ground truth 50 Hz), so
  // loop_rate_.expectedCycleTime() is not the age of any of the signals.
  ros::Time last_control_time_;
  ros::Time last_base_state_time_;
  ros::Time last_arm_state_time_;
  ros::Publisher pub_sample_age_;
  // Longest gap still treated as continuous; a larger one means a stalled or
  // restarted publisher, and the derivative is dropped instead of spiking.
  //
  // It gates four separate things - the control period, the base acceleration
  // difference, the dynamics message's validity and the commanded-omega latch
  // - so it has to be read against the slowest input, not against the loop.
  // It was hard-coded at 0.5 s, which is 125 cycles of a 250 Hz loop and 25 of
  // a 50 Hz one: a stalled base feed stayed invisible for half a second. Size
  // it at about three intervals of the slowest input that matters.
  double max_input_gap_;

  // The two frames this node speaks. base_link and ee_link are the simulated
  // robot's, and they were hard-coded in three places. ur_robot_driver does
  // not publish an ee_link at all - the modern ur_description dropped it and
  // tool0 is the convention - so on hardware these have to be settable.
  std::string root_frame_;
  std::string tip_frame_;

  // WHEN the last base sample arrived, as against last_base_state_time_,
  // which is the stamp it carried. The two are far apart on purpose:
  // base_motion_state fits a window and stamps the result at the window's
  // CENTRE, so the fit has no group delay, and the node must then wait for the
  // second half of the window before it can emit. A healthy 200 Hz feed
  // therefore delivers samples stamped 60 to 70 ms in the past, which says
  // nothing at all about whether the feed is alive. Staleness has to be judged
  // on arrival, so it gets its own clock.
  ros::Time last_base_receive_time_ = ros::Time(0);

  // Where the base's motion comes from.
  //
  //   Odometry     nav_msgs/Odometry on pid_base_state_topic, and the
  //                feedforward acceleration is a backward difference of the
  //                transported twist taken in the callback. Every archived
  //                result was measured this way and it is still the default,
  //                so they all reproduce.
  //   MotionState  sim_bringup/BaseMotionState, whose pose, twist and
  //                acceleration all come from one symmetric quadratic fit -
  //                see base_motion_state.py. The acceleration is taken from
  //                the message and transported to the end effector
  //                analytically instead of being differenced here.
  //
  // Why it matters: a backward difference has no rejection above the band at
  // all, and its noise gain goes as 1/T, so it gets worse as the input gets
  // faster - sqrt(2)/T is 71 at 50 Hz and 339 at 240 Hz. The fitted node
  // exists precisely because of this (it was written after a 0.609 rad/s^2
  // commanded yaw acceleration came back as 53.5), and this controller was
  // differencing /base_pose_ground_truth itself and never reading it.
  enum class BaseSource { Odometry, MotionState };
  BaseSource base_source_;

  ////// STATE VARIABLES:
  // Arm state: position, orientation, and twist (in "ur5_arm_base_link")
  Vector3d arm_real_position_;
  Quaterniond arm_real_orientation_;
  Vector6d arm_real_twist_;
  Vector6d ee_map_real_twist_;

  Vector3d base_real_position_;
  Quaterniond base_real_orientation_;
  Vector6d base_real_twist_;

  ////// LOWPASS_FILTER
  Vector7d x_0, x_1, x_2, x_3, x_4, x_5, x_6;
  Vector7d y_0, y_1, y_2, y_3, y_4, y_5, y_6;
  Vector7d mid_x, mid_y;

  Vector3d cx_0, cx_1, cx_2, cx_3;
  Vector3d cy_0, cy_1, cy_2, cy_3;
  Vector3d cmid_y;

  // Transform from base_link to world
  Matrix6d rotation_base_;
  bool pid_flag_;
  // TF:
  // Listeners
  tf::TransformListener listener_ft_;
  tf::TransformListener listener_control_;
  tf::TransformListener listener_arm_;

  // 判断是否所有坐标系矩阵建立
  bool transformation;
  bool pid_ready_flag_;

  // Initialization
  void wait_for_transformations();

  // Control
  void compute_pid(double dt);

  // Callbacks
  void state_arm_callback(const nav_msgs::OdometryConstPtr msg);
  void base_state_callback(const nav_msgs::OdometryConstPtr msg);
  void base_motion_callback(const sim_bringup::BaseMotionStateConstPtr msg);
  /** \brief The part both base sources share: store the pose and twist, and
   * carry the twist to the end effector */
  Vector3d update_base_pose_and_twist(const ros::Time& stamp);
  /** \brief Tell the world the feedforward twist, as /check */
  void publish_base_feedforward();
  void ee_ground_truth_state_callback(const nav_msgs::OdometryConstPtr msg);
  void presuppose_callback(const geometry_msgs::TwistConstPtr msg);
  void ee_dynamics_callback(
      const sim_cartesian_velocity_control::OperationalSpaceDynamicsConstPtr msg);
  /** \brief Carry the current equilibrium into the world frame and keep it */
  void latch_equilibrium_in_world();
  /** \brief Whether the last dynamics message can be used this cycle */
  bool dynamics_usable() const;
  void now_equilibrium_callback(const geometry_msgs::PoseStampedConstPtr msg);
  void commanded_rotation_callback(const geometry_msgs::Vector3StampedConstPtr msg);
  // Util
  bool get_rotation_matrix(Matrix6d &rotation_matrix, tf::TransformListener &listener, std::string from_frame, std::string to_frame);

  void limit_to_workspace();
  void kalman_filter();
  void lowpass_filter();
  void send_commands_to_robot();

public:
  PIDController(ros::NodeHandle &n, double frequency,
                std::string cmd_topic_arm,
                std::string state_topic_arm,
                std::vector<double> K_p,
                std::vector<double> K_i,
                std::vector<double> K_d,
                std::vector<double> N_p,
                std::vector<double> N_d,
                std::vector<double> A_inertia,
                std::vector<double> A_coriolis,
                std::vector<double> A_gravity,
                bool regulate_in_world,
                std::string topic_ee_dynamics,
                std::vector<double> workspace_limits,
                double arm_max_vel,
                double arm_acc_upper_limit,
                double arm_acc_lower_limit,
                double integral_limit);
  void run();
};

#endif // PIDCONTROLLER_H
