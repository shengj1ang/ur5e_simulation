#ifndef CARTESIAN_VELOCITY_CONTROLLER_H
#define CARTESIAN_VELOCITY_CONTROLLER_H

#include <array>
#include <cstdint>
#include <memory>
#include <ros/node_handle.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Bool.h>
#include <hardware_interface/joint_command_interface.h>
#include <controller_interface/controller.h>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainiksolvervel_wdls.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainfksolvervel_recursive.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacdotsolver.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include <sim_bringup/BaseMotionState.h>
#include "sim_cartesian_velocity_control/kinematic_chain_controller_base.h"
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include "sim_cartesian_velocity_control/InertialFeedforwardState.h"
#include "sim_cartesian_velocity_control/InertiaExperimentState.h"

namespace controller_interface
{

/** \brief This class implements a ROS control cartesian velocity
 * controller. Its base class implements the core
 * of the controller.
 */

template<typename T>
class CartesianVelocityControllerBase:
  public KinematicChainControllerBase<T>
{
public:
  CartesianVelocityControllerBase() {}
  ~CartesianVelocityControllerBase() {}

  /** \brief The init function is called to initialize the controller from a
   * non-realtime thread with a pointer to the hardware interface, itself,
   * instead of a pointer to a RobotHW.
   *s
   * \param robot The specific hardware interface used by this controller.
   *
   * \param n A NodeHandle in the namespace from which the controller
   * should read its configuration, and where it should set up its ROS
   * interface.
   *
   * \returns True if initialization was successful and the controller
   * is ready to be started.
   */
  bool init(T *robot, ros::NodeHandle &n);

  /** \brief This is called from within the realtime thread just before the
   * first call to \ref update
   *
   * \param time The current time
   */
  void starting(const ros::Time& time);

  /*!
   * \brief Issues commands to the joint. Called at regular intervals
   */
  void update(const ros::Time& time, const ros::Duration& period);

  /*!
   * \brief Subscriber's callback function
   */
  void command_cart_vel(const geometry_msgs::TwistConstPtr &msg);

  /** \brief Write current commands to the hardware interface
   */
  virtual void writeVelocityCommands(const ros::Time& time, const ros::Duration& period) = 0;

  /** \brief Build the dynamics model and find the joint stiffness it needs */
  void setupFeedforward(ros::NodeHandle &n);

  /** \brief Work out how far ahead of the reference the position command has
   * to sit for the joint servos to land on it, given what the model says they
   * are carrying
   */
  void computeFeedforwardOffset();

  /** \brief Enforce the velocity cap and report a material reduction in scale.
   */
  bool limitJointVelocities();

  /** \brief Whether the last twist command has gone stale
   *
   * command_cart_vel takes an unstamped geometry_msgs/Twist and stores it, so
   * without this nothing ever expires: a velocity interface would keep
   * driving the arm at the last commanded twist after the commanding node
   * died, the network dropped, or the loop was paused. Under Gazebo the
   * position interface made that look harmless. On a real arm it is not.
   *
   * The age is measured against the arrival time of the last message, in the
   * controller manager's own clock, so it is simulated time under Gazebo and
   * wall time on hardware - the same clock the commanding node sleeps on
   * either way.
   */
  bool commandIsStale(const ros::Time& time);

  /** \brief Scale the commanded joint velocity so that no joint is driven
   * past its position limit within one period
   *
   * joint_limits_ has been read out of the robot description since this
   * controller was written and was never used anywhere. The inverse velocity
   * kinematics knows nothing about joint range: asked to hold the tool
   * against a base disturbance it will happily keep commanding velocity into
   * a hard stop, which under Gazebo wound a joint a full turn into its lower
   * limit (see the note on ur5e_robot in main.xacro) and on a real UR5e is a
   * protective stop.
   *
   * The whole vector is scaled by one factor, as limitJointVelocities() does
   * and for the same reason: clamping single joints would send the end
   * effector somewhere other than where it was told to go, while a uniform
   * scale keeps the direction and only slows the motion down. A joint already
   * inside the margin band is still free to be driven out of it, so this
   * cannot deadlock the arm against its own limit.
   */
  bool limitToJointRange(const ros::Duration& period);

  /** \brief Read the window each joint is held inside, from the description
   * or from a joint_min/joint_max override */
  void loadJointWindow(ros::NodeHandle &n);

protected:
  ros::Subscriber sub_command_; // Interface to external commands

  KDL::Twist x_dt_des_;      // Desired end-effector velocity
  KDL::JntArray q_dt_cmd_;      // Desired joint velocity
  // Commanded joint position, integrated from q_dt_cmd_ by the simulated
  // instantiation below. It is deliberately a state of the controller and not
  // re-read from the joint handles every cycle - see the comment on
  // CartesianVelocityControllerSim::writeVelocityCommands.
  KDL::JntArray q_cmd_;
  bool reference_unconstrained_ = false;
  int reference_ik_status_ = 0;
  bool reference_speed_limited_ = false;

  boost::shared_ptr<KDL::ChainIkSolverVel_wdls> ik_vel_solver_;

  // Damped least squares parameters of the IK solver, plus a hard cap on the
  // joint velocity it returns. See the comment on init() in the .cpp for the
  // measurements the defaults come from.
  double ik_sigma_min_;         // singular value below which damping starts
  double ik_lambda_;            // damping factor at the singularity
  double max_joint_velocity_;   // rad/s, on the norm of q_dt_cmd_; <=0 disables
  // How far the integrated position command may get ahead of the measured
  // position, in rad; <=0 disables the limit. See writeVelocityCommands().
  double max_command_lead_;
  // Longest a twist command may go unrefreshed before it is treated as gone,
  // in seconds; <=0 disables the watchdog. See commandIsStale().
  double command_timeout_;
  // How close a joint may be driven to its position limit, in rad; <=0
  // disables the guard. See limitToJointRange().
  double joint_limit_margin_;
  // The window each joint is held inside, root to tip. Defaults to the robot
  // description's own limits; joint_min/joint_max override them, which is how
  // the elbow-up branch is held without narrowing the description - see the
  // note on ur5e_robot in main.xacro for why that cannot go there.
  std::vector<double> joint_min_;
  std::vector<double> joint_max_;
  // Arrival time of the last twist command. Written from the subscriber
  // thread, read from the realtime thread, so it goes through a buffer -
  // a ros::Time is two words and is not written atomically.
  realtime_tools::RealtimeBuffer<ros::Time> last_command_stamp_;
  bool command_stale_ = false;   // latched, so the warning is printed once

  // Model-based position feedforward - see computeFeedforwardOffset()
  KDL::Chain dyn_chain_;                      // kdl_chain_ plus the tip payload
  boost::shared_ptr<KDL::ChainDynParam> dyn_param_;
  KDL::JntArray gravity_torque_;              // G(q)
  KDL::JntArray coriolis_torque_;             // C(q,qdot) qdot
  KDL::JntArray dq_ff_;                       // the offset, in rad
  std::vector<double> joint_stiffness_;       // Nm/rad, per joint
  double ff_gravity_;                         // weight on G(q)
  double ff_coriolis_;                        // weight on C(q,qdot) qdot
  bool ff_enabled_;                           // false without a stiffness

  boost::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::Odometry> > realtime_pub_;

  ros::Time last_publish_time_;
  double publish_rate_;

  KDL::FrameVel x_dot_;
  KDL::Frame x_;
  nav_msgs::Odometry msg_state_;

  boost::shared_ptr<KDL::ChainFkSolverVel> fk_vel_solver_;
  boost::shared_ptr<KDL::ChainFkSolverPos> fk_pos_solver_;
};

/** \brief Two different instantiations of the CartesianVelocityControllerBase
 * are provided here:
 * - CartesianVelocityController: with a VelocityJointInterface
 * - CartesianVelocityControllerSim: with a PositionJointInterface
 *   (for gazebo)
 */

/** The controller instance for the real hardware
 * */
class CartesianVelocityController :
  public CartesianVelocityControllerBase<hardware_interface::VelocityJointInterface> 
{
    /**
     * Write velocity commands through a velocity interface
     */
    void writeVelocityCommands(const ros::Time& time, const ros::Duration& period) override;
};

/**
 * The controller instance for simulationd in gazebo. As of now
 * gazebo does not provide a VelocityJointInterface and therefore we simulate
 * it here through a PositionJointInterface.
*/
class CartesianVelocityControllerSim :
  public CartesianVelocityControllerBase<hardware_interface::PositionJointInterface> 
{
public:
  bool init(hardware_interface::PositionJointInterface* robot, ros::NodeHandle& n) override;
  void starting(const ros::Time& time) override;

private:
  struct InertiaCompensation
  {
    std::array<double, 3> gain{{0.0, 0.0, 0.0}};
    std::array<bool, 3> project_translation{{false, false, false}};

    bool any() const { return gain[0] != 0.0 || gain[1] != 0.0 || gain[2] != 0.0; }
  };

  /** What the base feedforward models. `base_feedforward_mode` selects it.
   *
   * Legacy is the translation-only law, unchanged and still the default: it
   * is what every archived result was measured with, so it has to stay
   * reachable and bit-identical for the stage 1 comparison to mean anything.
   * SixDof adds the rotational terms - see computeRotationTorque(). Off leaves
   * the torque at zero while keeping the diagnostics publishing, which is the
   * control condition for a paired experiment.
   */
  enum class BaseFeedforwardMode { Off, Legacy, SixDof };

  /** What opens the gate on the rotational and tilt increments.
   *
   * Measured is what this first shipped with: the gate opens on the
   * pose-derived angular rate passing base_angular_velocity_deadband, or on
   * a commanded angular acceleration passing its own deadband.
   *
   * Commanded keys the gate on the commanded angular acceleration alone.
   * The measured rate still drives the dynamics; it no longer decides
   * whether they run. See the gate in writeVelocityCommands() for the
   * measurement that makes Measured unable to do this job.
   */
  enum class RotationGate { Measured, Commanded };

  bool loadInertiaWeights(ros::NodeHandle& n);
  InertiaCompensation inertiaCompensation(const KDL::Vector& acceleration) const;
  void baseAccelerationCallback(const geometry_msgs::Vector3StampedConstPtr& msg);
  void staticInertiaMappingCallback(const std_msgs::BoolConstPtr& msg);
  void inertiaExperimentCallback(const sim_cartesian_velocity_control::InertiaExperimentSettingConstPtr& msg);
  bool computeInertialTorque(const KDL::Vector& base_acceleration,
                            const InertiaCompensation& compensation,
                            sim_cartesian_velocity_control::InertiaExperimentState* experiment);
  bool setupSixDof(ros::NodeHandle& n);
  void baseMotionCallback(const sim_bringup::BaseMotionStateConstPtr& msg);
  void baseAngularAccelerationCallback(const geometry_msgs::Vector3StampedConstPtr& msg);
  /** The six-axis torque, as three pieces kept apart. See the .cpp. */
  bool computeRotationTorque(bool moving, const KDL::Vector& angular_velocity,
                           const KDL::Vector& angular_acceleration,
                           const KDL::Vector& gravity_delta);

  /**
   * Write velocity commands through a position interface
   */
  void writeVelocityCommands(const ros::Time& time, const ros::Duration& period) override;

  struct BaseAcceleration
  {
    ros::Time stamp;
    KDL::Vector linear = KDL::Vector::Zero();
  };
  realtime_tools::RealtimeBuffer<BaseAcceleration> base_acceleration_;

  /** The base's rotational state, for SixDof. Linear motion keeps coming from
   * base_acceleration_, so the two modes share that input exactly.
   *
   * Each input has its own publisher and realtime buffer. Both use world
   * coordinates and are rotated into root_name when sampled by the controller.
   */
  struct BaseRotation
  {
    ros::Time pose_stamp;
    KDL::Rotation world_to_base = KDL::Rotation::Identity();
    KDL::Vector angular_velocity = KDL::Vector::Zero();      // world
  };
  realtime_tools::RealtimeBuffer<BaseRotation> base_rotation_;
  realtime_tools::RealtimeBuffer<BaseAcceleration> base_angular_acceleration_;
  realtime_tools::RealtimeBuffer<bool> static_mapping_requested_{false};
  realtime_tools::RealtimeBuffer<sim_cartesian_velocity_control::InertiaExperimentSetting> experiment_requested_;
  sim_cartesian_velocity_control::InertiaExperimentSetting experiment_setting_;
  bool inertia_mapping_experiment_ = false;
  bool static_inertia_mapping_ = false;
  ros::Time started_at_;
  std::string root_name_;
  bool inertia_feedforward_enabled_ = false;
  // One weight and one translation-projection flag per base_link axis.
  std::array<double, 3> inertia_feedforward_gain_{{1.0, 1.0, 1.0}};
  std::array<bool, 3> inertia_project_translation_{{false, false, false}};
  double inertia_alignment_threshold_ = 0.64;

  /** A learned correction on the model torque, in joint space.
   *
   * inertia_feedforward_gain_ is one scalar per base axis, so it can only
   * lengthen or flip the torque computeInertialTorque() already produced; it
   * cannot rotate it, and a cross-axis or phase error is exactly what it
   * cannot express. These two matrices can: each is joints x 3, mapping the
   * base acceleration and its rate of change to a joint torque that is added
   * to the model's own, upstream of the 25 mrad bound and the servo
   * inversion, so the correction is held to the same actuator limit.
   *
   * Both default to zero, which reproduces the model alone exactly. They are
   * fitted off-line against the tool error the model leaves behind, on
   * training phase seeds only - see docs/experiments/forward_model_y. The rate
   * term is what carries phase, and it is filtered at the carriage's own
   * 20.61 Hz: a correction asked for above the carriage's natural frequency
   * cannot be answering carriage motion.
   */
  Eigen::MatrixXd inertia_correction_acceleration_;
  Eigen::MatrixXd inertia_correction_rate_;
  bool inertia_correction_enabled_ = false;
  double inertia_correction_low_pass_hz_ = 20.61;
  KDL::JntArray correction_torque_;
  KDL::Vector base_acceleration_rate_ = KDL::Vector::Zero();
  KDL::Vector last_base_acceleration_ = KDL::Vector::Zero();
  ros::Time last_base_acceleration_stamp_;
  std::vector<double> joint_proportional_gain_;
  std::vector<double> joint_damping_;
  KDL::JntArray inertial_offset_;
  KDL::JntArray reference_acceleration_;
  KDL::JntArray projected_offset_;
  KDL::JntArray translation_torque_;
  KDL::JntArray legacy_torque_;       // weighted before adding the rotational increment
  KDL::JntArray axis_torque_;        // one base axis' share, weighted at the end
  KDL::JntArray bias_torque_;        // the Jacobian derivative's share, no axis
  KDL::JntArray model_torque_;       // the axes' sum before their weights
  KDL::JntArray inertial_torque_;    // the axes' sum after their weights
  KDL::JntSpaceInertiaMatrix arm_inertia_;
  std::unique_ptr<KDL::ChainJntToJacDotSolver> jacobian_dot_;
  std::unique_ptr<KDL::ChainJntToJacSolver> inertia_jacobian_solver_;
  KDL::Jacobian inertia_jacobian_;
  std::array<std::unique_ptr<KDL::ChainDynParam>, 3> unit_acceleration_models_;
  // SixDof only. The RNE solver carries zero gravity: gravity reaches the
  // torque through the unit models above, so that it can be rotated with the
  // base instead of being fixed at construction.
  BaseFeedforwardMode base_feedforward_mode_ = BaseFeedforwardMode::Legacy;
  std::array<double, 3> inertia_rotation_gain_{{1.0, 1.0, 1.0}};
  KDL::Vector nominal_gravity_{0.0, 0.0, -9.81};
  KDL::Vector pivot_to_base_ = KDL::Vector::Zero();
  double max_base_rotation_age_ = 0.10;
  double base_angular_velocity_deadband_ = 0.025;
  double base_angular_acceleration_deadband_ = 1e-5;
  // Measured keeps the original behaviour, so off and legacy runs and every
  // archived six_dof result stay reachable bit-identical.
  RotationGate rotation_gate_ = RotationGate::Measured;
  double rotation_gate_hold_ = 0.25;          // s, Commanded only
  ros::Time rotation_commanded_until_;        // latch, Commanded only
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> link_pose_solver_;
  std::unique_ptr<KDL::ChainJntToJacSolver> link_jacobian_solver_;
  std::unique_ptr<KDL::ChainIdSolver_RNE> inverse_dynamics_;
  KDL::Jacobian link_jacobian_;
  KDL::Jacobian tip_jacobian_;
  KDL::Wrenches link_wrenches_;
  KDL::Wrenches no_wrenches_;
  KDL::JntArray field_torque_;       // the per-link inertial field's share
  KDL::JntArray field_reference_;    // the same call with no external wrench
  KDL::JntArray tool_torque_;        // holding the tool still
  KDL::JntArray tilt_torque_;        // gravity rotating in root_name
  KDL::JntArray zero_rates_;
  ros::Subscriber base_motion_subscriber_;
  ros::Subscriber base_angular_acceleration_subscriber_;
  std::unique_ptr<realtime_tools::RealtimePublisher<
      sim_cartesian_velocity_control::InertialFeedforwardState>> inertia_state_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<
      sim_cartesian_velocity_control::InertiaExperimentState>> experiment_state_pub_;
  ros::Time last_inertia_state_time_;
  std::vector<std::uint32_t> torque_clip_count_;
  ros::Subscriber base_acceleration_subscriber_;
  ros::Subscriber static_mapping_subscriber_;
  ros::Subscriber experiment_subscriber_;
};

} // namespace controller_interface


#endif
