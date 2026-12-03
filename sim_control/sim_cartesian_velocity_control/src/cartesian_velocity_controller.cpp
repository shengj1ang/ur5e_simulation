#include <pluginlib/class_list_macros.h>
#include "sim_cartesian_velocity_control/kinematic_chain_controller_base.h"
#include "sim_cartesian_velocity_control/cartesian_velocity_controller.h"
#include "sim_cartesian_velocity_control/distal_inertia.h"
#include "kdl_conversions/kdl_msg.h"
#include <urdf/model.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace controller_interface
{
/** \brief Initialize the kinematic chain for kinematics-based computation.
 *
 * The inverse velocity kinematics is solved by damped least squares
 * (ChainIkSolverVel_wdls), not by the undamped pseudo-inverse this used to
 * use (ChainIkSolverVel_pinv_givens). Undamped, a command given near a
 * singularity is inverted through a vanishing singular value and comes back as
 * an arbitrarily large joint velocity.
 *
 * That is not a corner case here: the arm always comes up fully extended, which
 * is the elbow singularity, and nothing in the bringup can place it anywhere
 * else - the spawner's -J arguments and /gazebo/set_model_configuration are
 * both overwritten by the hardware interface (see the README's known issues).
 * Measured on this chain at that pose, for a 0.02 m/s command along x, the
 * Jacobian's singular values are
 *   2.105  1.565  0.644  0.532  0.0725  0.0000
 * and the undamped solver returns a joint velocity of norm 1.84 rad/s - a gain
 * of 92 per second from task space to joint space. In Gazebo that lands on a
 * position interface as roughly a 12 mm jump per cycle, whose reaction flung
 * the unactuated gantry (y_joint 1.82 m and r_joint 15.6 rad over a five second
 * command, with ee_state reporting speeds up to 105 m/s) and dragged the end
 * effector 0.76 m in the direction opposite to the one commanded.
 *
 * KDL's wdls damps the smallest singular values, and its 'eps' constructor
 * argument - ik_sigma_min here - is the singular value at which it starts.
 * KDL's own default of 1e-5 is far below anything this chain reaches in
 * practice, so damping would never engage; the value has to be chosen for the
 * robot. Measured, same command, norm of the returned joint velocity, and the
 * twist it actually achieves:
 *
 *   pose                     sigma_min   undamped   sigma_min=0.05   achieved
 *   fully extended (spawn)     0.0000     1.84        0.27           0.0200 (exact)
 *   near-singular elbow 0.05   0.0083     0.068       0.035          0.0200 (exact)
 *   near-singular elbow 0.20   0.0329     0.067       0.035          0.0198
 *   srdf 'init' pose           0.2140     0.0666      0.0666         0.0200 (exact)
 *
 * So 0.05 sits above everything the singular poses produce and below the
 * smallest singular value of a well conditioned pose: it removes the
 * seven-fold blow-up at the spawn pose without changing the solution at a
 * working pose at all. Raising it to 0.3 starts costing tracking everywhere
 * (0.0200 -> 0.0180 at the 'init' pose), which is why it is not higher.
 *
 * ik_lambda is the damping applied once below that threshold. It only has a
 * visible effect when the threshold is set high enough to be active at a well
 * conditioned pose, so with the default ik_sigma_min it mostly does not
 * matter; it is a parameter so that the trade-off can be made from a launch
 * file rather than from this source file.
 *
 * max_joint_velocity is a separate, unconditional backstop: whatever the
 * solver returns is scaled down uniformly if its norm exceeds it. It is the
 * arm's own limit from the robot description, 3.14 rad/s, because a backstop
 * set below the hardware's limit stops being a backstop and becomes the
 * controller's bandwidth.
 *
 * It was 1.0, and that was measured doing two different things. At a
 * singularity it does nothing: from the spawn pose the solver asks for 0.35
 * rad/s at its worst, a third of even that cap, and a command five times
 * harsher (0.10 m/s) still only gets 6 % through, because the damping
 * saturates the solution first - identically at 1.0 and at 3.14, with the free
 * gantry moving 0.02 mm either way. Tracking a base disturbance it was the
 * binding constraint: holding the end effector still against a moving base
 * costs about 4 rad/s of joint velocity per m/s at the 'init' pose, so at 3 Hz
 * the correction asked for 1.46 rad/s, was scaled by 0.69, and the clipping
 * cost 14.6 points of disturbance rejection (55.0 % to 69.6 %) and ten times
 * the residual's waveform distortion. At 5 Hz it asked for 2.71 rad/s and the
 * clipping cost 33.5 points.
 *
 * Verified in Gazebo, same 0.02 m/s command along x. From the spawn pose the
 * end effector now tracks at 0.0200 m/s while the gantry joints stay under
 * 1 mm and 0.001 rad, until the arm runs out of reach and the solution
 * degrades smoothly. From the SRDF 'init' pose, reached by driving the arm
 * there with arm_joint_controller first, damped and undamped are the same to
 * the measurement: both 0.0200 m/s with dy and dz of 0.0000 m.
 */
template<typename T>
bool CartesianVelocityControllerBase<T>::init(T *robot, ros::NodeHandle &n) 
{
  // KDL
  if (!KinematicChainControllerBase<T>::init(robot, n))
    return false;

  n.param("ik_sigma_min", ik_sigma_min_, 0.05);
  n.param("ik_lambda", ik_lambda_, 0.2);
  n.param("max_joint_velocity", max_joint_velocity_, 3.14);
  n.param("max_command_lead", max_command_lead_, 0.1);
  n.param("ff_gravity", ff_gravity_, 1.0);
  n.param("ff_coriolis", ff_coriolis_, 1.0);

  // 'eps' of the wdls solver is the singular value threshold, ik_sigma_min.
  KDL::ChainIkSolverVel_wdls *wdls =
      new KDL::ChainIkSolverVel_wdls(this->kdl_chain_, ik_sigma_min_);
  wdls->setLambda(ik_lambda_);
  ik_vel_solver_.reset(wdls);
  ROS_INFO("Cartesian velocity controller: damped IK, sigma_min %.4f, lambda "
           "%.4f, joint velocity capped at %.3f rad/s, command lead limited to "
           "%.3f rad",
           ik_sigma_min_, ik_lambda_, max_joint_velocity_, max_command_lead_);
  fk_vel_solver_.reset(new KDL::ChainFkSolverVel_recursive(this->kdl_chain_));
  fk_pos_solver_.reset(new KDL::ChainFkSolverPos_recursive(this->kdl_chain_));

  // get publishing period
  if (!n.getParam("publish_rate", publish_rate_))
  {
      ROS_ERROR("Parameter 'publish_rate' not set");
      return false;
  }
  realtime_pub_.reset(new realtime_tools::RealtimePublisher<nav_msgs::Odometry>(n, "ee_state", 4));

  setupFeedforward(n);

  // Topics
  sub_command_ = n.subscribe("command_cart_vel", 5, &CartesianVelocityControllerBase<T>::command_cart_vel,
                             this,ros::TransportHints().reliable().tcpNoDelay());

  // Variable init (joint_msr_ is sized by the base class)
  q_dt_cmd_.resize(this->kdl_chain_.getNrOfJoints());
  q_cmd_.resize(this->kdl_chain_.getNrOfJoints());
  x_dt_des_ = KDL::Twist::Zero();
  x_.p.Zero();
  x_.M.Identity();
  x_dot_.p.Zero();
  x_dot_.M.Identity();

  return true;
}

/** \brief Build the dynamics model and find the joint stiffness it needs
 *
 * See computeFeedforwardOffset() for what this is for. The stiffness is the
 * only part that is not in the robot description: it is a property of whatever
 * closes the joint loop. Under Gazebo that is gazebo_ros_control, so the
 * default is to read its own gains - the same numbers the plant is using, which
 * is exactly what makes the compensation match. Set joint_stiffness explicitly
 * for anything else.
 *
 * With no stiffness found, the feedforward switches itself off rather than
 * guessing. That is the right answer for the kinematic plant: with no
 * /gazebo_ros_control/pid_gains the joint goes exactly where it is told and
 * there is no deflection to compensate.
 */
template<typename T>
void CartesianVelocityControllerBase<T>::setupFeedforward(ros::NodeHandle &n)
{
  const unsigned int n_joints = this->kdl_chain_.getNrOfJoints();
  gravity_torque_.resize(n_joints);
  coriolis_torque_.resize(n_joints);
  dq_ff_.resize(n_joints);
  KDL::SetToZero(dq_ff_);
  ff_enabled_ = false;
  dyn_chain_ = this->kdl_chain_;

  std::string tip_name;
  this->nh_.getParam(this->nh_.getNamespace() + "/tip_name", tip_name);

  std::string robot_description, xml;
  urdf::Model model;
  if (ros::param::search(this->nh_.getNamespace(), "robot_description", robot_description) &&
      this->nh_.getParam(robot_description, xml) && model.initString(xml))
  {
    double payload_mass = 0.0;
    KDL::Vector payload_com;
    dyn_chain_ = chainWithTipPayload(this->kdl_chain_, model, tip_name,
                                     &payload_mass, &payload_com);
    if (payload_mass > 0.0)
      ROS_INFO("Cartesian velocity controller: %.4f kg attached beyond %s is in "
               "the feedforward model, centre of mass (%.4f %.4f %.4f)",
               payload_mass, tip_name.c_str(),
               payload_com.x(), payload_com.y(), payload_com.z());
  }
  else
  {
    ROS_WARN("Cartesian velocity controller: could not re-read the robot "
             "description, the feedforward model will not include anything "
             "attached beyond %s", tip_name.c_str());
  }

  // Gravity in the root frame. See the dynamics controller for why -z is right
  // on this model.
  std::vector<double> gravity_param;
  KDL::Vector gravity(0.0, 0.0, -9.81);
  if (n.getParam("gravity", gravity_param) && gravity_param.size() == 3)
    gravity = KDL::Vector(gravity_param[0], gravity_param[1], gravity_param[2]);
  dyn_param_.reset(new KDL::ChainDynParam(dyn_chain_, gravity));

  // Joint stiffness: explicit, else gazebo_ros_control's own p gains.
  joint_stiffness_.assign(n_joints, 0.0);
  std::vector<double> explicit_stiffness;
  if (n.getParam("joint_stiffness", explicit_stiffness))
  {
    if (explicit_stiffness.size() != n_joints)
    {
      ROS_ERROR("joint_stiffness has %lu entries, the chain has %u joints; "
                "the model feedforward stays off",
                explicit_stiffness.size(), n_joints);
      return;
    }
    joint_stiffness_ = explicit_stiffness;
  }
  else
  {
    for (std::size_t i = 0; i < this->joint_handles_.size(); i++)
    {
      const std::string key = "/gazebo_ros_control/pid_gains/" +
                              this->joint_handles_[i].getName() + "/p";
      double p = 0.0;
      if (ros::param::get(key, p))
        joint_stiffness_[i] = p;
    }
  }

  std::size_t have = 0;
  for (std::size_t i = 0; i < joint_stiffness_.size(); i++)
    if (joint_stiffness_[i] > 0.0) have++;

  if (have == 0)
  {
    ROS_INFO("Cartesian velocity controller: no joint stiffness found, so no "
             "model feedforward. That is correct when the joints are positioned "
             "kinematically - there is no deflection to compensate.");
    return;
  }
  if (have != n_joints)
    ROS_WARN("Cartesian velocity controller: a joint stiffness is missing for "
             "%u of %u joints; those joints get no feedforward",
             n_joints - (unsigned int)have, n_joints);

  ff_enabled_ = (ff_gravity_ != 0.0) || (ff_coriolis_ != 0.0);
  ROS_INFO("Cartesian velocity controller: model position feedforward %s "
           "(gravity weight %.3f, coriolis weight %.3f)",
           ff_enabled_ ? "on" : "off (both weights are zero)",
           ff_gravity_, ff_coriolis_);
}

/** \brief Work out how far ahead of the reference the position command has to
 * sit for the joint servos to land on it
 *
 * The joint loop is a spring: gazebo_ros_control's per-joint PID produces a
 * torque p*(q_cmd - q), so whatever torque the joint has to hold shows up as a
 * position error of that torque over p. With no integral gain - and there is
 * none, deliberately, see gazebo_joint_pid_gains.yaml - that error does not go
 * away. Measured at the SRDF 'init' pose, the arm sits 29 mm below where it was
 * told to be.
 *
 * The dynamics say what that torque is: M qddot + C qdot + G. So adding
 * (G + C qdot)/p to the position command cancels the part of the deflection
 * that gravity and the arm's own motion cause, and the joint lands on the
 * reference instead of below it. The simulation controller handles inertia
 * separately when a stamped base acceleration is available.
 *
 * The sign and the size were checked against measurements taken before this
 * existed. At the SRDF 'init' pose the model gives G of -18.848 Nm at
 * shoulder_lift and -18.815 Nm at elbow; with p of 2925 and 940 that predicts
 * deflections of -6.4 mrad and -20.0 mrad, and the arm was measured sitting
 * 6.5 mrad and 20.0 mrad past its command at those two joints.
 *
 * This is a position offset, so it only means anything on a position
 * interface. It is applied in CartesianVelocityControllerSim and ignored by the
 * velocity-interface instantiation, where the joint loop is not ours to
 * compensate.
 *
 * Note what it does not do: it carries no information about an external force,
 * so it does not stiffen the arm against being pushed. It cancels the
 * deflection from loads the model knows about, which is gravity above all.
 */
template<typename T>
void CartesianVelocityControllerBase<T>::computeFeedforwardOffset()
{
  if (!ff_enabled_)
    return;

  dyn_param_->JntToGravity(this->joint_msr_.q, gravity_torque_);
  dyn_param_->JntToCoriolis(this->joint_msr_.q, this->joint_msr_.qdot,
                            coriolis_torque_);

  for (std::size_t i = 0; i < this->joint_handles_.size(); i++)
  {
    if (joint_stiffness_[i] <= 0.0)
    {
      dq_ff_(i) = 0.0;
      continue;
    }
    const double torque = ff_gravity_ * gravity_torque_(i) +
                          ff_coriolis_ * coriolis_torque_(i);
    dq_ff_(i) = torque / joint_stiffness_[i];
  }
}

/** \brief This is called from within the realtime thread just before the
 * first call to \ref update
 *
 * \param time The current time
 */
template<typename T>
void CartesianVelocityControllerBase<T>::starting(const ros::Time& time)
{
  for(std::size_t i=0; i < this->joint_handles_.size(); i++)
  {
    q_dt_cmd_(i) = 0.0;
    // Start the commanded position at the current one, so that switching this
    // controller in does not move the arm.
    q_cmd_(i) = this->joint_handles_[i].getPosition();
  }
  // The joints may have moved since this controller last ran, so do not
  // differentiate across the gap.
  this->resetJointStateEstimate();
  x_dt_des_ = KDL::Twist::Zero();
  last_publish_time_ = time;
}

/*!
 * \brief Issues commands to the joint. Should be called at regular intervals
 */
template<typename T>
void CartesianVelocityControllerBase<T>::update(const ros::Time& time, const ros::Duration& period) 
{
  // Get joint positions, and the velocity differentiated from them. The
  // velocity the hardware interface reports is not usable under Gazebo - see
  // readJointStates() in kinematic_chain_controller_base.h.
  this->readJointStates(period);

  // Compute inverse kinematics velocity solver. A positive return value is
  // E_CONVERGE_PINV_SINGULAR: the solution is usable but damped, i.e. the arm
  // is at or near a singularity. That used to happen silently.
  int ik_ret = ik_vel_solver_->CartToJnt(this->joint_msr_.q, x_dt_des_, q_dt_cmd_);
  if (ik_ret < 0)
  {
    ROS_WARN_THROTTLE(5.0, "Cartesian velocity controller: IK solver failed "
                           "(%d), commanding zero joint velocity", ik_ret);
    KDL::SetToZero(q_dt_cmd_);
  }
  else if (ik_ret > 0)
  {
    ROS_WARN_THROTTLE(10.0, "Cartesian velocity controller: at or near a "
                            "singularity, the IK solution is damped and the "
                            "end effector will not follow the command exactly");
  }

  const bool velocity_limited = limitJointVelocities();
  // The acceleration reference assumes the arm can execute the tracking motion.
  reference_unconstrained_ = ik_ret == 0 && !velocity_limited;
  computeFeedforwardOffset();
  writeVelocityCommands(time, period);

  // Forward kinematics
  fk_vel_solver_->JntToCart(this->joint_msr_, x_dot_);
  fk_pos_solver_->JntToCart(this->joint_msr_.q, x_);

  // Limit rate of publishing
  if (publish_rate_ > 0.0 && last_publish_time_ + ros::Duration(1.0/publish_rate_) < time) 
  {
    // try to publish
    if (realtime_pub_->trylock()) 
    {
      // we're actually publishing, so increment time
      last_publish_time_ = last_publish_time_ + ros::Duration(1.0/publish_rate_);

      // populate message
      realtime_pub_->msg_.header.stamp = time;
      tf::poseKDLToMsg(x_, realtime_pub_->msg_.pose.pose);
      tf::twistKDLToMsg(x_dot_.GetTwist(), realtime_pub_->msg_.twist.twist);

      realtime_pub_->unlockAndPublish();
    }
  }
}

/** \brief Scale the commanded joint velocity down uniformly if its norm
 * exceeds max_joint_velocity_
 *
 * Scaling the whole vector keeps the direction of the motion, so the end
 * effector still travels along the commanded path, only slower. Zeroing or
 * clamping single joints instead would send it somewhere else entirely.
 */
template<typename T>
bool CartesianVelocityControllerBase<T>::limitJointVelocities()
{
  if (max_joint_velocity_ <= 0.0)   // disabled
    return false;

  double norm = 0.0;
  for (unsigned int i = 0; i < q_dt_cmd_.rows(); i++)
    norm += q_dt_cmd_(i) * q_dt_cmd_(i);
  norm = std::sqrt(norm);

  if (norm > max_joint_velocity_)
  {
    const double scale = max_joint_velocity_ / norm;
    for (unsigned int i = 0; i < q_dt_cmd_.rows(); i++)
      q_dt_cmd_(i) *= scale;
    // Still enforce the exact cap, but tolerate roundoff and marginal scaling
    // when deciding whether the acceleration reference is usable.
    if (scale >= 0.999)
      return false;
    ROS_WARN_THROTTLE(5.0, "Cartesian velocity controller: joint velocity "
                           "%.3f rad/s over the %.3f rad/s cap, scaled by %.3f",
                      norm, max_joint_velocity_, scale);
    return true;
  }
  return false;
}

/*!
 * \brief Subscriber's callback: copies twist commands
 */
template<typename T>
void CartesianVelocityControllerBase<T>::command_cart_vel(const geometry_msgs::TwistConstPtr &msg) 
{
    x_dt_des_.vel(0) = msg->linear.x;
    x_dt_des_.vel(1) = msg->linear.y;
    x_dt_des_.vel(2) = msg->linear.z;
    x_dt_des_.rot(0) = msg->angular.x;
    x_dt_des_.rot(1) = msg->angular.y;
    x_dt_des_.rot(2) = msg->angular.z;
}


/********************************************/
/**FUNCTIONS OF INSTANCES OF THE BASE CLASS**/
/********************************************/

/** \brief write the desired velocity command in the hardware interface input
 * for a VelocityJointInterface
 * \param period The duration of an update cycle
 */
void CartesianVelocityController::writeVelocityCommands(const ros::Time&, const ros::Duration&)
{
    for(std::size_t i=0; i < this->joint_handles_.size(); i++) 
    {
      this->joint_handles_[i].setCommand(q_dt_cmd_(i));
    }
}

bool CartesianVelocityControllerSim::init(hardware_interface::PositionJointInterface* robot,
                                         ros::NodeHandle& n)
{
  if (!CartesianVelocityControllerBase::init(robot, n))
    return false;

  bool enable_inertia;
  n.param("inertia_feedforward", enable_inertia, false);
  if (!enable_inertia)
    return true;

  if (!loadInertiaWeights(n))
    return false;

  // Which base feedforward to run. `legacy` is the default and is the
  // translation-only law unchanged, because every archived result was
  // measured with it. `off` keeps the diagnostics publishing with a zero
  // torque, which is the control condition for a paired experiment.
  std::string mode;
  n.param<std::string>("base_feedforward_mode", mode, "legacy");
  if (mode == "off")
    base_feedforward_mode_ = BaseFeedforwardMode::Off;
  else if (mode == "legacy")
    base_feedforward_mode_ = BaseFeedforwardMode::Legacy;
  else if (mode == "six_dof")
    base_feedforward_mode_ = BaseFeedforwardMode::SixDof;
  else
  {
    ROS_ERROR("base_feedforward_mode must be off, legacy or six_dof, got '%s'", mode.c_str());
    return false;
  }

  std::string topic;
  n.param<std::string>("base_acceleration_topic", topic, "/gantry/base_linear_acceleration");
  if (topic.empty())
  {
    ROS_WARN("Inertia feedforward requires a base_acceleration_topic");
    return true;
  }

  // Match the actual Gazebo servo, even when the static compensation uses
  // a separate stiffness setting. The inverse below is for PD with zero I.
  for (const auto& joint : joint_handles_)
  {
    const std::string gains = "/gazebo_ros_control/pid_gains/" + joint.getName();
    double p = 0.0, d = 0.0, i = 0.0;
    ros::param::get(gains + "/p", p);
    ros::param::get(gains + "/d", d);
    ros::param::get(gains + "/i", i);
    if (!std::isfinite(p) || p <= 0.0 || !std::isfinite(d) || d < 0.0 || i != 0.0)
    {
      ROS_WARN("Inertia feedforward requires Gazebo PD gains with zero I for %s",
               joint.getName().c_str());
      return true;
    }
    joint_proportional_gain_.push_back(p);
    joint_damping_.push_back(d);
  }

  const unsigned int joints = kdl_chain_.getNrOfJoints();
  inertial_offset_.resize(joints);
  reference_acceleration_.resize(joints);
  projected_offset_.resize(joints);
  translation_torque_.resize(joints);
  axis_torque_.resize(joints);
  bias_torque_.resize(joints);
  model_torque_.resize(joints);
  inertial_torque_.resize(joints);
  arm_inertia_.resize(joints);
  jacobian_dot_.reset(new KDL::ChainJntToJacDotSolver(kdl_chain_));
  inertia_jacobian_solver_.reset(new KDL::ChainJntToJacSolver(kdl_chain_));
  inertia_jacobian_.resize(joints);
  for (unsigned int axis = 0; axis < unit_acceleration_models_.size(); ++axis)
  {
    KDL::Vector apparent_gravity = KDL::Vector::Zero();
    apparent_gravity(axis) = -1.0;
    unit_acceleration_models_[axis].reset(new KDL::ChainDynParam(dyn_chain_, apparent_gravity));
  }

  n.getParam("root_name", root_name_);
  torque_clip_count_.assign(joints, 0);
  inertia_state_pub_.reset(new realtime_tools::RealtimePublisher<
      sim_cartesian_velocity_control::InertialFeedforwardState>(n, "inertial_feedforward_state", 4));
  auto& state = inertia_state_pub_->msg_;
  state.header.frame_id = root_name_;
  for (const auto& joint : joint_handles_)
    state.joint_names.push_back(joint.getName());
  state.inertial_offset.resize(state.joint_names.size());
  state.inertial_torque.resize(state.joint_names.size());
  state.commanded_torque.resize(state.joint_names.size());
  state.torque_clip_count.resize(state.joint_names.size());
  state.tool_torque.resize(state.joint_names.size());
  state.field_torque.resize(state.joint_names.size());
  state.tilt_torque.resize(state.joint_names.size());

  if (base_feedforward_mode_ == BaseFeedforwardMode::SixDof && !setupSixDof(n))
    return false;

  base_acceleration_subscriber_ = n.subscribe(
      topic, 1, &CartesianVelocityControllerSim::baseAccelerationCallback,
      this, ros::TransportHints().tcpNoDelay());
  n.param("inertia_mapping_experiment", inertia_mapping_experiment_, false);
  if (inertia_mapping_experiment_)
  {
    static_mapping_subscriber_ = n.subscribe(
        "use_static_inertia_mapping", 1, &CartesianVelocityControllerSim::staticInertiaMappingCallback,
        this, ros::TransportHints().tcpNoDelay());
    experiment_state_pub_.reset(new realtime_tools::RealtimePublisher<
        sim_cartesian_velocity_control::InertiaExperimentState>(n, "inertia_experiment_state", 4));
    auto& experiment = experiment_state_pub_->msg_;
    experiment.header.frame_id = root_name_;
    experiment.raw_torque.resize(joints);
    experiment.mapped_torque.resize(joints);
    experiment.requested_torque.resize(joints);
    experiment_subscriber_ = n.subscribe(
        "inertia_experiment_setting", 1, &CartesianVelocityControllerSim::inertiaExperimentCallback,
        this, ros::TransportHints().tcpNoDelay());
  }

  inertia_feedforward_enabled_ = true;
  ROS_INFO("Cartesian velocity controller: translational inertia feedforward listens on %s "
           "(weights %.3g %.3g %.3g, projected on %d%d%d)",
           topic.c_str(), inertia_feedforward_gain_[0], inertia_feedforward_gain_[1],
           inertia_feedforward_gain_[2], inertia_project_translation_[0],
           inertia_project_translation_[1], inertia_project_translation_[2]);
  return true;
}

bool CartesianVelocityControllerSim::loadInertiaWeights(ros::NodeHandle& n)
{
  const auto numeric = [](const XmlRpc::XmlRpcValue& value) {
    return value.getType() == XmlRpc::XmlRpcValue::TypeInt ||
           value.getType() == XmlRpc::XmlRpcValue::TypeDouble;
  };
  const auto number = [](XmlRpc::XmlRpcValue& value) {
    return value.getType() == XmlRpc::XmlRpcValue::TypeInt ? double(int(value)) : double(value);
  };

  // One weight per base_link translation axis, or a single number for all
  // three. The weights are identified in closed loop, one base axis at a time;
  // a zero leaves that direction to the feedback and the kinematic feedforward.
  XmlRpc::XmlRpcValue gain;
  if (n.getParam("inertia_feedforward_gain", gain))
  {
    if (numeric(gain))
      inertia_feedforward_gain_.fill(number(gain));
    else if (gain.getType() == XmlRpc::XmlRpcValue::TypeArray && gain.size() == 3 &&
             numeric(gain[0]) && numeric(gain[1]) && numeric(gain[2]))
    {
      for (int i = 0; i < 3; ++i)
        inertia_feedforward_gain_[i] = number(gain[i]);
    }
    else
    {
      ROS_ERROR("inertia_feedforward_gain takes one number per axis, or one for all three");
      return false;
    }
  }
  if (!std::all_of(inertia_feedforward_gain_.begin(), inertia_feedforward_gain_.end(),
                   [](double value) { return std::isfinite(value); }))
  {
    ROS_ERROR("inertia_feedforward_gain must be finite");
    return false;
  }

  // Where the correction is switched off, as the squared cosine between the
  // base acceleration and its largest component. It is zero by default: the
  // weights are applied per axis, so a disturbance off a single axis no longer
  // takes whichever weight belongs to its largest component, and the gate this
  // threshold drives has nothing left to protect. Raise it to fall back to the
  // single-axis domain, 0.9 for the 18.4 degrees it first shipped with.
  n.param("inertia_alignment_threshold", inertia_alignment_threshold_, 0.0);
  if (!std::isfinite(inertia_alignment_threshold_) || inertia_alignment_threshold_ < 0.0 ||
      inertia_alignment_threshold_ >= 1.0)
  {
    ROS_ERROR("inertia_alignment_threshold must be in [0, 1)");
    return false;
  }

  // The axes whose correction keeps only the along-disturbance translation,
  // or a bool for all three.
  XmlRpc::XmlRpcValue project;
  if (n.getParam("inertia_project_translation", project))
  {
    if (project.getType() == XmlRpc::XmlRpcValue::TypeBoolean)
      inertia_project_translation_.fill(bool(project));
    else if (project.getType() == XmlRpc::XmlRpcValue::TypeArray)
    {
      inertia_project_translation_.fill(false);
      for (int i = 0; i < project.size(); ++i)
      {
        const std::string axis = project[i].getType() == XmlRpc::XmlRpcValue::TypeString ?
                                 std::string(project[i]) : std::string();
        if (axis.size() != 1 || axis[0] < 'x' || axis[0] > 'z')
        {
          ROS_ERROR("inertia_project_translation takes the axis names x, y and z");
          return false;
        }
        inertia_project_translation_[axis[0] - 'x'] = true;
      }
    }
    else
    {
      ROS_ERROR("inertia_project_translation takes a list of axes, or a bool for all three");
      return false;
    }
  }
  return true;
}

CartesianVelocityControllerSim::InertiaCompensation
CartesianVelocityControllerSim::inertiaCompensation(const KDL::Vector& acceleration) const
{
  const double magnitude_sq = KDL::dot(acceleration, acceleration);
  if (magnitude_sq < 1e-12)
    return {};
  unsigned int axis = 0;
  for (unsigned int i = 1; i < 3; ++i)
    if (std::abs(acceleration(i)) > std::abs(acceleration(axis)))
      axis = i;
  const double alignment = acceleration(axis) * acceleration(axis) / magnitude_sq;
  if (alignment <= inertia_alignment_threshold_)
    return {};

  // A hard floor would step the command, so the correction fades in over a
  // tenth of the squared cosine above the threshold. At a threshold of 0.9
  // this is the gate as it was first written; at 0 it never fires, because
  // the largest component of a vector always carries at least a third of its
  // square.
  const double weight = std::min(1.0, (alignment - inertia_alignment_threshold_) / 0.1);
  InertiaCompensation compensation;
  for (unsigned int i = 0; i < compensation.gain.size(); ++i)
  {
    compensation.gain[i] = weight * inertia_feedforward_gain_[i];
    compensation.project_translation[i] = inertia_project_translation_[i];
  }
  return compensation;
}

void CartesianVelocityControllerSim::starting(const ros::Time& time)
{
  CartesianVelocityControllerBase::starting(time);
  started_at_ = time;
  if (inertia_feedforward_enabled_)
  {
    KDL::SetToZero(inertial_offset_);
    std::fill(torque_clip_count_.begin(), torque_clip_count_.end(), 0);
    last_inertia_state_time_ = time;
  }
}

void CartesianVelocityControllerSim::baseAccelerationCallback(const geometry_msgs::Vector3StampedConstPtr& msg)
{
  const auto& a = msg->vector;
  if (msg->header.frame_id != root_name_ || msg->header.stamp.isZero() ||
      !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z))
    return;

  BaseAcceleration sample;
  sample.stamp = msg->header.stamp;
  sample.linear = KDL::Vector(a.x, a.y, a.z);
  base_acceleration_.writeFromNonRT(sample);
}

void CartesianVelocityControllerSim::staticInertiaMappingCallback(const std_msgs::BoolConstPtr& msg)
{
  static_mapping_requested_.writeFromNonRT(msg->data);
}

void CartesianVelocityControllerSim::inertiaExperimentCallback(
    const sim_cartesian_velocity_control::InertiaExperimentSettingConstPtr& msg)
{
  if (msg->trial_id != 0 && std::isfinite(msg->gain))
    experiment_requested_.writeFromNonRT(*msg);
}

/** Set up SixDof: the extra solvers, weights and inputs.
 *
 * Returns false only on a configuration error. A missing input is not one -
 * the mode simply produces nothing until the topics arrive.
 */
bool CartesianVelocityControllerSim::setupSixDof(ros::NodeHandle& n)
{
  const unsigned int joints = dyn_chain_.getNrOfJoints();
  const unsigned int segments = dyn_chain_.getNrOfSegments();

  // One weight per base_link rotation axis, or one for all three. Separate
  // from inertia_feedforward_gain because that one was identified in closed
  // loop against single-axis *translation* and came out [-2, -0.75, 1]; there
  // is no equivalent calibration for rotation, so this defaults to 1 - the
  // model as derived - and a run that wants it off sets it to zero.
  XmlRpc::XmlRpcValue gain;
  if (n.getParam("inertia_rotation_gain", gain))
  {
    const auto numeric = [](const XmlRpc::XmlRpcValue& value) {
      return value.getType() == XmlRpc::XmlRpcValue::TypeInt ||
             value.getType() == XmlRpc::XmlRpcValue::TypeDouble;
    };
    const auto number = [](XmlRpc::XmlRpcValue& value) {
      return value.getType() == XmlRpc::XmlRpcValue::TypeInt ? double(int(value)) : double(value);
    };
    if (numeric(gain))
      inertia_rotation_gain_.fill(number(gain));
    else if (gain.getType() == XmlRpc::XmlRpcValue::TypeArray && gain.size() == 3 &&
             numeric(gain[0]) && numeric(gain[1]) && numeric(gain[2]))
    {
      for (int i = 0; i < 3; ++i)
        inertia_rotation_gain_[i] = number(gain[i]);
    }
    else
    {
      ROS_ERROR("inertia_rotation_gain takes one number per axis, or one for all three");
      return false;
    }
  }
  if (!std::all_of(inertia_rotation_gain_.begin(), inertia_rotation_gain_.end(),
                   [](double value) { return std::isfinite(value); }))
  {
    ROS_ERROR("inertia_rotation_gain must be finite");
    return false;
  }

  // The gravity the chain's own feedforward already applies, in root_name at
  // zero tilt. The tilt term below is the difference from it, never the whole
  // field, or gravity would be compensated twice.
  std::vector<double> gravity_param;
  if (n.getParam("gravity", gravity_param) && gravity_param.size() == 3)
    nominal_gravity_ = KDL::Vector(gravity_param[0], gravity_param[1], gravity_param[2]);
  n.param("max_base_rotation_age", max_base_rotation_age_, 0.05);

  link_pose_solver_.reset(new KDL::ChainFkSolverPos_recursive(dyn_chain_));
  link_jacobian_solver_.reset(new KDL::ChainJntToJacSolver(dyn_chain_));
  // Zero gravity on purpose: gravity reaches the torque through the unit
  // models, which can be rotated, where this solver's field would be frozen.
  inverse_dynamics_.reset(new KDL::ChainIdSolver_RNE(dyn_chain_, KDL::Vector::Zero()));
  link_jacobian_.resize(joints);
  tip_jacobian_.resize(joints);
  link_wrenches_.assign(segments, KDL::Wrench::Zero());
  no_wrenches_.assign(segments, KDL::Wrench::Zero());
  field_torque_.resize(joints);
  field_reference_.resize(joints);
  tool_torque_.resize(joints);
  tilt_torque_.resize(joints);
  zero_rates_.resize(joints);
  KDL::SetToZero(zero_rates_);

  std::string motion_topic, angular_topic;
  n.param<std::string>("base_motion_topic", motion_topic, "/gantry/base_motion_state");
  n.param<std::string>("base_angular_acceleration_topic", angular_topic,
                       "/gantry/target_angular_acceleration");
  if (!motion_topic.empty())
    base_motion_subscriber_ = n.subscribe(
        motion_topic, 1, &CartesianVelocityControllerSim::baseMotionCallback,
        this, ros::TransportHints().tcpNoDelay());
  if (!angular_topic.empty())
    base_angular_acceleration_subscriber_ = n.subscribe(
        angular_topic, 1, &CartesianVelocityControllerSim::baseAngularAccelerationCallback,
        this, ros::TransportHints().tcpNoDelay());
  ROS_INFO("Cartesian velocity controller: six-axis base feedforward, rotation weights "
           "%.3g %.3g %.3g, attitude and rate from %s, angular acceleration from %s",
           inertia_rotation_gain_[0], inertia_rotation_gain_[1], inertia_rotation_gain_[2],
           motion_topic.c_str(), angular_topic.c_str());
  return true;
}

void CartesianVelocityControllerSim::baseMotionCallback(
    const sim_bringup::BaseMotionStateConstPtr& msg)
{
  const auto& q = msg->pose.orientation;
  const auto& w = msg->twist.angular;
  if (msg->header.stamp.isZero() ||
      !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w) ||
      !std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z))
    return;
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  if (norm <= 0.0)
    return;

  BaseRotation rotation = *base_rotation_.readFromNonRT();
  rotation.pose_stamp = msg->header.stamp;
  // The message is world -> base_link, so its rotation takes base_link into
  // world; the inverse is what carries a world vector into root_name.
  rotation.world_to_base = KDL::Rotation::Quaternion(q.x, q.y, q.z, q.w).Inverse();
  rotation.angular_velocity = KDL::Vector(w.x, w.y, w.z);
  base_rotation_.writeFromNonRT(rotation);
}

void CartesianVelocityControllerSim::baseAngularAccelerationCallback(
    const geometry_msgs::Vector3StampedConstPtr& msg)
{
  const auto& a = msg->vector;
  if (msg->header.stamp.isZero() ||
      !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z))
    return;
  BaseRotation rotation = *base_rotation_.readFromNonRT();
  rotation.acceleration_stamp = msg->header.stamp;
  rotation.angular_acceleration = KDL::Vector(a.x, a.y, a.z);
  base_rotation_.writeFromNonRT(rotation);
}

/** The torque a moving, rotating base asks of the six arm joints.
 *
 * Everything here is in root_name (base_link), which is attached to the base
 * and therefore not inertial. a_O is the linear acceleration of its origin -
 * the same input Legacy uses - and omega, alpha its angular velocity and
 * acceleration. The reference point is base_link's origin, which is not the
 * gimbal pivot: the six-axis model keeps associate_joint, so the two differ
 * under tilt and a_O already accounts for it.
 *
 * Holding the tool still in world means the arm must produce, relative to the
 * base,
 *
 *   r_ddot    = -[ a_O + alpha x r + omega x (omega x r) + 2 omega x r_dot ]
 *   alpha_rel = -alpha
 *
 * which with omega = alpha = 0 is r_ddot = -a_O and alpha_rel = 0, the
 * premise computeInertialTorque() is written against. That degeneracy is a
 * test, not a remark.
 *
 * The torque is three pieces, kept apart because each double counts against
 * something different:
 *
 *  tool  M(q) q_ddot_ref, with q_ddot_ref = J#([r_ddot; alpha_rel] - Jdot
 *        q_dot). This is the existing term with a richer right-hand side.
 *
 *  field the inertial force field on the links. Each link of mass m_i whose
 *        centre of mass sits at c_i with relative velocity c_dot_i carries
 *            F_i = -m_i [ a_O + alpha x c_i + omega x (omega x c_i)
 *                         + 2 omega x c_dot_i ]
 *            M_i = -[ I_i alpha + omega x (I_i omega) ]
 *        about its own centre of mass. The a_O part is uniform and is what
 *        Legacy handles with JntToGravity; everything else depends on c_i, so
 *        no uniform-field solver can produce it and these go in as
 *        per-segment external wrenches. test_inertial_wrench.cpp pins the
 *        convention: the wrench is expressed in the segment's own frame about
 *        its origin, and RNE(f_ext) - RNE(0) is the torque needed to hold
 *        against the field, the same sense as JntToGravity for that field.
 *        The subtraction is what keeps the arm's own gravity and Coriolis out.
 *
 *  tilt  G(g_B) - G(g_B0). base_link tilts once roll and pitch exist, so
 *        gravity in root_name is no longer the constant the chain's own
 *        feedforward was built with. Gravity torque is linear in the field,
 *        so the three unit models span it without rebuilding a solver.
 *
 * Dropped: the coupling between omega and each link's own relative angular
 * velocity, which is O(omega * omega_rel). At the rates this gantry reaches,
 * omega ~ 0.07 rad/s, it is three orders below the tangential term, and
 * carrying it would need each link's angular velocity as well as its centre
 * of mass velocity. Re-check before any run an order of magnitude faster.
 */
bool CartesianVelocityControllerSim::computeSixDofTorque(
    const KDL::Vector& base_acceleration, const KDL::Vector& angular_velocity,
    const KDL::Vector& angular_acceleration, const KDL::Rotation& world_to_base,
    const InertiaCompensation& compensation)
{
  const KDL::Vector& a_O = base_acceleration;
  const KDL::Vector& omega = angular_velocity;
  const KDL::Vector& alpha = angular_acceleration;

  // --- tool: what the tip has to do, and the torque for it ----------------
  KDL::Frame tip;
  KDL::Twist jacobian_bias;
  if (link_pose_solver_->JntToCart(joint_msr_.q, tip) != 0 ||
      inertia_jacobian_solver_->JntToJac(joint_msr_.q, tip_jacobian_) != 0 ||
      jacobian_dot_->JntToJacDot(joint_msr_, jacobian_bias) != 0 ||
      dyn_param_->JntToMass(joint_msr_.q, arm_inertia_) != 0)
    return false;
  const KDL::Vector r = tip.p;
  KDL::Twist tip_twist = KDL::Twist::Zero();
  for (unsigned int i = 0; i < joint_msr_.qdot.rows(); ++i)
    tip_twist += tip_jacobian_.getColumn(i) * joint_msr_.qdot(i);

  // The base has to be *moving* for the tool and field pieces to mean
  // anything. A base that is merely tilted - and this gimbal sags tens of
  // milliradians under the arm's own weight - needs the gravity correction
  // below and nothing else.
  //
  // Gating them separately also keeps the Jacobian-derivative bias out when
  // the base is still. With a_O = omega = alpha = 0 the desired twist is zero
  // and q_ddot_ref collapses to J#(-Jdot q_dot), which is a function of the
  // arm's own velocity alone: real enough, but it is the arm moving, not the
  // base, and compensating it here would be a torque the translation law
  // never applied. Legacy gets this for free because its bias is split
  // between the axes by each one's share of |a_O|^2 and so vanishes with it;
  // this has to say so explicitly. Measured before it did: 7.5 N*m of tool
  // torque with the gantry commanded nothing at all.
  const bool moving = a_O.Norm() > 0.0 || omega.Norm() > 0.0 || alpha.Norm() > 0.0;
  KDL::SetToZero(tool_torque_);
  if (moving)
  {
    const KDL::Vector tool_acceleration = -(a_O + alpha*r + omega*(omega*r)
                                            + 2.0*(omega*tip_twist.vel));
    const KDL::Twist desired(tool_acceleration, -alpha);
    if (ik_vel_solver_->CartToJnt(joint_msr_.q, desired - jacobian_bias,
                                  reference_acceleration_) != 0)
      return false;
    tool_torque_.data.noalias() = arm_inertia_.data * reference_acceleration_.data;
  }

  // --- field: the per-link inertial wrenches ------------------------------
  KDL::SetToZero(field_torque_);
  for (unsigned int segment = 0; moving && segment < dyn_chain_.getNrOfSegments(); ++segment)
  {
    KDL::Frame pose;
    if (link_pose_solver_->JntToCart(joint_msr_.q, pose, segment + 1) != 0 ||
        link_jacobian_solver_->JntToJac(joint_msr_.q, link_jacobian_, segment + 1) != 0)
      return false;
    const KDL::RigidBodyInertia inertia = dyn_chain_.getSegment(segment).getInertia();
    const double mass = inertia.getMass();
    const KDL::Vector arm = inertia.getCOG();              // in the segment frame
    const KDL::Vector centre = pose * arm;                 // in root_name
    // The Jacobian comes back referred to the segment's origin; move it to
    // the centre of mass so the Coriolis term uses that point's velocity.
    link_jacobian_.changeRefPoint(pose.M * arm);
    KDL::Vector centre_velocity = KDL::Vector::Zero();
    for (unsigned int i = 0; i < joint_msr_.qdot.rows(); ++i)
      centre_velocity += link_jacobian_.getColumn(i).vel * joint_msr_.qdot(i);

    const KDL::Vector field = -(a_O + alpha*centre + omega*(omega*centre)
                                + 2.0*(omega*centre_velocity));
    // The rotational inertia acts about the centre of mass and has to be
    // rotated into root_name before alpha and omega, which are expressed
    // there, are applied to it.
    const KDL::RotationalInertia& local = inertia.getRotationalInertia();
    const KDL::Rotation& R = pose.M;
    const auto inertia_times = [&](const KDL::Vector& v) {
      const KDL::Vector local_v = R.Inverse() * v;
      return R * (local * local_v);
    };
    const KDL::Vector moment = -(inertia_times(alpha) + omega*inertia_times(omega));

    const KDL::Vector force_in_segment = R.Inverse() * (mass * field);
    const KDL::Vector moment_in_segment = R.Inverse() * moment;
    link_wrenches_[segment] = KDL::Wrench(force_in_segment,
                                          moment_in_segment + arm*force_in_segment);
  }
  if (moving)
  {
    if (inverse_dynamics_->CartToJnt(joint_msr_.q, joint_msr_.qdot, zero_rates_,
                                     link_wrenches_, field_torque_) != 0 ||
        inverse_dynamics_->CartToJnt(joint_msr_.q, joint_msr_.qdot, zero_rates_,
                                     no_wrenches_, field_reference_) != 0)
      return false;
    field_torque_.data -= field_reference_.data;
  }

  // --- tilt: gravity is no longer constant in root_name -------------------
  const KDL::Vector gravity_in_base = world_to_base * KDL::Vector(0.0, 0.0, -9.81);
  const KDL::Vector tilt = gravity_in_base - nominal_gravity_;
  KDL::SetToZero(tilt_torque_);
  for (unsigned int axis = 0; axis < unit_acceleration_models_.size(); ++axis)
  {
    if (tilt(axis) == 0.0)
      continue;
    if (unit_acceleration_models_[axis]->JntToGravity(joint_msr_.q, translation_torque_) != 0)
      return false;
    // The unit models carry a field of -e_axis, so G(v) = -sum v_a G_a.
    tilt_torque_.data -= tilt(axis) * translation_torque_.data;
  }

  // --- weights ------------------------------------------------------------
  // The tool term splits cleanly by base axis only in the translation-only
  // case, which is the one the translation weights were identified in. With
  // rotation present the pieces are not separable per axis, so the
  // translation weights apply to the part driven by a_O and the rotation
  // weights to the part driven by omega and alpha, each taken as the whole
  // piece it dominates. A single weight on everything is what
  // inertia_rotation_gain = inertia_feedforward_gain reproduces.
  const double translation_weight = (compensation.gain[0] + compensation.gain[1]
                                     + compensation.gain[2]) / 3.0;
  const double rotation_weight = (inertia_rotation_gain_[0] + inertia_rotation_gain_[1]
                                  + inertia_rotation_gain_[2]) / 3.0;
  model_torque_.data = tool_torque_.data + field_torque_.data + tilt_torque_.data;
  const bool rotating = alpha.Norm() > 0.0 || omega.Norm() > 0.0 || tilt.Norm() > 0.0;
  const double weight = rotating ? rotation_weight : translation_weight;
  inertial_torque_.data = weight * model_torque_.data;
  return inertial_torque_.data.allFinite() && model_torque_.data.allFinite();
}

bool CartesianVelocityControllerSim::computeInertialTorque(const KDL::Vector& base_acceleration,
    const InertiaCompensation& compensation,
    sim_cartesian_velocity_control::InertiaExperimentState* experiment)
{
  // For a world-fixed tip and a translating root, J*qdd + Jdot*qdot = -a_base.
  // The torque that follows is affine in a_base: with the damped inverse fixed
  // at this configuration, J# is linear, so each base axis contributes a term
  // proportional to its own component and the Jacobian derivative contributes
  // one that does not depend on the acceleration at all. Build the axis terms
  // apart and weight them apart, so a disturbance off a single axis is not
  // corrected with whichever weight happens to belong to its largest
  // component. The term with no axis of its own takes each axis' share of the
  // acceleration's square, which leaves a single-axis disturbance identical to
  // weighting the whole torque at once.
  const double magnitude_sq = KDL::dot(base_acceleration, base_acceleration);
  if (magnitude_sq <= 0.0)
    return false;
  KDL::Twist jacobian_bias;
  if (jacobian_dot_->JntToJacDot(joint_msr_, jacobian_bias) != 0 ||
      ik_vel_solver_->CartToJnt(joint_msr_.q, -jacobian_bias, reference_acceleration_) != 0 ||
      dyn_param_->JntToMass(joint_msr_.q, arm_inertia_) != 0)
    return false;
  bias_torque_.data.noalias() = arm_inertia_.data * reference_acceleration_.data;

  const bool projects = compensation.project_translation[0] ||
                        compensation.project_translation[1] ||
                        compensation.project_translation[2];
  const bool jacobian_ready = (projects || experiment) &&
      inertia_jacobian_solver_->JntToJac(joint_msr_.q, inertia_jacobian_) == 0;
  if (projects && !jacobian_ready)
    return false;

  KDL::SetToZero(inertial_torque_);
  KDL::SetToZero(model_torque_);
  if (experiment)
    std::fill(experiment->raw_torque.begin(), experiment->raw_torque.end(), 0.0);

  for (unsigned int axis = 0; axis < unit_acceleration_models_.size(); ++axis)
  {
    const double component = base_acceleration(axis);
    if (component == 0.0)
      continue;
    KDL::Vector unit = KDL::Vector::Zero();
    unit(axis) = 1.0;
    // The same uniform load as -a_base acts on every link, and KDL's gravity
    // torques are linear in it, so this is the torque per unit of acceleration
    // along this axis.
    if (ik_vel_solver_->CartToJnt(joint_msr_.q, KDL::Twist(-unit, KDL::Vector::Zero()),
                                  reference_acceleration_) != 0 ||
        unit_acceleration_models_[axis]->JntToGravity(joint_msr_.q, translation_torque_) != 0)
      return false;
    axis_torque_.data.noalias() = arm_inertia_.data * reference_acceleration_.data;
    axis_torque_.data += translation_torque_.data;
    axis_torque_.data *= component;
    axis_torque_.data += (component*component/magnitude_sq) * bias_torque_.data;
    if (experiment)
      for (unsigned int i = 0; i < axis_torque_.rows(); ++i)
        experiment->raw_torque[i] += axis_torque_(i);

    if (compensation.project_translation[axis])
    {
      // Project the servo's equivalent position offset along this axis.
      // Keep the nominal orientation and cross-axis position out of this
      // feedforward.
      KDL::Vector displacement = KDL::Vector::Zero();
      for (std::size_t i = 0; i < joint_proportional_gain_.size(); ++i)
        displacement += inertia_jacobian_.getColumn(i).vel * (axis_torque_(i) / joint_proportional_gain_[i]);
      const KDL::Twist projected(unit * KDL::dot(unit, displacement), KDL::Vector::Zero());
      if (ik_vel_solver_->CartToJnt(joint_msr_.q, projected, projected_offset_) != 0)
        return false;
      for (std::size_t i = 0; i < joint_proportional_gain_.size(); ++i)
        axis_torque_(i) = joint_proportional_gain_[i] * projected_offset_(i);
    }
    model_torque_.data += axis_torque_.data;
    inertial_torque_.data += compensation.gain[axis] * axis_torque_.data;
  }

  if (experiment && jacobian_ready)
  {
    // Report both equivalent offsets along the disturbance itself, whatever
    // the axes did separately.
    const KDL::Vector direction = base_acceleration / std::sqrt(magnitude_sq);
    experiment->raw_axis_offset = experiment->mapped_axis_offset = 0.0;
    for (std::size_t i = 0; i < joint_proportional_gain_.size(); ++i)
    {
      const double along = KDL::dot(direction, inertia_jacobian_.getColumn(i).vel);
      experiment->raw_axis_offset += along * experiment->raw_torque[i] / joint_proportional_gain_[i];
      experiment->mapped_axis_offset += along * model_torque_(i) / joint_proportional_gain_[i];
    }
  }
  return inertial_torque_.data.allFinite() && model_torque_.data.allFinite();
}

/** \brief write the desired velocity command in the hardware interface input
 * for a PosititionJointInterface
 * \param period The duration of an update cycle
 *
 * Gazebo offers no VelocityJointInterface, so a velocity command has to be
 * turned into a position command. The command is the integral of the commanded
 * joint velocity, held as controller state.
 *
 * It used to be joint_msr_.q(i) + q_dt_cmd_(i)*period, i.e. the measured
 * position plus one step. That looks equivalent and is not: it rebuilds the
 * setpoint from the measurement every cycle, so any position error the plant
 * has accumulated - gravity, above all, since nothing in this path compensates
 * it - is adopted as the new setpoint instead of being corrected. The
 * controller then had no position feedback at all, and a zero velocity command
 * meant "keep falling at whatever rate you are falling", not "hold still".
 *
 * Measured in Gazebo with this controller running and a zero command: the arm
 * sagged continuously, shoulder_lift at 0.0195 rad/s, which the end effector
 * felt as a drift of about (-0.017, 0, -0.020) m/s - the same order as the
 * 0.02 m/s commands the Cartesian controllers send, so commanded motion was
 * buried in it. With the controller stopped (the hardware interface then holds
 * the last written position command, a fixed setpoint) every arm joint held to
 * 0.0000 rad over 4.7 s, which is what isolated the cause to this line.
 *
 * Integrating the command keeps the setpoint independent of the measurement, so
 * zero command means hold.
 *
 * Nothing then stops the two from drifting apart, which is what
 * max_command_lead is for. A joint that cannot follow - blocked, saturated
 * against its effort limit, or simply lagging - leaves the integral climbing
 * while the joint stands still, and when the obstruction clears the joint jumps
 * to wherever the integral has got to. Clamping q_cmd_ to within
 * max_command_lead of the measurement is the position-loop equivalent of
 * anti-windup: the command waits for the joint instead of running away from it.
 *
 * This mattered less when gazebo_ros_control had no pid_gains for these joints,
 * because then Gazebo satisfied the position command kinematically and the two
 * could not diverge; with the gains in
 * sim_bringup/config/gazebo_joint_pid_gains.yaml the joint is a real servo with
 * a torque limit, and it can fall behind.
 */
void CartesianVelocityControllerSim::writeVelocityCommands(const ros::Time& time, const ros::Duration& period)
{
  const double dt = period.toSec();
  const auto* input = inertia_feedforward_enabled_ ? base_acceleration_.readFromRT() : nullptr;
  const bool fresh_input = input && !input->stamp.isZero() && input->stamp >= started_at_ &&
                           input->stamp <= time && (time - input->stamp).toSec() <= 0.05;
  // Switch between trials, after the last sample has expired and the offset
  // has decayed. Switching during a disturbance would kick the servo's D term.
  if (inertia_mapping_experiment_ && !fresh_input && inertial_offset_.data.cwiseAbs().maxCoeff() < 1e-5)
  {
    static_inertia_mapping_ = *static_mapping_requested_.readFromRT();
    experiment_setting_ = *experiment_requested_.readFromRT();
  }

  const bool experimental = experiment_setting_.trial_id != 0;
  InertiaCompensation compensation;
  if (fresh_input && experimental)
  {
    // One weight on every axis is the whole torque at that weight, which is
    // what this override meant before the axes were weighted apart.
    compensation.gain.fill(experiment_setting_.gain);
    compensation.project_translation.fill(experiment_setting_.project_translation != 0);
  }
  else if (fresh_input)
    compensation = inertiaCompensation(input->linear);

  const bool publish_diagnostics = inertia_state_pub_ && publish_rate_ > 0.0 &&
                                  (time - last_inertia_state_time_).toSec() >= 1.0 / publish_rate_;
  sim_cartesian_velocity_control::InertiaExperimentState* experiment = nullptr;
  if (experimental && publish_diagnostics && experiment_state_pub_->trylock())
  {
    experiment = &experiment_state_pub_->msg_;
    experiment->header.stamp = time;
    experiment->setting = experiment_setting_;
    experiment->sigma_min = ik_vel_solver_->getSigmaMin();
    experiment->raw_axis_offset = experiment->mapped_axis_offset = 0.0;
  }

  // Which law runs. Off produces no torque but keeps publishing, so a paired
  // experiment has a control condition. SixDof needs its rotational inputs
  // fresh as well; without them it falls back to Legacy rather than dropping
  // the compensation, since the linear term is the dominant one and is still
  // valid on its own.
  bool six_dof_ready = false;
  bool six_dof_excited = false;
  KDL::Vector base_linear = KDL::Vector::Zero();
  KDL::Vector base_omega = KDL::Vector::Zero();
  KDL::Vector base_alpha = KDL::Vector::Zero();
  KDL::Rotation world_to_base = KDL::Rotation::Identity();
  if (base_feedforward_mode_ == BaseFeedforwardMode::SixDof)
  {
    const auto* rotation = base_rotation_.readFromRT();
    const auto age = [&](const ros::Time& stamp) {
      return !stamp.isZero() && stamp <= time && (time - stamp).toSec() <= max_base_rotation_age_;
    };
    // The attitude is what this mode cannot do without: it is the only way to
    // know where gravity points in root_name. The angular acceleration and
    // the linear acceleration are each taken as zero when absent, because
    // "the gantry is not rotating" and "the gantry is not translating" are
    // legitimate states with their own correct answers - a pure rotation
    // publishes no linear acceleration and a pure translation publishes no
    // angular one, and gating on either would make the mode produce nothing
    // for exactly the cases it exists for.
    if (rotation && age(rotation->pose_stamp))
    {
      world_to_base = rotation->world_to_base;
      base_omega = world_to_base * rotation->angular_velocity;
      if (age(rotation->acceleration_stamp))
        base_alpha = world_to_base * rotation->angular_acceleration;
      else
        ROS_WARN_THROTTLE(10.0, "Cartesian velocity controller: no fresh base angular "
                                "acceleration, taking it as zero");
      if (fresh_input)
        base_linear = input->linear;
      six_dof_ready = true;
      // Something has to be moving, or tilted, for there to be anything to
      // compensate. Checked here rather than inside the torque so that the
      // zero-motion case costs nothing and provably produces nothing.
      const KDL::Vector tilt = world_to_base * KDL::Vector(0.0, 0.0, -9.81) - nominal_gravity_;
      six_dof_excited = base_linear.Norm() > 0.0 || base_omega.Norm() > 0.0 ||
                        base_alpha.Norm() > 0.0 || tilt.Norm() > 1e-9;
    }
    else
      ROS_WARN_THROTTLE(5.0, "Cartesian velocity controller: six-axis base feedforward has no "
                             "fresh base attitude, using the translation law for this cycle");
  }

  // The translation law needs a non-zero linear acceleration to have anything
  // to weight; the six-axis law needs any of the six to be excited and either
  // weight set to be non-zero. inertiaCompensation()'s magnitude and
  // alignment gate is a translation-domain idea, so six_dof builds its
  // weights directly.
  const bool rotation_weighted = inertia_rotation_gain_[0] != 0.0 ||
                                 inertia_rotation_gain_[1] != 0.0 ||
                                 inertia_rotation_gain_[2] != 0.0;
  if (six_dof_ready && !experimental)
  {
    for (std::size_t i = 0; i < compensation.gain.size(); ++i)
    {
      compensation.gain[i] = inertia_feedforward_gain_[i];
      compensation.project_translation[i] = false;   // see computeSixDofTorque
    }
  }
  const bool weighted = six_dof_ready ? (compensation.any() || rotation_weighted)
                                      : compensation.any();
  const bool runnable = base_feedforward_mode_ != BaseFeedforwardMode::Off &&
                        dt > 0.0 && reference_unconstrained_ &&
                        (six_dof_ready ? six_dof_excited : fresh_input) &&
                        (weighted || experiment);
  const bool model_valid = runnable &&
      (six_dof_ready ? computeSixDofTorque(base_linear, base_omega, base_alpha,
                                           world_to_base, compensation)
                     : computeInertialTorque(input->linear, compensation, experiment));
  const bool compensate_inertia = model_valid && weighted;
  if (experiment)
  {
    experiment->model_valid = model_valid;
    if (!model_valid)
      experiment->raw_axis_offset = experiment->mapped_axis_offset = 0.0;
  }

  sim_cartesian_velocity_control::InertialFeedforwardState* state = nullptr;
  if (publish_diagnostics && inertia_state_pub_->trylock())
  {
    state = &inertia_state_pub_->msg_;
    state->header.stamp = time;
    state->active = compensate_inertia;
    state->static_mapping = static_inertia_mapping_;
    state->mode = base_feedforward_mode_ == BaseFeedforwardMode::Off ? "off"
                : six_dof_ready ? "six_dof" : "legacy";
  }
  if (state || experiment)
    last_inertia_state_time_ = time;
  for(std::size_t i=0; i < this->joint_handles_.size(); i++)
  {
    q_cmd_(i) += q_dt_cmd_(i)*dt;
    bool lead_limited = false;

    if (max_command_lead_ > 0.0)
    {
      const double measured = this->joint_handles_[i].getPosition();
      if (q_cmd_(i) > measured + max_command_lead_)
      {
        q_cmd_(i) = measured + max_command_lead_;
        lead_limited = true;
        ROS_WARN_THROTTLE(5.0, "Cartesian velocity controller: %s cannot follow, "
                               "holding the command %.4f rad ahead of it",
                          this->joint_handles_[i].getName().c_str(),
                          max_command_lead_);
      }
      else if (q_cmd_(i) < measured - max_command_lead_)
      {
        q_cmd_(i) = measured - max_command_lead_;
        lead_limited = true;
        ROS_WARN_THROTTLE(5.0, "Cartesian velocity controller: %s cannot follow, "
                               "holding the command %.4f rad behind it",
                          this->joint_handles_[i].getName().c_str(),
                          max_command_lead_);
      }
    }

    // The offset is added at the output only, never accumulated into q_cmd_:
    // q_cmd_ is the reference the joint should land on, and the offset is the
    // lead it takes to get there. Keeping them apart is also what lets the
    // anti-windup above compare the reference with the measurement, which is
    // the comparison that means something.
    double command = q_cmd_(i) + dq_ff_(i);
    if (inertia_feedforward_enabled_)
    {
      const double p = joint_proportional_gain_[i];
      const double d = joint_damping_[i];
      // Both mappings bound the position offset to 25 mrad.
      const double torque_limit = p * 0.025;
      // Already weighted, one weight per base axis.
      const double model_torque = compensate_inertia ? inertial_torque_(i) : 0.0;
      const double requested_torque = lead_limited ? 0.0 : model_torque;
      const double torque = std::max(-torque_limit, std::min(torque_limit, requested_torque));
      if (torque != requested_torque)
      {
        ++torque_clip_count_[i];
        ROS_WARN_THROTTLE(5.0, "Inertial feedforward torque clipped on %s: requested %.3f N*m, "
                              "bounded to %.3f N*m (limit %.3f N*m)",
                          joint_handles_[i].getName().c_str(), requested_torque, torque, torque_limit);
      }
      double& offset = inertial_offset_(i);
      if (static_inertia_mapping_ && compensate_inertia && !lead_limited)
        offset = torque / p;
      // Backward Euler inverse of P + D*s. Use it for inactive decay in
      // both modes; dropping a nonzero offset would kick the servo's D term.
      else if (dt > 0.0)
        offset += dt * (torque - p * offset) / (d + p * dt);
      command += offset;
      if (state)
      {
        state->inertial_offset[i] = offset;
        state->inertial_torque[i] = compensate_inertia ? model_torque_(i) : 0.0;
        state->commanded_torque[i] = torque;
        state->torque_clip_count[i] = torque_clip_count_[i];
        // The three pieces, so a sign error in one is visible. Only the
        // six-axis law fills them; the translation law leaves them zero.
        const bool split = compensate_inertia && six_dof_ready;
        state->tool_torque[i] = split ? tool_torque_(i) : 0.0;
        state->field_torque[i] = split ? field_torque_(i) : 0.0;
        state->tilt_torque[i] = split ? tilt_torque_(i) : 0.0;
      }
      if (experiment)
      {
        if (!model_valid)
          experiment->raw_torque[i] = 0.0;
        experiment->mapped_torque[i] = model_valid ? model_torque_(i) : 0.0;
        experiment->requested_torque[i] = requested_torque;
      }
    }
    this->joint_handles_[i].setCommand(command);
  }
  if (state)
    inertia_state_pub_->unlockAndPublish();
  if (experiment)
    experiment_state_pub_->unlockAndPublish();
}

} // controller_interface namespace

// Register controllers with the PLUGINLIB_EXPORT_CLASS macro to enable dynamic
// loading with the controller manager
PLUGINLIB_EXPORT_CLASS(controller_interface::CartesianVelocityController, controller_interface::ControllerBase)
PLUGINLIB_EXPORT_CLASS(controller_interface::CartesianVelocityControllerSim, controller_interface::ControllerBase)
