#ifndef SIM_CARTESIAN_VELOCITY_CONTROL_BASE_INERTIAL_MATH_H
#define SIM_CARTESIAN_VELOCITY_CONTROL_BASE_INERTIAL_MATH_H

#include <kdl/frames.hpp>
#include <kdl/rigidbodyinertia.hpp>

namespace controller_interface
{
inline KDL::Vector rotationalAccelerationAt(const KDL::Vector& position,
    const KDL::Vector& relative_velocity, const KDL::Vector& omega, const KDL::Vector& alpha)
{
  return alpha * position + omega * (omega * position) + 2.0 * (omega * relative_velocity);
}

// All arguments are in the base frame except the segment pose and inertia as
// supplied by KDL. Return the inertial wrench in the segment frame at its origin.
inline KDL::Wrench rotatingLinkWrench(KDL::RigidBodyInertia inertia, const KDL::Frame& pose,
    const KDL::Vector& pivot_to_base, const KDL::Twist& centre_motion,
    const KDL::Vector& omega, const KDL::Vector& alpha)
{
  const KDL::Vector arm = inertia.getCOG();
  const KDL::Vector centre = pivot_to_base + pose * arm;
  const KDL::Rotation inverse = pose.M.Inverse();
  const KDL::Vector force = inverse * (-inertia.getMass() *
      rotationalAccelerationAt(centre, centre_motion.vel, omega, alpha));
  const auto tensor = inertia.RefPoint(arm).getRotationalInertia();
  const KDL::Vector base_rate = inverse * omega;
  const KDL::Vector relative_rate = inverse * centre_motion.rot;
  const KDL::Vector absolute_rate = base_rate + relative_rate;
  const KDL::Vector extra_acceleration = inverse * (alpha + omega * centre_motion.rot);
  const KDL::Vector moment = -(tensor * extra_acceleration +
      absolute_rate * (tensor * absolute_rate) - relative_rate * (tensor * relative_rate));
  return KDL::Wrench(force, moment + arm * force);
}
}

#endif
