// Pin the KDL conventions the six-axis base feedforward is built on.
//
// The rotational part of a moving base's effect on the arm is a *position
// dependent* inertial force field - each link sees -m(a_O + alpha x c +
// omega x (omega x c) + 2 omega x cdot) at its own centre of mass - and no
// uniform-field solver can produce it. KDL's recursive Newton-Euler takes
// per-segment external wrenches, which can, but its header says only that
// they are "expressed in the segments reference frame", and getting that
// frame or the sign wrong produces plausible numbers that are wrong.
//
// So these tests do not check the feedforward. They check the two identities
// it rests on, against answers that are known independently:
//
//   1. A *uniform* field applied as per-segment wrenches must give exactly
//      the torque KDL's own gravity solver gives for that field. That is an
//      exact identity for any chain and any configuration, and it pins the
//      frame, the reference point and the sign all at once.
//
//   2. Gravity torque is linear in the field, so three unit-axis solvers
//      reproduce any field. That is what lets the controller rotate gravity
//      into base_link every cycle without rebuilding a solver, which it must
//      do once the base can tilt.
//
// If either fails, nothing built on top of it is trustworthy.

#include <gtest/gtest.h>
#include "sim_cartesian_velocity_control/base_inertial_math.h"

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>

namespace
{

// A short chain with offset centres of mass and a non-diagonal inertia, so a
// frame or reference-point error cannot cancel out. Revolute joints about
// different axes, for the same reason.
KDL::Chain testChain()
{
  KDL::Chain chain;
  const KDL::RotationalInertia rotational(0.08, 0.05, 0.11, 0.01, -0.02, 0.015);
  chain.addSegment(KDL::Segment(
      KDL::Joint(KDL::Joint::RotZ),
      KDL::Frame(KDL::Vector(0.0, 0.0, 0.18)),
      KDL::RigidBodyInertia(3.7, KDL::Vector(0.03, -0.02, 0.07), rotational)));
  chain.addSegment(KDL::Segment(
      KDL::Joint(KDL::Joint::RotY),
      KDL::Frame(KDL::Vector(0.42, 0.0, 0.0)),
      KDL::RigidBodyInertia(2.4, KDL::Vector(0.21, 0.04, -0.01), rotational)));
  chain.addSegment(KDL::Segment(
      KDL::Joint(KDL::Joint::RotX),
      KDL::Frame(KDL::Vector(0.0, 0.31, 0.05)),
      KDL::RigidBodyInertia(1.1, KDL::Vector(-0.02, 0.14, 0.03), rotational)));
  return chain;
}

std::vector<KDL::JntArray> testPostures(const KDL::Chain& chain)
{
  const unsigned int joints = chain.getNrOfJoints();
  std::vector<KDL::JntArray> postures;
  const double values[][3] = {{0.0, 0.0, 0.0},
                              {0.3, -0.7, 0.45},
                              {-1.2, 0.9, -0.3},
                              {2.0, 1.4, 1.1}};
  for (const auto& row : values)
  {
    KDL::JntArray q(joints);
    for (unsigned int i = 0; i < joints; ++i)
      q(i) = row[i];
    postures.push_back(q);
  }
  return postures;
}

// The per-segment wrench a uniform field `field` exerts, in the convention
// KDL's RNE expects: expressed in that segment's own frame, referred to that
// segment's origin. This is the mapping the controller uses for the
// non-uniform case too, with the field evaluated at each centre of mass; a
// uniform field is the case where the answer is known.
KDL::Wrenches uniformFieldWrenches(const KDL::Chain& chain, const KDL::JntArray& q,
                                   const KDL::Vector& field)
{
  KDL::ChainFkSolverPos_recursive fk(chain);
  KDL::Wrenches wrenches(chain.getNrOfSegments(), KDL::Wrench::Zero());
  for (unsigned int i = 0; i < chain.getNrOfSegments(); ++i)
  {
    KDL::Frame pose;
    // segmentNr is 1-based in KDL: i + 1 is the tip of segment i.
    EXPECT_EQ(0, fk.JntToCart(q, pose, i + 1));
    const KDL::RigidBodyInertia inertia = chain.getSegment(i).getInertia();
    const double mass = inertia.getMass();
    // Force at the centre of mass, and the moment it makes about the
    // segment's own origin, both in the segment frame.
    const KDL::Vector force_in_segment = pose.M.Inverse() * (mass * field);
    const KDL::Vector arm = inertia.getCOG();
    wrenches[i] = KDL::Wrench(force_in_segment, arm * force_in_segment);
  }
  return wrenches;
}

}  // namespace

// Identity 1: a uniform field as f_ext equals KDL's own gravity torque.
//
// The sign is the thing to get right, and it is not the one you would guess.
// KDL's RNE subtracts f_ext in its recursion - f_ext is the wrench the
// environment exerts on the segment, and the returned torques are what the
// joints must supply - so feeding a force field in as f_ext yields the torque
// needed to *hold against* it, which is the same sense as JntToGravity for
// that field, not its negative. Measured: with the negative the two agree to
// the last digit in magnitude and differ in sign at every joint and posture,
// which is how this test earned its place.
TEST(InertialWrench, UniformFieldMatchesGravitySolver)
{
  const KDL::Chain chain = testChain();
  const unsigned int joints = chain.getNrOfJoints();
  const KDL::Vector fields[] = {KDL::Vector(0.0, 0.0, -9.81),
                                KDL::Vector(-9.81, 0.0, 0.0),
                                KDL::Vector(0.0, 4.2, 0.0),
                                KDL::Vector(1.3, -2.7, 5.5)};

  for (const auto& field : fields)
  {
    KDL::ChainDynParam dynamics(chain, field);
    KDL::ChainIdSolver_RNE rne(chain, KDL::Vector::Zero());
    for (const auto& q : testPostures(chain))
    {
      KDL::JntArray zero(joints), gravity(joints), with_field(joints), without(joints);
      ASSERT_EQ(0, dynamics.JntToGravity(q, gravity));
      ASSERT_EQ(0, rne.CartToJnt(q, zero, zero,
                                 uniformFieldWrenches(chain, q, field), with_field));
      ASSERT_EQ(0, rne.CartToJnt(q, zero, zero,
                                 KDL::Wrenches(chain.getNrOfSegments(), KDL::Wrench::Zero()),
                                 without));
      for (unsigned int i = 0; i < joints; ++i)
      {
        // The f_ext contribution alone, isolated by the subtraction the
        // controller also has to make so the arm's own dynamics do not come
        // along.
        const double from_wrenches = with_field(i) - without(i);
        EXPECT_NEAR(gravity(i), from_wrenches, 1e-9)
            << "field (" << field.x() << ", " << field.y() << ", " << field.z()
            << "), joint " << i;
      }
    }
  }
}

// The subtraction is not cosmetic: with a non-zero q_dot the arm's own
// centrifugal and Coriolis torques are in both terms and must cancel.
TEST(InertialWrench, SubtractionRemovesTheArmsOwnDynamics)
{
  const KDL::Chain chain = testChain();
  const unsigned int joints = chain.getNrOfJoints();
  const KDL::Vector field(0.0, 0.0, -9.81);
  KDL::ChainDynParam dynamics(chain, field);
  KDL::ChainIdSolver_RNE rne(chain, KDL::Vector::Zero());

  KDL::JntArray q(joints), q_dot(joints), zero(joints);
  q(0) = 0.4; q(1) = -0.8; q(2) = 0.6;
  q_dot(0) = 1.1; q_dot(1) = -0.7; q_dot(2) = 0.9;

  KDL::JntArray gravity(joints), with_field(joints), without(joints);
  ASSERT_EQ(0, dynamics.JntToGravity(q, gravity));
  ASSERT_EQ(0, rne.CartToJnt(q, q_dot, zero,
                             uniformFieldWrenches(chain, q, field), with_field));
  ASSERT_EQ(0, rne.CartToJnt(q, q_dot, zero,
                             KDL::Wrenches(chain.getNrOfSegments(), KDL::Wrench::Zero()),
                             without));
  for (unsigned int i = 0; i < joints; ++i)
    EXPECT_NEAR(gravity(i), with_field(i) - without(i), 1e-9) << "joint " << i;

  // And the un-subtracted term is genuinely different, so the test above is
  // not passing by accident on a chain whose Coriolis happens to vanish.
  bool differs = false;
  for (unsigned int i = 0; i < joints; ++i)
    differs = differs || std::abs(without(i)) > 1e-6;
  EXPECT_TRUE(differs) << "pick a posture and speed where the arm's own dynamics are non-zero";
}

// Identity 2: gravity torque is linear in the field, so three unit-axis
// solvers span every field. This is what lets the controller rotate gravity
// into base_link each cycle - ChainDynParam fixes its field at construction,
// and rebuilding one in the control loop is not an option.
TEST(InertialWrench, UnitAxisModelsSpanAnyField)
{
  const KDL::Chain chain = testChain();
  const unsigned int joints = chain.getNrOfJoints();

  std::vector<std::unique_ptr<KDL::ChainDynParam>> unit;
  for (unsigned int axis = 0; axis < 3; ++axis)
  {
    KDL::Vector direction = KDL::Vector::Zero();
    direction(axis) = -1.0;
    unit.emplace_back(new KDL::ChainDynParam(chain, direction));
  }

  const KDL::Vector fields[] = {KDL::Vector(0.0, 0.0, -9.81),
                                KDL::Vector(0.14, -0.08, -9.80),   // 8 mrad of tilt
                                KDL::Vector(1.3, -2.7, 5.5)};
  for (const auto& field : fields)
  {
    KDL::ChainDynParam direct(chain, field);
    for (const auto& q : testPostures(chain))
    {
      KDL::JntArray expected(joints), axis_torque(joints);
      ASSERT_EQ(0, direct.JntToGravity(q, expected));
      KDL::JntArray combined(joints);
      KDL::SetToZero(combined);
      for (unsigned int axis = 0; axis < 3; ++axis)
      {
        ASSERT_EQ(0, unit[axis]->JntToGravity(q, axis_torque));
        // G(v) = -(v_x G_x + v_y G_y + v_z G_z) for unit models built along
        // the negative axes.
        for (unsigned int i = 0; i < joints; ++i)
          combined(i) -= field(axis) * axis_torque(i);
      }
      for (unsigned int i = 0; i < joints; ++i)
        EXPECT_NEAR(expected(i), combined(i), 1e-9)
            << "field (" << field.x() << ", " << field.y() << ", " << field.z()
            << "), joint " << i;
    }
  }
}

TEST(InertialWrench, BaseOriginMovesWhenOffsetPivotRotates)
{
  // A 50 mm lever along +z has tangential acceleration along -y for +roll
  // acceleration and centripetal acceleration along -z for +pitch velocity.
  const auto accel = controller_interface::rotationalAccelerationAt(KDL::Vector(0, 0, 0.05),
      KDL::Vector::Zero(), KDL::Vector(0, 2, 0), KDL::Vector(3, 0, 0));
  EXPECT_NEAR(accel.x(), 0.0, 1e-12);
  EXPECT_NEAR(accel.y(), -0.15, 1e-12);
  EXPECT_NEAR(accel.z(), -0.20, 1e-12);
}

TEST(InertialWrench, OffsetPointMassDoesNotCountParallelAxisInertiaTwice)
{
  const KDL::RigidBodyInertia point_mass(2.0, KDL::Vector(0.5, 0, 0));
  const auto wrench = controller_interface::rotatingLinkWrench(point_mass, KDL::Frame::Identity(),
      KDL::Vector::Zero(), KDL::Twist::Zero(), KDL::Vector::Zero(), KDL::Vector(0, 0, 3));
  EXPECT_NEAR(wrench.force.y(), -3.0, 1e-12);
  EXPECT_NEAR(wrench.torque.z(), -1.5, 1e-12);
}

TEST(InertialWrench, LinkRelativeSpinIsTransportedByTheBase)
{
  const KDL::RigidBodyInertia spherical(1.0, KDL::Vector::Zero(), KDL::RotationalInertia(2, 2, 2));
  const KDL::Twist relative(KDL::Vector(0, 1, 0), KDL::Vector(0, 0, 3));
  const auto wrench = controller_interface::rotatingLinkWrench(spherical, KDL::Frame::Identity(),
      KDL::Vector::Zero(), relative, KDL::Vector(5, 0, 0), KDL::Vector::Zero());
  EXPECT_NEAR(wrench.force.z(), -10.0, 1e-12);  // -2*m*(omega x v_rel)
  EXPECT_NEAR(wrench.torque.y(), 30.0, 1e-12);  // -I*(omega x omega_rel)
  const auto still = controller_interface::rotatingLinkWrench(spherical, KDL::Frame::Identity(),
      KDL::Vector::Zero(), relative, KDL::Vector::Zero(), KDL::Vector::Zero());
  EXPECT_DOUBLE_EQ(still.force.Norm(), 0.0);
  EXPECT_DOUBLE_EQ(still.torque.Norm(), 0.0);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
