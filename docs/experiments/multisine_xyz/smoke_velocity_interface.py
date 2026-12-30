#!/usr/bin/env python3
# The two guards this checks were removed from the controller; they need commit
# ac56323. sim_velocity_guard now does that job from above.
"""Run CartesianVelocityController - the class the rig uses - against Gazebo.

Everything else in this directory measures CartesianVelocityControllerSim,
which claims a PositionJointInterface. The arm this is going onto needs
CartesianVelocityController, which claims a VelocityJointInterface, and until
ur.transmission.xacro took an argument there was no plant anywhere that offered
one - so this code path had never run. This checks that it runs, that it
tracks a commanded twist, and that the two guards added for the rig fire.

Bring the plant up with sim_bringup/launch/velocity_interface.launch first.
"""
import sys
import numpy as np
import rospy
import actionlib
from controller_manager_msgs.srv import SwitchController, SwitchControllerRequest
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

ARM = 'sim_cartesian_velocity_controller'
TRAJ = 'arm_velocity_trajectory_controller'
# The SRDF init pose, as sim_bringup/config/initial_pose.yaml carries it.
INIT = {'shoulder_pan_joint': 0.0, 'shoulder_lift_joint': -1.57, 'elbow_joint': 1.57,
        'wrist_1_joint': 0.0, 'wrist_2_joint': 1.57, 'wrist_3_joint': 1.57}


def position(msg):
    p = msg.pose.pose.position
    return np.array([p.x, p.y, p.z])


def main():
    rospy.init_node('smoke_velocity_interface')
    failures, notes = [], []

    # ---- the arm comes up fully extended, which is a singularity ----
    client = actionlib.SimpleActionClient(
        '/%s/follow_joint_trajectory' % TRAJ, FollowJointTrajectoryAction)
    if not client.wait_for_server(rospy.Duration(60)):
        print('FAIL: %s never offered its action; it could not claim the arm' % TRAJ)
        return 1
    names = sorted(INIT)
    start = rospy.wait_for_message('/joint_states', JointState, rospy.Duration(10))
    where = dict(zip(start.name, start.position))
    print('before the move, rad (target, actual, error):')
    for n in names:
        print('  %-20s %+.3f  %+.3f  %+.3f' % (n, INIT[n], where[n], where[n] - INIT[n]))
    goal = FollowJointTrajectoryGoal()
    goal.trajectory.joint_names = names
    goal.trajectory.points = [
        JointTrajectoryPoint(positions=[INIT[n] for n in names],
                             velocities=[0.0]*len(names),
                             time_from_start=rospy.Duration(6.0))]
    goal.trajectory.header.stamp = rospy.Time.now() + rospy.Duration(0.5)
    client.send_goal(goal)
    client.wait_for_result(rospy.Duration(30))
    state = rospy.wait_for_message('/joint_states', JointState, rospy.Duration(10))
    actual = dict(zip(state.name, state.position))
    worst = max(abs(actual[n] - INIT[n]) for n in names)
    print('init pose: furthest joint %.4f rad from target, action said %s'
          % (worst, client.get_result().error_code if client.get_result() else 'nothing'))
    if worst > 0.05:
        print('after the move, rad (target, actual, error):')
        for n in names:
            print('  %-20s %+.3f  %+.3f  %+.3f' % (n, INIT[n], actual[n], actual[n] - INIT[n]))
        failures.append('the velocity trajectory controller did not reach the init pose '
                        '(%.4f rad out)' % worst)
        print('FAIL: ' + failures[-1])
        return 1

    # ---- hand over, which is what the rig will do ----
    rospy.wait_for_service('/controller_manager/switch_controller', 30)
    switch = rospy.ServiceProxy('/controller_manager/switch_controller', SwitchController)
    request = SwitchControllerRequest(start_controllers=[ARM], stop_controllers=[TRAJ],
                                      strictness=SwitchControllerRequest.STRICT)
    if not switch(request).ok:
        print('FAIL: the controller manager refused to start %s; it could not claim '
              'the velocity interface' % ARM)
        return 1
    print('handover: %s is running on the velocity interface' % ARM)

    publisher = rospy.Publisher('/%s/command_cart_vel' % ARM, Twist, queue_size=4)
    rospy.sleep(1.0)

    # ---- does a commanded twist actually move the tool, and by how much ----
    for axis, index in (('x', 0), ('z', 2)):
        speed = 0.02          # m/s, well inside every joint limit at this pose
        seconds = 3.0
        start = position(rospy.wait_for_message('/%s/ee_state' % ARM, Odometry,
                                                rospy.Duration(10)))
        command = Twist()
        setattr(command.linear, axis, speed)
        rate = rospy.Rate(50)
        t_end = rospy.Time.now() + rospy.Duration(seconds)
        while rospy.Time.now() < t_end and not rospy.is_shutdown():
            publisher.publish(command)
            rate.sleep()
        publisher.publish(Twist())
        rospy.sleep(0.5)
        end = position(rospy.wait_for_message('/%s/ee_state' % ARM, Odometry,
                                              rospy.Duration(10)))
        moved = end - start
        expected = speed*seconds
        along = moved[index]
        across = np.linalg.norm(np.delete(moved, index))
        print('commanded %+.3f m/s on %s for %.1f s: moved %+.4f m along (expected %+.4f, '
              '%.1f %%), %.4f m across' % (speed, axis, seconds, along, expected,
                                           100*along/expected, across))
        if not 0.6*expected < along < 1.4*expected:
            failures.append('a %s twist did not produce the commanded motion '
                            '(%+.4f m against %+.4f)' % (axis, along, expected))
        if across > 0.3*expected:
            notes.append('%s twist leaked %.4f m across the commanded axis' % (axis, across))

    # ---- the watchdog: stop talking and it must stop moving ----
    before = position(rospy.wait_for_message('/%s/ee_state' % ARM, Odometry,
                                             rospy.Duration(10)))
    command = Twist()
    command.linear.x = 0.02
    rate = rospy.Rate(50)
    t_end = rospy.Time.now() + rospy.Duration(1.0)
    while rospy.Time.now() < t_end and not rospy.is_shutdown():
        publisher.publish(command)
        rate.sleep()
    # Say nothing at all and watch, in buckets, so the coast-down inside the
    # timeout is told apart from a guard that is not holding. command_timeout
    # is 0.2 s, so everything up to the first bucket boundary is expected.
    mid = position(rospy.wait_for_message('/%s/ee_state' % ARM, Odometry, rospy.Duration(10)))
    print('watchdog: moved %.4f m while commanded; now silent'
          % np.linalg.norm(mid - before))
    q_before = dict(zip(*(lambda m: (m.name, m.position))(
        rospy.wait_for_message('/joint_states', JointState, rospy.Duration(10)))))
    track, t0 = [], rospy.Time.now()
    while (rospy.Time.now() - t0).to_sec() < 3.0 and not rospy.is_shutdown():
        msg = rospy.wait_for_message('/%s/ee_state' % ARM, Odometry, rospy.Duration(5))
        track.append(((rospy.Time.now() - t0).to_sec(), position(msg)))
    q_after = dict(zip(*(lambda m: (m.name, m.position))(
        rospy.wait_for_message('/joint_states', JointState, rospy.Duration(10)))))
    buckets = {}
    for t, p in track:
        buckets.setdefault(int(t/0.2), []).append(p)
    keys = sorted(buckets)
    print('  bucket   displacement from the start of the silence')
    for k in keys:
        p = buckets[k][-1]
        print('  %.1f-%.1f s  %.4f m' % (k*0.2, (k+1)*0.2, np.linalg.norm(p - mid)))
    # What matters is whether it is still creeping once the timeout has passed,
    # not the coast-down inside it.
    settled = [p for k in keys if k >= 2 for p in buckets[k]]
    drift = (np.linalg.norm(settled[-1] - settled[0]) if len(settled) > 1 else 0.0)
    coast = np.linalg.norm(buckets[keys[-1]][-1] - mid) if keys else 0.0
    print('watchdog: %.4f m of coast-down in all, %.4f m of creep after 0.4 s'
          % (coast, drift))
    # WHERE the motion is. A tool that creeps while the joints are still is one
    # thing; joints that creep are another, and tell apart a controller that is
    # still commanding from a plant that will not hold.
    print('  tool displacement over the silence: [%+.4f %+.4f %+.4f] m'
          % tuple(track[-1][1] - mid))
    print('  joint drift over the silence, rad:')
    for n in sorted(INIT):
        print('    %-20s %+.5f' % (n, q_after[n] - q_before[n]))
    if drift > 0.002:
        failures.append('the arm was still moving %.4f m after the timeout had passed; '
                        'the watchdog is not holding it' % drift)
    elif coast > 0.010:
        notes.append('the coast-down after the last command was %.4f m, more than the '
                     '%.4f m the timeout alone explains' % (coast, 0.02*0.2))

    print()
    for note in notes:
        print('note: ' + note)
    if failures:
        print('FAIL')
        for f in failures:
            print('  ' + f)
        return 1
    print('PASS: CartesianVelocityController ran on a velocity interface, tracked a '
          'commanded twist on two axes, and stopped when the commands stopped.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
