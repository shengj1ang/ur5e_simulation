#!/usr/bin/env python3
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
"""Run the Stage 4 cases with one controller mode on a fresh Gazebo plant."""
import argparse
from collections import Counter
import copy
import csv
from pathlib import Path
import subprocess
import time

import numpy as np
import rospkg
import rospy
import tf
import tf.transformations as tft
import yaml
import actionlib
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from trajectory_msgs.msg import JointTrajectoryPoint
from xml.etree import ElementTree
from sim_bringup.msg import BaseMotionState
from sim_cartesian_velocity_control.msg import InertialFeedforwardState

ARM = 'sim_cartesian_velocity_controller_sim'
TRAJECTORY = 'arm_joint_controller'
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
CASES = (('zero', False, ()), ('translation', True, ()), ('roll', False, ('roll',)),
         ('pitch', False, ('pitch',)), ('yaw', False, ('yaw',)),
         ('mixed', True, ('roll', 'pitch', 'yaw')))


def srdf_pose(name):
    """An SRDF manipulator group state, as bench.py reads it."""
    package = Path(rospkg.RosPack().get_path('sim_moveit_config'))
    srdf = ElementTree.parse(package/'config'/'sim.srdf')
    pose = srdf.find("./group_state[@name='%s'][@group='manipulator']" % name)
    assert pose is not None, 'unknown manipulator pose %r' % name
    values = {j.attrib['name']: float(j.attrib['value']) for j in pose.findall('joint')}
    return [values[j] for j in JOINTS]
# Below this the piece counts as zero. The torques of interest are order 0.1
# to 10 N*m, so a milli-newton-metre is comfortably noise.
NEGLIGIBLE = 1e-3


def peak(rows, field):
    if not rows:
        return 0.0
    return float(np.max(np.abs(np.array([getattr(r, field) for r in rows]))))


def vector(value):
    return (value.x, value.y, value.z)


def pose_vector(pose):
    q = np.array((*vector(pose.orientation), pose.orientation.w))
    return np.array(vector(pose.position)), q / np.linalg.norm(q)


def stamp(message):
    return message.header.stamp.to_sec()


def write_rows(path, rows):
    if rows:
        with path.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--mode', choices=('off', 'legacy', 'six_dof'), default='six_dof')
    parser.add_argument('--cases', nargs='+', choices=[case[0] for case in CASES])
    arguments = parser.parse_args()
    out = arguments.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    package = Path(rospkg.RosPack().get_path('sim_bringup'))
    base_config = yaml.safe_load((package/'config'/'gantry_multisine_6dof.yaml').read_text())

    rospy.init_node('verify_six_dof_feedforward', anonymous=True)
    # Wait for /clock before touching anything with a ROS-time deadline.
    #
    # Under simulated time rospy.Time.now() is 0 until the first /clock
    # message arrives, and actionlib computes its deadline once, at entry:
    # action_client.py:591 does `timeout_time = rospy.get_rostime() + timeout`
    # and :626 compares `rospy.get_rostime() >= timeout_time`. Called before
    # the clock lands, that deadline is 0 + timeout, and the moment the clock
    # arrives rostime jumps to whatever the bringup has reached - a few
    # hundred seconds - which is instantly past it. wait_for_server then
    # returns False after no wall time at all, on a server that is running and
    # publishing status. It is a race on the first /clock message, so it
    # happens intermittently, which is the worst way for it to happen.
    #
    # gantry_disturbance.py already does this, for the same reason.
    while not rospy.is_shutdown() and rospy.Time.now().is_zero():
        rospy.rostime.wallsleep(0.05)
    rospy.loginfo('clock is running at %.3f s', rospy.Time.now().to_sec())
    transforms = tf.TransformListener()
    assert rospy.get_param('/%s/inertia_feedforward' % ARM) is True
    mode = rospy.get_param('/%s/base_feedforward_mode' % ARM, 'legacy')
    assert mode == arguments.mode, 'the controller is in %r, expected %r' % (mode, arguments.mode)

    # The model spawns with every arm joint at zero, which for a UR5e is a
    # fully extended, singular pose: the IK comes out velocity limited, the
    # controller clears reference_unconstrained_, and the feedforward is gated
    # off every cycle. So drive to the SRDF init pose first, exactly as
    # bench.py does, and only then hand over to the Cartesian controller.
    client = actionlib.SimpleActionClient('/%s/follow_joint_trajectory' % TRAJECTORY,
                                          FollowJointTrajectoryAction)
    assert client.wait_for_server(rospy.Duration(60)), 'no trajectory action server'
    goal = FollowJointTrajectoryGoal()
    goal.trajectory.joint_names = JOINTS
    target_positions = srdf_pose('init')
    goal.trajectory.points = [JointTrajectoryPoint(positions=target_positions,
                                                   time_from_start=rospy.Duration(5.0))]
    goal.goal_time_tolerance = rospy.Duration(3.0)
    client.send_goal(goal)
    client.wait_for_result(rospy.Duration(20))
    # Judge the pose, not the action's verdict. The six-axis model softens
    # shoulder_pan's gain to keep it from ringing against yaw, so it settles
    # slowly enough to trip the trajectory controller's goal tolerance while
    # being, at under two milliradians, far closer than this check needs.
    from sensor_msgs.msg import JointState
    measured = rospy.wait_for_message('/joint_states', JointState, timeout=15.0)
    places = {name: value for name, value in zip(measured.name, measured.position)}
    worst = max(abs(places[name] - want) for name, want in zip(JOINTS, target_positions))
    # The trajectory controller's own per-joint goal constraint is 0.1 rad, so
    # that is the bar. It will not be met tightly: these joints are springs
    # with no integral term, so each one droops by whatever torque it holds
    # over its p gain, and the six-axis model softens shoulder_pan further.
    # What matters here is only that the arm is off its all-zeros spawn pose,
    # which is fully extended and singular - that is what was gating the
    # feedforward off, not a couple of degrees of sag.
    assert worst < 0.1, ('the arm is %.4f rad from the init pose, action said %s'
                         % (worst, client.get_result()))
    reached = max(abs(places[name]) for name in JOINTS)
    assert reached > 0.5, 'the arm is still near the singular all-zeros pose'
    rospy.loginfo('at the init pose to %.4f rad, furthest joint %.3f rad', worst, reached)

    # pid_controller.launch only *loads* the Cartesian controller; the bringup
    # leaves the trajectory controller running. Swap them, the way bench.py
    # does, or writeVelocityCommands never runs and nothing is published.
    rospy.wait_for_service('/controller_manager/switch_controller', timeout=90.0)
    switch = rospy.ServiceProxy('/controller_manager/switch_controller', SwitchController)
    diagnostics, states, tool, stimulus = [], [], [], []
    rospy.Subscriber('/%s/inertial_feedforward_state' % ARM, InertialFeedforwardState,
                     diagnostics.append, queue_size=400, tcp_nodelay=True)
    rospy.Subscriber('/gantry/base_motion_state', BaseMotionState, states.append,
                     queue_size=400, tcp_nodelay=True)
    rospy.Subscriber('/ee_pose_ground_truth', Odometry, tool.append, queue_size=100, tcp_nodelay=True)
    for topic in ('/gantry/target_angular_acceleration', '/gantry/base_linear_acceleration'):
        rospy.Subscriber(topic, Vector3Stamped, lambda message: stimulus.append(stamp(message)),
                         queue_size=200, tcp_nodelay=True)

    # Set the hold target while the trajectory controller still owns the arm.
    # The PID node starts before the move to init and otherwise brings its old
    # spawn-pose target into the switch for the first few controller cycles.
    transforms.waitForTransform('base_link', 'ee_link', rospy.Time(0), rospy.Duration(10))
    arm_p, arm_q = transforms.lookupTransform('base_link', 'ee_link', rospy.Time(0))
    base = rospy.wait_for_message('/gantry/base_odometry_fitted', Odometry, timeout=30.0)
    base_p, base_q = pose_vector(base.pose.pose)
    target_p = base_p + tft.quaternion_matrix(base_q)[:3, :3] @ arm_p
    target_q = tft.quaternion_multiply(base_q, arm_q)
    target = PoseStamped()
    target.header.stamp = rospy.Time.now()
    target.header.frame_id = 'pid'
    target.pose.position.x, target.pose.position.y, target.pose.position.z = arm_p
    target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z, target.pose.orientation.w = arm_q
    hold = rospy.Publisher('/now_equilibrium', PoseStamped, queue_size=1, latch=True)
    connection_deadline = time.monotonic() + 10
    while hold.get_num_connections() == 0 and time.monotonic() < connection_deadline:
        rospy.rostime.wallsleep(0.05)
    assert hold.get_num_connections() > 0, 'PID did not subscribe to the hold target'
    hold.publish(target)
    rospy.sleep(0.2)
    assert switch([ARM], [TRAJECTORY], 2, False, 5.0).ok, 'could not start %s' % ARM
    rospy.loginfo('%s is running at the init pose', ARM)
    with (out/'target.yaml').open('w') as stream:
        yaml.safe_dump(dict(position=target_p.tolist(), quaternion=target_q.tolist(),
                            joint_names=JOINTS, initial_joint_positions=[places[j] for j in JOINTS]), stream)
    rospy.sleep(4.0)

    rows = []
    failures = []
    for name, translate, rotation_axes in CASES:
        if arguments.cases and name not in arguments.cases:
            continue
        indices = [len(group) for group in (diagnostics, states, tool, stimulus)]
        wall_start = time.monotonic()
        first_stamp = rospy.Time.now().to_sec()
        if name == 'zero':
            begin = first_stamp + 1.0
            rospy.sleep(base_config['duration'] + 1.25)
        else:
            case = copy.deepcopy(base_config)
            if not translate:
                del case['axes']
            if rotation_axes:
                case['rotation']['axes'] = {a: case['rotation']['axes'][a] for a in rotation_axes}
            else:
                del case['rotation']
            path = out/(name + '.yaml')
            path.write_text(yaml.safe_dump(case))
            with (out/(name + '.log')).open('w') as log:
                subprocess.run(['roslaunch', str(package/'launch'/'gantry_disturbance.launch'),
                                'six_dof_gantry:=true', 'config:=' + str(path)],
                               stdout=log, stderr=subprocess.STDOUT, check=True, timeout=90)
            assert len(stimulus) > indices[3], (name, 'missing stamped input')
            begin = stimulus[indices[3]] + case['ramp_up']
        end = begin + base_config['duration']
        elapsed = time.monotonic() - wall_start
        samples = [group[index:] for group, index in zip((diagnostics, states, tool), indices)]
        diag, motion, ee = [[msg for msg in group if begin <= stamp(msg) < end] for group in samples]
        assert len(diag) > 200 and len(motion) > 250 and len(ee) > 100, (name, list(map(len, (diag, motion, ee))))
        positions, orientations = zip(*(pose_vector(msg.pose.pose) for msg in ee))
        p_error = np.asarray(positions) - target_p
        angles = 2*np.arccos(np.clip(np.abs(np.asarray(orientations) @ target_q), 0, 1))
        base_p, base_q = zip(*(pose_vector(msg.pose) for msg in motion))
        base_angle = 2*np.arccos(np.clip(np.abs(np.asarray(base_q) @ base_q[0]), 0, 1))
        base_rates = np.array([[m.twist.angular.x, m.twist.angular.y, m.twist.angular.z] for m in motion])
        tilts = np.asarray([tft.euler_from_quaternion(q)[:2] for q in base_q])
        reasons = Counter(msg.status for msg in diag)
        row = dict(case=name, mode=mode, duration_s=end-begin, score_start_s=begin, score_end_s=end,
                   arm_samples=len(ee), diagnostics_samples=len(diag),
                   final_stamp_s=stamp(ee[-1]), simulated_elapsed_s=rospy.Time.now().to_sec()-first_stamp,
                   wall_elapsed_s=elapsed, xyz_rms_mm=np.sqrt(np.mean(np.sum(p_error**2, axis=1)))*1000,
                   xyz_peak_mm=np.max(np.linalg.norm(p_error, axis=1))*1000,
                   orientation_rms_mrad=np.sqrt(np.mean(angles**2))*1000,
                   orientation_peak_mrad=np.max(angles)*1000,
                   base_attitude_excursion_mrad=np.max(base_angle)*1000,
                   base_tilt_peak_mrad=np.max(np.linalg.norm(tilts, axis=1))*1000,
                   base_angular_rate_rms_mrad_s=np.sqrt(np.mean(np.sum(base_rates**2, axis=1)))*1000,
                   active_pct=100*np.mean([d.active for d in diag]),
                   attitude_fresh_pct=100*np.mean([d.attitude_fresh for d in diag]),
                   rotation_excited_pct=100*np.mean([d.rotation_excited for d in diag]),
                   rotation_active_pct=100*np.mean([d.active and d.rotation_excited and d.angular_target_fresh
                                                    for d in diag]),
                   translation_peak_nm=peak(diag, 'translation_torque'),
                   tool_peak_nm=peak(diag, 'tool_torque'), field_peak_nm=peak(diag, 'field_torque'),
                   tilt_peak_nm=peak(diag, 'tilt_torque'), applied_peak_nm=peak(diag, 'commanded_torque'),
                   ik_singular_pct=100*reasons['ik_singular']/len(diag),
                   velocity_limited_pct=100*reasons['velocity_limited']/len(diag),
                   solver_error_pct=100*reasons['solver_error']/len(diag), reasons=dict(reasons))
        rows.append(row)
        write_rows(out/'six-dof-feedforward-checks.csv', rows)
        write_rows(out/(name + '-ee.csv'),
                   [dict(stamp=stamp(msg), position=pose_vector(msg.pose.pose)[0].tolist(),
                         quaternion=pose_vector(msg.pose.pose)[1].tolist()) for msg in samples[2]])
        write_rows(out/(name + '-base.csv'),
                   [dict(stamp=stamp(msg), position=pose_vector(msg.pose)[0].tolist(),
                         quaternion=pose_vector(msg.pose)[1].tolist(),
                         velocity=vector(msg.twist.linear), omega=vector(msg.twist.angular),
                         acceleration=vector(msg.acceleration.linear), alpha=vector(msg.acceleration.angular),
                         valid=msg.acceleration_valid) for msg in samples[1]])
        write_rows(out/(name + '-controller.csv'),
                   [dict(stamp=stamp(msg), status=msg.status, mode=msg.mode, active=msg.active,
                         attitude_fresh=msg.attitude_fresh, rotation_excited=msg.rotation_excited,
                         angular_target_fresh=msg.angular_target_fresh,
                         nominal=list(msg.nominal_position), feedback=list(msg.feedback_position),
                         final=list(msg.final_position), offset=list(msg.inertial_offset),
                         translation=list(msg.translation_torque), tool=list(msg.tool_torque), field=list(msg.field_torque),
                         tilt=list(msg.tilt_torque), bounded=list(msg.commanded_torque),
                         clips=list(msg.torque_clip_count)) for msg in samples[0]])
        print('%s %s: xyz RMS %.3f mm, orientation RMS %.3f mrad, base excursion %.3f mrad, '
              'max tilt %.3f mrad, active %.1f%%, status %s' %
              (mode, name, row['xyz_rms_mm'], row['orientation_rms_mrad'],
               row['base_attitude_excursion_mrad'], row['base_tilt_peak_mrad'],
               row['active_pct'], row['reasons']), flush=True)
        if mode == 'off' and row['applied_peak_nm'] > NEGLIGIBLE:
            failures.append('%s/%s produced torque in off mode' % (mode, name))
        if mode == 'six_dof':
            if row['attitude_fresh_pct'] < 90:
                failures.append('%s lost the six-axis attitude stream' % name)
            # The pose trace includes solver jitter well above the disturbance
            # band. Check the rate in the estimator's band and the actual
            # inertial outputs. Absolute tilt can still require gravity torque.
            if name == 'zero' and (row['base_angular_rate_rms_mrad_s'] > 10.0
                                   or row['tool_peak_nm'] > NEGLIGIBLE or row['field_peak_nm'] > NEGLIGIBLE):
                failures.append('zero case moved or produced dynamic torque')
            if rotation_axes and (row['tool_peak_nm'] <= NEGLIGIBLE or row['field_peak_nm'] <= NEGLIGIBLE
                                  or row['rotation_active_pct'] < 70):
                failures.append('%s did not exercise the rotation law for enough samples' % name)
    if failures:
        raise SystemExit('\n'.join(failures))


if __name__ == '__main__':
    main()
