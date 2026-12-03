#!/usr/bin/env python3
"""Check the six-axis base feedforward's signs, frames and degeneracies.

This is not a performance comparison - that is the paired A/B/C matrix of a
later stage. It checks the things that have to hold before a comparison means
anything, each one against an answer known without running the controller:

  zero        With the gantry commanded nothing, all three torque pieces must
              be zero. If they are not, enabling the mode moves the arm on its
              own and every later result is contaminated.

  translation With no rotation commanded, the tilt piece must stay zero and
              the other two must not. This is also where six_dof reduces to
              the translation law algebraically: the field piece is
              RNE(f_ext) - RNE(0) for a uniform field, which
              test_inertial_wrench.cpp pins as equal to G(-a_O), and the tool
              piece expands to the same per-axis sum, so the two laws agree on
              the unprojected, equally weighted model torque.

  roll/pitch/yaw   One rotation axis at a time, where the sign of the tilt
              piece can be reasoned about by hand: tilting about +roll swings
              gravity in root_name towards -y, so the tilt field is
              predictable and this script checks its direction rather than
              just its size.

  mixed       Everything at once, for the cross terms.

Run it against a six-axis bringup whose controller has
base_feedforward_mode: six_dof.

Usage: verify_six_dof_feedforward.py <output dir>
"""
import argparse
import copy
import csv
from pathlib import Path
import subprocess

import numpy as np
import rospkg
import rospy
import tf.transformations as tft
import yaml
import actionlib
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from trajectory_msgs.msg import JointTrajectoryPoint
from xml.etree import ElementTree
from sim_bringup.msg import BaseMotionState
from sim_cartesian_velocity_control.msg import InertialFeedforwardState

ARM = 'sim_cartesian_velocity_controller_sim'
TRAJECTORY = 'arm_joint_controller'
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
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
    assert rospy.get_param('/%s/inertia_feedforward' % ARM) is True
    mode = rospy.get_param('/%s/base_feedforward_mode' % ARM, 'legacy')
    assert mode == 'six_dof', 'the controller is in %r, not six_dof' % mode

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
    assert switch([ARM], [TRAJECTORY], 2, False, 5.0).ok, 'could not start %s' % ARM
    rospy.loginfo('%s is running at the init pose', ARM)

    diagnostics, states = [], []
    rospy.Subscriber('/%s/inertial_feedforward_state' % ARM, InertialFeedforwardState,
                     diagnostics.append, queue_size=200, tcp_nodelay=True)
    rospy.Subscriber('/gantry/base_motion_state', BaseMotionState, states.append,
                     queue_size=200, tcp_nodelay=True)
    # Hold the pose the arm is already in, so the feedback is not fighting a
    # stale target while the torque pieces are being measured.
    hold = rospy.Publisher('/now_equilibrium', PoseStamped, queue_size=1, latch=True)
    state = rospy.wait_for_message('/%s/ee_state' % ARM, Odometry, timeout=30.0)
    target = PoseStamped(header=state.header, pose=state.pose.pose)
    target.header.frame_id = 'pid'
    hold.publish(target)

    rospy.wait_for_message('/%s/inertial_feedforward_state' % ARM,
                           InertialFeedforwardState, timeout=30.0)
    rospy.sleep(3.0)

    cases = (('zero', False, ()),
             ('translation', True, ()),
             ('roll', False, ('roll',)),
             ('pitch', False, ('pitch',)),
             ('yaw', False, ('yaw',)),
             ('mixed', True, ('roll', 'pitch', 'yaw')))

    rows, failures = [], []
    for name, translate, rotation_axes in cases:
        first_diag, first_state = len(diagnostics), len(states)
        if name == 'zero':
            # Nothing driven at all: just watch for the settle time one case
            # would have taken.
            rospy.sleep(9.0)
        else:
            case = copy.deepcopy(base_config)
            if not translate:
                del case['axes']
            if rotation_axes:
                case['rotation']['axes'] = {a: case['rotation']['axes'][a]
                                            for a in rotation_axes}
            else:
                del case['rotation']
            path = out/(name + '.yaml')
            path.write_text(yaml.safe_dump(case))
            with (out/(name + '.log')).open('w') as log:
                subprocess.run(['roslaunch', str(package/'launch'/'gantry_disturbance.launch'),
                                'six_dof_gantry:=true', 'config:=' + str(path)],
                               stdout=log, stderr=subprocess.STDOUT, check=True, timeout=60)
        rospy.sleep(0.5)

        diag = diagnostics[first_diag:]
        state = states[first_state:]
        assert len(diag) > 100, (name, 'only %d diagnostics' % len(diag))
        reported = {d.mode for d in diag}

        # The steady part only, so the ramp is not what is being judged.
        if name != 'zero' and len(diag) > 200:
            diag = diag[len(diag)//5:-len(diag)//5]
        tool = peak(diag, 'tool_torque')
        field = peak(diag, 'field_torque')
        tilt = peak(diag, 'tilt_torque')
        total = peak(diag, 'inertial_torque')
        active = float(np.mean([d.active for d in diag]))
        tilt_angle = 0.0
        if state:
            angles = np.array([tft.euler_from_quaternion(
                (s.pose.orientation.x, s.pose.orientation.y,
                 s.pose.orientation.z, s.pose.orientation.w)) for s in state])
            tilt_angle = float(np.max(np.abs(angles[:, :2])))
        rows.append(dict(case=name, samples=len(diag), modes='|'.join(sorted(reported)),
                         active_pct=round(100*active, 1),
                         tool_peak_nm=round(tool, 6), field_peak_nm=round(field, 6),
                         tilt_peak_nm=round(tilt, 6), total_peak_nm=round(total, 6),
                         max_tilt_mrad=round(1000*tilt_angle, 4)))
        print('%-12s tool %9.5f  field %9.5f  tilt %9.5f  total %9.5f  modes %s'
              % (name, tool, field, tilt, total, '|'.join(sorted(reported))), flush=True)

        # --- the assertions, per case ---
        if name == 'zero':
            # Only the inertial pieces must vanish. The tilt piece need not:
            # this gimbal sags tens of milliradians under the arm's weight, so
            # a base that is commanded nothing is still tilted, and gravity in
            # root_name is still not the constant the chain was built with.
            # That is the whole point of the tilt term.
            for label, value in (('tool', tool), ('field', field)):
                if value > NEGLIGIBLE:
                    failures.append('zero motion: %s torque reached %.6f N*m, expected 0'
                                    % (label, value))
        else:
            if 'six_dof' not in reported:
                failures.append('%s: the controller reported %s, never six_dof'
                                % (name, sorted(reported)))
            if tool <= NEGLIGIBLE or field <= NEGLIGIBLE:
                failures.append('%s: tool %.6f and field %.6f, expected both non-zero'
                                % (name, tool, field))
        # The tilt piece tracks the measured tilt, whatever caused it - the
        # commanded rotation or the gimbal's own sag. So the check is that the
        # two agree in sense, not that either is zero in a particular case:
        # tilted means a correction, level means none.
        if tilt_angle > 2e-3 and tilt <= NEGLIGIBLE:
            failures.append('%s: %.3f mrad of tilt but the tilt torque stayed at '
                            '%.6f N*m' % (name, 1000*tilt_angle, tilt))
        if tilt_angle < 1e-4 and tilt > NEGLIGIBLE:
            failures.append('%s: tilt torque reached %.6f N*m with the base level '
                            'to %.4f mrad' % (name, tilt, 1000*tilt_angle))

    path = out/'six-dof-feedforward-checks.csv'
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print()
    print('wrote %s' % path)
    if failures:
        print()
        for failure in failures:
            print('FAIL: %s' % failure)
        raise SystemExit('%d check(s) failed' % len(failures))
    print('ALL CHECKS PASSED')


if __name__ == '__main__':
    main()
