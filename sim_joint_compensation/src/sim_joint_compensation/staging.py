"""Moving the arm to a starting pose through the stock trajectory controller."""

import actionlib
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
import numpy as np
import rospy
from trajectory_msgs.msg import JointTrajectoryPoint

from sim_joint_compensation import working_pose
from sim_joint_compensation.kinematics import Chain

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
INIT = [0.0, -1.57, 1.57, 0.0, 1.57, 1.57]          # the SRDF "init" pose
SIGMA_MIN = 0.05


def robot_chain():
    return Chain(rospy.get_param("robot_description"), "base_link", "ee_link", JOINTS)


def pose_angles(chain, name, turn_rad=0.0):
    """Joint angles of a named pose, checked with forward kinematics."""
    if name == "init":
        return np.array(INIT)
    wanted = np.array(working_pose.turning_start(turn_rad) if name == "turn" else
                      working_pose.PARKED if name == "parked" else working_pose.WORKING)
    q = working_pose.solve(chain, wanted)
    if working_pose.conditioning(chain, q) < SIGMA_MIN:
        wanted = np.array([0.60, 0.0, wanted[2]])
        rospy.logwarn("too close to a singularity; using a reach of 0.60 m instead")
        q = working_pose.solve(chain, wanted)
    missed = np.linalg.norm(chain.solve(q)[1] - wanted)
    assert missed < 1e-3, "forward kinematics misses the pose by %.4f m" % missed
    rospy.loginfo("pose %s: q = %s rad, tool0 at %s m in base_link, sigma_min %.3f", name,
                  np.round(q, 4).tolist(), np.round(wanted, 3).tolist(),
                  working_pose.conditioning(chain, q))
    return q


class Arm:
    def __init__(self, controller="arm_joint_controller"):
        self.client = actionlib.SimpleActionClient("/%s/follow_joint_trajectory" % controller,
                                                   FollowJointTrajectoryAction)
        assert self.client.wait_for_server(rospy.Duration(120)), "no trajectory controller"

    def move(self, q, seconds=4.0):
        goal = FollowJointTrajectoryGoal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [JointTrajectoryPoint(positions=list(q),
                                                       time_from_start=rospy.Duration(seconds))]
        goal.goal_time_tolerance = rospy.Duration(3.0)
        self.client.send_goal(goal)
        assert self.client.wait_for_result(rospy.Duration(seconds + 16.0)), "the arm did not arrive"
        rospy.sleep(1.5)
