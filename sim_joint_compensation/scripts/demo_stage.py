#!/usr/bin/env python3
"""Drive the arm from wherever it is to the working pose of the rocking
experiments, then exit. ~enable also switches the compensation on, and ~start
sets the base going."""

import rospy
from std_srvs.srv import SetBool, Trigger

from sim_joint_compensation.staging import Arm, pose_angles, robot_chain


def main():
    rospy.init_node("demo_stage")
    turn = float(rospy.get_param("~turn_rad", 0.0))
    # The gantry has to hold the base first.
    rospy.wait_for_service("/realistic_base_motion/start")
    Arm().move(pose_angles(robot_chain(), "turn" if turn else "working", turn))
    if rospy.get_param("~enable", False):
        rospy.wait_for_service("/joint_compensator/enable")
        rospy.sleep(1.0)
        answer = rospy.ServiceProxy("/joint_compensator/enable", SetBool)(True)
        assert answer.success, answer.message
    if rospy.get_param("~start", False):
        rospy.sleep(1.0)
        rospy.ServiceProxy("/realistic_base_motion/start", Trigger)()


if __name__ == "__main__":
    main()
