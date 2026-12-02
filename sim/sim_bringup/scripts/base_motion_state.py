#!/usr/bin/env python3
"""Publish time-aligned, world-frame motion at the arm's base_link origin."""

import math

import rospy
from nav_msgs.msg import Odometry
from sim_bringup.msg import BaseMotionState


def components(vector):
    return vector.x, vector.y, vector.z


class BaseMotionPublisher:
    def __init__(self):
        self.previous = None
        self.max_interval = rospy.Duration.from_sec(rospy.get_param('~max_interval', 0.050))
        self.publisher = rospy.Publisher('/gantry/base_motion_state', BaseMotionState, queue_size=1)
        self.subscriber = rospy.Subscriber('/base_pose_ground_truth', Odometry, self.receive,
                                           queue_size=10, tcp_nodelay=True)

    def receive(self, odometry):
        if (odometry.header.frame_id.lstrip('/') != 'world'
                or odometry.child_frame_id.lstrip('/') != 'base_link'):
            rospy.logwarn_once('Expected world -> base_link odometry, received %s -> %s',
                               odometry.header.frame_id, odometry.child_frame_id)
            return
        stamp = odometry.header.stamp
        velocity = components(odometry.twist.twist.linear) + components(odometry.twist.twist.angular)
        if not all(map(math.isfinite, velocity)):
            return
        state = BaseMotionState(header=odometry.header, child_frame_id=odometry.child_frame_id,
                                pose=odometry.pose.pose, twist=odometry.twist.twist)
        if self.previous is not None:
            previous_stamp, previous_velocity = self.previous
            if stamp == previous_stamp:
                return
            step = stamp - previous_stamp
            if rospy.Duration() < step <= self.max_interval:
                acceleration = [(value - previous)/step.to_sec()
                                for value, previous in zip(velocity, previous_velocity)]
                state.acceleration.linear.x, state.acceleration.linear.y, state.acceleration.linear.z = acceleration[:3]
                state.acceleration.angular.x, state.acceleration.angular.y, state.acceleration.angular.z = acceleration[3:]
                state.acceleration_valid = True
        self.previous = stamp, velocity
        self.publisher.publish(state)


if __name__ == '__main__':
    rospy.init_node('gantry_base_motion_state')
    publisher = BaseMotionPublisher()
    rospy.spin()
