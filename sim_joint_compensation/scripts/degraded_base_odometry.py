#!/usr/bin/env python3
"""Republish the simulator's base odometry with the faults of the real relay;
see sim_joint_compensation.degrade. Pose and twist are both in world."""

import threading

import numpy as np
import rospy
from nav_msgs.msg import Odometry

from sim_joint_compensation.degrade import Relay
from sim_joint_compensation.estimators import euler
from sim_joint_compensation.kinematics import quaternion_matrix


def quaternion(rotation):
    """x, y, z, w from intrinsic Z-Y-X angles."""
    (cr, cp, cy), (sr, sp, sy) = (f(0.5 * euler(rotation)) for f in (np.cos, np.sin))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class Node:
    def __init__(self):
        self.relay = Relay(rospy.get_param("~"), int(rospy.get_param("~seed", 1)))
        self.lock = threading.Lock()
        self.out = rospy.Publisher("~odom", Odometry, queue_size=50)
        rospy.Subscriber("/base_pose_ground_truth", Odometry, self.on_base, queue_size=50,
                         tcp_nodelay=True)

    def on_base(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        with self.lock:
            self.relay.push(m.header.stamp.to_sec(), np.array([p.x, p.y, p.z]),
                            quaternion_matrix(q.x, q.y, q.z, q.w))

    def spin(self):
        while not rospy.is_shutdown():
            now = rospy.get_time()
            with self.lock:
                frames, due = self.relay.pop(now), self.relay.next_due()
            for stamp, position, rotation, linear, angular in frames:
                m = Odometry()
                m.header.stamp = rospy.Time.from_sec(stamp)
                m.header.frame_id = "world"
                (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z) = position
                o = m.pose.pose.orientation
                o.x, o.y, o.z, o.w = quaternion(rotation)
                v, w = m.twist.twist.linear, m.twist.twist.angular
                v.x, v.y, v.z = linear
                w.x, w.y, w.z = angular
                self.out.publish(m)
            try:
                rospy.sleep(min(max(due - now, 0.0005), 0.002) if due else 0.001)
            except rospy.ROSInterruptException:
                break


if __name__ == "__main__":
    rospy.init_node("degraded_base_odometry")
    Node().spin()
