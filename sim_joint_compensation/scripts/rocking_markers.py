#!/usr/bin/env python3
"""The world-fixed target and the tool's trail, for the rocking demo.

The target is put where the tool is when the base starts to move: a small ball
with a cross, as a static picture in Gazebo and as a marker in RViz. The trail
is RViz only. The point shown is between the fingertips, 0.16 m from ee_link.
"""

from collections import deque

from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Point, Pose
from nav_msgs.msg import Odometry
import numpy as np
import rospy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from sim_joint_compensation.kinematics import quaternion_matrix

FINGERTIPS = np.array([0.16, 0.0, 0.0])
FRAME = "gazebo_world"


def target_sdf(size=1.0):
    """Ball and cross; no collision, no gravity, never moves."""
    def visual(name, shape, colour, pose="0 0 0 0 0 0"):
        return ('<visual name="%s"><pose>%s</pose><cast_shadows>false</cast_shadows><geometry>%s</geometry>'
                '<material><ambient>%s 1</ambient><diffuse>%s 1</diffuse><emissive>%s 1</emissive></material>'
                '</visual>' % (name, pose, shape, colour, colour, colour))
    rod = "<cylinder><radius>%.5f</radius><length>%.4f</length></cylinder>" % (0.0014 * size, 0.09 * size)
    red, dark = "0.90 0.10 0.08", "0.75 0.05 0.05"
    return ('<?xml version="1.0"?><sdf version="1.6"><model name="rocking_target"><static>true</static>'
            '<link name="target">%s</link></model></sdf>' % "".join((
                visual("ball", "<sphere><radius>%.4f</radius></sphere>" % (0.0085 * size), red),
                visual("x", rod, dark, "0 0 0 0 1.570796 0"),
                visual("y", rod, dark, "0 0 0 1.570796 0 0"),
                visual("z", rod, dark))))


class Node:
    def __init__(self):
        self.tip, self.target = None, None
        self.trail = deque(maxlen=int(rospy.get_param("~trail_points", 400)))
        self.out = rospy.Publisher("~markers", MarkerArray, queue_size=1, latch=True)
        rospy.Subscriber("/ee_pose_ground_truth", Odometry, self.on_tool, queue_size=5)
        rospy.Subscriber("/realistic_base_motion/status", String, self.on_motion, queue_size=2)

    def on_tool(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.tip = np.array([p.x, p.y, p.z]) + quaternion_matrix(q.x, q.y, q.z, q.w) @ FINGERTIPS
        if self.target is not None:
            self.trail.append(self.tip)

    def on_motion(self, m):
        if m.data != "running" or self.tip is None or self.target is not None:
            return
        self.target = self.tip.copy()
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = self.target
        pose.orientation.w = 1.0
        rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)("rocking_target")
        rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)(
            "rocking_target", target_sdf(), "", pose, "world")

    def marker(self, number, kind, scale, colour):
        m = Marker(ns="rocking", id=number, type=kind, action=Marker.ADD)
        m.header.frame_id = FRAME
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color = ColorRGBA(*colour)
        return m

    def publish(self):
        if self.target is None:
            return
        ball = self.marker(0, Marker.SPHERE, (0.018, 0.018, 0.018), (0.9, 0.1, 0.08, 1))
        ball.pose.position = Point(*self.target)
        cross = self.marker(1, Marker.LINE_LIST, (0.003, 0, 0), (0.75, 0.05, 0.05, 1))
        for axis in 0.05 * np.eye(3):
            cross.points += [Point(*(self.target - axis)), Point(*(self.target + axis))]
        trail = self.marker(2, Marker.LINE_STRIP, (0.004, 0, 0), (0.05, 0.45, 0.9, 1))
        trail.points = [Point(*p) for p in list(self.trail)]
        self.out.publish(MarkerArray([ball, cross] + ([trail] if len(trail.points) > 1 else [])))


if __name__ == "__main__":
    rospy.init_node("rocking_markers")
    node, rate = Node(), rospy.Rate(20)
    while not rospy.is_shutdown():
        node.publish()
        try:
            rate.sleep()
        except rospy.ROSInterruptException:
            break
