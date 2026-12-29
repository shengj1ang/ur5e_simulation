#!/usr/bin/env python3
"""Rock the simulated base the way the real tracked base rocks while turning.

Drives the six-axis gantry (six_dof_gantry:=true): translation velocities to
gantry_velocity_controller and [yaw, pitch, roll] to gantry_attitude_controller.
Holds the base at rest until ~start is called, or at once with autostart.

The translations are velocity commands, so a slow position loop on
/joint_states keeps them from drifting away from the intended path.
"""

import numpy as np
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from std_srvs.srv import Trigger, TriggerResponse

from sim_joint_compensation import rocking

AXES = ("x_joint", "y_joint", "z_joint")


class Node:
    def __init__(self):
        config = rospy.get_param("~")
        self.motion = rocking.load(config, float(config.get("scale", 1.0)))
        self.position, self.velocity, self.attitude = self.motion.gantry(config["gimbal_below_base_m"])
        self.gain = float(config.get("position_gain_1_s", 2.0))
        self.repeat = bool(config.get("repeat", False))
        self.start_time = None
        self.measured = None
        if config.get("write_csv"):
            self.motion.write(config["write_csv"])
        self.translate = rospy.Publisher("/gantry_velocity_controller/command", Float64MultiArray, queue_size=1)
        self.rotate = rospy.Publisher("/gantry_attitude_controller/command", Float64MultiArray, queue_size=1)
        self.status = rospy.Publisher("~status", String, queue_size=1, latch=True)
        self.started = rospy.Publisher("~start_time", Float64, queue_size=1, latch=True)
        rospy.Subscriber("/joint_states", JointState, self.on_joints, queue_size=1, tcp_nodelay=True)
        rospy.Service("~start", Trigger, self.on_start)
        rospy.Service("~stop", Trigger, self.on_stop)
        self.status.publish("ready")
        if config.get("autostart", False):
            self.begin()

    def on_joints(self, m):
        by_name = dict(zip(m.name, m.position))
        if all(name in by_name for name in AXES):
            self.measured = (m.header.stamp.to_sec(), np.array([by_name[name] for name in AXES]))

    def begin(self):
        self.start_time = rospy.get_time() + 0.1
        self.started.publish(self.start_time)
        self.status.publish("running")

    def on_start(self, _):
        self.begin()
        return TriggerResponse(True, "%.6f" % self.start_time)

    def on_stop(self, _):
        self.start_time = None
        self.status.publish("ready")
        return TriggerResponse(True, "")

    def at(self, table, now):
        s = 0.0 if self.start_time is None else now - self.start_time
        return np.array([np.interp(s, self.motion.t, column) for column in table.T])

    def cycle(self):
        now = rospy.get_time()
        velocity = np.zeros(3)
        if self.start_time is not None:
            s = now - self.start_time
            if 0.0 <= s <= self.motion.duration:
                velocity = self.at(self.velocity, now)
            elif s > self.motion.duration + 0.5:
                if self.repeat:
                    self.begin()
                else:
                    self.status.publish("done")
                    self.start_time, self.position = None, self.position[-1:].repeat(len(self.position), 0)
                    self.attitude = self.attitude[-1:].repeat(len(self.attitude), 0)
        measured = self.measured
        if measured is not None and now - measured[0] < 0.2:
            velocity = velocity + self.gain * (self.at(self.position, measured[0]) - measured[1])
        self.translate.publish(Float64MultiArray(data=velocity.tolist()))
        self.rotate.publish(Float64MultiArray(data=self.at(self.attitude, now).tolist()))

    def spin(self):
        rate = rospy.Rate(200, reset=True)
        while not rospy.is_shutdown():
            self.cycle()
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break
        self.translate.publish(Float64MultiArray(data=[0.0] * 3))


if __name__ == "__main__":
    rospy.init_node("realistic_base_motion")
    Node().spin()
