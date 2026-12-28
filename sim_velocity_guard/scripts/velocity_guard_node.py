#!/usr/bin/env python3
"""Sits between a node that commands a Cartesian velocity and the original
Cartesian velocity controller, which has no timeout and no limits of its own.
See the repository's README, section 4.3."""

import threading

import numpy as np
import rospy
from controller_manager_msgs.srv import SwitchController, SwitchControllerRequest
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, SetBoolResponse

from sim_joint_compensation.kinematics import Chain
from sim_velocity_guard.guard import Fault, VelocityGuard


class Node:
    def __init__(self):
        settings = rospy.get_param("~")
        self.joints = settings["joints"]
        self.rate_hz = float(settings["rate_hz"])
        self.controller = settings["controller"]
        self.hold_controller = settings.get("hold_controller", "")
        self.core = VelocityGuard(Chain(rospy.get_param("robot_description"), settings["root_link"],
                                        settings["tip_link"], self.joints), settings)
        self.lock = threading.Lock()
        self.enabled = False
        self.command = self.joint_state = None      # (time received, values)
        self.output = rospy.Publisher("~output", Twist, queue_size=1)
        self.status = rospy.Publisher("~status", String, queue_size=1, latch=True)
        rospy.Subscriber("~command", Twist, self.on_command, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber("~joint_states", JointState, self.on_joints, queue_size=1, tcp_nodelay=True)
        self.switch = rospy.ServiceProxy("/controller_manager/switch_controller", SwitchController)
        rospy.Service("~enable", SetBool, self.on_enable)
        # Set while enabled, so a guard that died and was restarted knows it.
        if rospy.get_param("~was_enabled", False):
            self.trip("restarted while enabled")
        else:
            self.report("disabled")

    def report(self, text):
        self.status.publish(text)
        (rospy.logerr if text.startswith("fault") else rospy.loginfo)("velocity guard: %s", text)

    def on_command(self, m):
        self.command = (rospy.get_time(), np.array([m.linear.x, m.linear.y, m.linear.z,
                                                    m.angular.x, m.angular.y, m.angular.z]))

    def on_joints(self, m):
        by_name = dict(zip(m.name, m.position))
        if all(name in by_name for name in self.joints):
            self.joint_state = (rospy.get_time(), np.array([by_name[n] for n in self.joints]))

    def check(self):
        command, joints = self.command, self.joint_state
        if command is None:
            raise Fault("no velocity command yet")
        if joints is None:
            raise Fault("no joint state yet")
        now = rospy.get_time()
        return self.core.filter(command[1], now - command[0], joints[1], now - joints[0])

    def on_enable(self, request):
        with self.lock:
            if request.data and not self.enabled:
                try:
                    self.check()
                except Fault as fault:
                    return SetBoolResponse(False, str(fault))
            rospy.set_param("~was_enabled", request.data)
            self.enabled = request.data
            self.report("enabled" if request.data else "disabled")
            return SetBoolResponse(True, "")

    def publish(self, v):
        out = Twist()
        out.linear.x, out.linear.y, out.linear.z = v[:3]
        out.angular.x, out.angular.y, out.angular.z = v[3:]
        self.output.publish(out)

    def trip(self, reason):
        """Stop, and stay stopped until the next enable."""
        self.enabled = False
        self.publish(np.zeros(6))
        self.report("fault: %s" % reason)
        # In a thread, so that zeros keep going out meanwhile.
        threading.Thread(target=self.hand_over, daemon=True).start()

    def hand_over(self):
        """Give the joints to a controller that holds a position."""
        rospy.set_param("~was_enabled", False)
        if not self.hold_controller:
            return
        try:
            answer = self.switch(start_controllers=[self.hold_controller],
                                 stop_controllers=[self.controller],
                                 strictness=SwitchControllerRequest.STRICT,
                                 start_asap=False, timeout=1.0)
            if not answer.ok:
                rospy.logerr("velocity guard: could not switch to %s; the velocity command stays zero",
                             self.hold_controller)
        except rospy.ServiceException as error:
            rospy.logerr("velocity guard: switching failed, the velocity command stays zero: %s", error)

    def spin(self):
        rate = rospy.Rate(self.rate_hz, reset=True)
        while not rospy.is_shutdown():
            with self.lock:
                velocity = np.zeros(6)
                if self.enabled:
                    try:
                        velocity, scale = self.check()
                        if scale < 1.0:
                            rospy.logwarn_throttle(1.0, "velocity guard: command scaled to %.0f %%"
                                                   % (100 * scale))
                    except Fault as fault:
                        self.trip(fault)
                self.publish(velocity)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break


if __name__ == "__main__":
    rospy.init_node("velocity_guard")
    Node().spin()
