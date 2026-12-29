#!/usr/bin/env python3
"""ROS wrapper around JointCompensator. See the package README section in the
repository's README for the interface."""

import threading

import numpy as np
import rospy
from control_msgs.msg import JointTrajectoryControllerState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, SetBoolResponse
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sim_joint_compensation.compensator import BaseSample, Fault, JointCompensator
from sim_joint_compensation.estimators import ESTIMATORS, SampleClock, mount
from sim_joint_compensation.kinematics import Chain, quaternion_matrix
from sim_joint_compensation.predictors import PREDICTORS
from sim_joint_compensation.rocking import matrices


class Node:
    def __init__(self):
        settings = rospy.get_param("~")
        self.joints = settings["joints"]
        self.rate_hz = float(settings["rate_hz"])
        chain = Chain(rospy.get_param("robot_description"), settings["root_link"],
                      settings["tip_link"], self.joints)
        predictor = PREDICTORS[settings["predictor"]](self.rate_hz, settings.get("model"))
        self.core = JointCompensator(chain, predictor, settings)
        self.twist_in_world = settings["base_twist_frame"] == "world"
        # Everything below is off unless the parameters ask for it.
        kind = settings.get("estimator", "none")
        if settings["predictor"] == "oscillator" and kind != "oscillator":
            raise ValueError("predictor oscillator needs estimator oscillator")
        self.estimator = None if kind == "none" else ESTIMATORS[kind](settings["estimators"][kind])
        clock = settings.get("sample_clock", {})
        self.clock = (SampleClock(clock["period_s"], clock["delay_s"])
                      if clock.get("enabled", False) else None)
        offset = np.array(settings.get("mount_xyz_m", [0.0] * 3), dtype=float)
        angles = np.array(settings.get("mount_rpy_rad", [0.0] * 3), dtype=float)
        self.mount = (offset, matrices(*angles)) if np.any(offset) or np.any(angles) else None
        self.send_velocity = bool(settings.get("send_velocity", False))
        self.lock = threading.Lock()
        self.base = self.joint_state = self.controller = None
        self.last_now = 0.0

        self.command = rospy.Publisher("~command", JointTrajectory, queue_size=1)
        self.nominal = rospy.Publisher("~nominal", JointState, queue_size=1)
        self.residual = rospy.Publisher("~residual", JointState, queue_size=1)
        self.status = rospy.Publisher("~status", String, queue_size=1, latch=True)
        rospy.Subscriber("~base_odom", Odometry, self.on_base, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber("~joint_states", JointState, self.on_joints, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber("~controller_state", JointTrajectoryControllerState,
                         self.on_controller, queue_size=1)
        rospy.Service("~enable", SetBool, self.on_enable)
        self.report("disabled")

    def report(self, text):
        self.status.publish(text)
        rospy.loginfo("joint compensation: %s", text)

    def on_base(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        rotation = quaternion_matrix(q.x, q.y, q.z, q.w)
        linear, angular = np.array([v.x, v.y, v.z]), np.array([w.x, w.y, w.z])
        if not self.twist_in_world:
            linear, angular = rotation @ linear, rotation @ angular
        stamp, position = msg.header.stamp.to_sec(), np.array([p.x, p.y, p.z])
        if self.mount:
            position, rotation, linear, angular = mount(position, rotation, linear, angular,
                                                        *self.mount)
        taken = self.clock(stamp) if self.clock else stamp
        if self.estimator:
            self.base = self.estimator.update(taken, stamp, position, rotation)
        else:
            self.base = BaseSample(taken, position, rotation, linear, angular, stamp)

    def on_joints(self, msg):
        by_name = dict(zip(msg.name, msg.position))
        if all(name in by_name for name in self.joints):
            self.joint_state = (msg.header.stamp.to_sec(),
                                np.array([by_name[name] for name in self.joints]))

    def on_controller(self, msg):
        by_name = dict(zip(msg.joint_names, msg.desired.positions))
        if all(name in by_name for name in self.joints):
            self.controller = (msg.header.stamp.to_sec(),
                               np.array([by_name[name] for name in self.joints]))

    def on_enable(self, request):
        with self.lock:
            if not request.data:
                self.core.disable()
                self.report("disabled")
                return SetBoolResponse(True, "disabled")
            if self.core.active:
                return SetBoolResponse(True, "already enabled")
            now = rospy.get_time()
            for name, sample, limit in (
                    ("base", self.base and self.base.received, self.core.stale),
                    ("joint", self.joint_state and self.joint_state[0], self.core.stale),
                    ("controller", self.controller and self.controller[0], 0.5)):
                if sample is None or now - sample > limit:
                    return SetBoolResponse(False, "no fresh %s state" % name)
            if not self.command.get_num_connections():
                return SetBoolResponse(False, "no trajectory controller is listening")
            try:
                self.core.enable(self.base, self.joint_state[1], self.controller[1])
            except Fault as fault:
                return SetBoolResponse(False, str(fault))
            self.report("enabled")
            return SetBoolResponse(True, "enabled")

    def cycle(self):
        now = rospy.get_time()
        base, joint_state = self.base, self.joint_state
        if base is None or joint_state is None:
            return
        if now - self.last_now > 1.5 * self.core.period or now < self.last_now:
            # A gap would put samples in the window at the wrong age.
            self.core.history.clear()
        self.last_now = now
        self.core.observe(base, joint_state[1])
        if not self.core.active:
            return
        try:
            command = self.core.step(now, base, joint_state[1], joint_state[0])
        except Fault as fault:
            # Latched. Resuming by itself after a dropout would throw the arm
            # at wherever the base has got to in the meantime.
            self.core.disable()
            self.report("fault: %s" % fault)
            return
        self.publish(command)

    def publish(self, command):
        # One point, and a stamp of zero: the controller starts now and
        # interpolates. If this node dies, that one point is the end of the
        # trajectory and the controller holds it. With a velocity the
        # interpolation is a cubic, so the speed no longer jumps every period.
        out = JointTrajectory(joint_names=self.joints)
        point = JointTrajectoryPoint(positions=command.tolist(),
                                     time_from_start=rospy.Duration(self.core.period))
        if self.send_velocity:
            point.velocities = self.core.command_velocity().tolist()
        out.points = [point]
        self.command.publish(out)
        for publisher, values in ((self.nominal, self.core.q), (self.residual, self.core.residual)):
            message = JointState(name=self.joints, position=values.tolist())
            message.header.stamp = rospy.Time.now()
            publisher.publish(message)

    def spin(self):
        rate = rospy.Rate(self.rate_hz, reset=True)
        while not rospy.is_shutdown():
            with self.lock:
                self.cycle()
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break


if __name__ == "__main__":
    rospy.init_node("joint_compensator")
    Node().spin()
