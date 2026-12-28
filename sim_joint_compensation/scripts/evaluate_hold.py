#!/usr/bin/env python3
"""Shake the simulated gantry along Y and score how still the tool stays.

    roslaunch sim_joint_compensation sim_test.launch
    evaluate_hold.py <out dir> --methods locked,extrapolate:0.02,base_forward:0.02

Methods
  locked               the trajectory controller holds the joints; the tool
                       rides with the base. What the disturbance is worth.
  pid                  the original sim_pid_control on the original Cartesian
                       controller. Needs sim_test.launch joint_pid_gains:=false.
  <predictor>:<lead>   the joint compensator, lead in seconds.
  crash:<lead>         kills the node with SIGKILL mid-disturbance and reports
                       how far the joints move afterwards.
"""

import argparse
import csv
import os
from pathlib import Path
import signal
import subprocess
import threading
from xmlrpc.client import ServerProxy

import actionlib
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import numpy as np
import rosgraph
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
POSE = [0.0, -1.57, 1.57, 0.0, 1.57, 1.57]          # the SRDF "init" pose
TRAJECTORY = "arm_joint_controller"
CARTESIAN = "sim_cartesian_velocity_controller_sim"
RATE = 50.0
PRE, POST = 3.0, 1.5


def waveforms():
    """Velocity of the base along Y, m/s."""
    t = np.arange(0.0, 8.0, 1.0 / RATE)
    ramp = np.clip(np.minimum(t, t[-1] - t), 0.0, 1.0)
    ramp = 0.5 - 0.5 * np.cos(np.pi * ramp)

    def tone(hz, amplitude, phase=0.0):
        return amplitude * 2 * np.pi * hz * np.sin(2 * np.pi * hz * t + phase)
    phases = np.random.RandomState(20261228).uniform(0, 2 * np.pi, 4)
    mixed = sum(tone(hz, a, p) for hz, a, p in
                zip((0.7, 1.3, 2.1, 3.7), (0.015, 0.010, 0.006, 0.002), phases))
    return {"zero": 0.0 * t, "tone_1hz": ramp * tone(1.0, 0.030),
            "tone_3hz": ramp * tone(3.0, 0.010), "mixed": ramp * mixed}


class Recorder:
    def __init__(self):
        self.tool, self.base, self.joints, self.faults = [], [], [], []
        self.lock = threading.Lock()
        rospy.Subscriber("/ee_pose_ground_truth", Odometry, self.on_tool, queue_size=50)
        rospy.Subscriber("/base_pose_ground_truth", Odometry, self.on_base, queue_size=50)
        rospy.Subscriber("/joint_states", JointState, self.on_joints, queue_size=50)
        rospy.Subscriber("/joint_compensator/status", String, self.on_status, queue_size=5)

    def on_tool(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.tool.append((m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def on_base(self, m):
        self.base.append((m.header.stamp.to_sec(), m.pose.pose.position.y))

    def on_joints(self, m):
        by_name = dict(zip(m.name, m.position))
        self.joints.append((m.header.stamp.to_sec(),) + tuple(by_name[j] for j in JOINTS))

    def on_status(self, m):
        if m.data.startswith("fault"):
            self.faults.append(m.data)


def node_pid(name):
    uri = rosgraph.Master("/evaluate_hold").lookupNode(name)
    return ServerProxy(uri).getPid("/evaluate_hold")[2]


def between(rows, begin, end):
    rows = np.array(rows)
    return rows[(rows[:, 0] >= begin) & (rows[:, 0] <= end)]


class Bench:
    def __init__(self, out):
        self.out = out
        self.recorder = Recorder()
        self.gantry = rospy.Publisher("/gantry_velocity_controller/command",
                                      Float64MultiArray, queue_size=1)
        self.hold = rospy.Publisher("/now_equilibrium", PoseStamped, queue_size=1, latch=True)
        rospy.wait_for_service("/controller_manager/switch_controller", 120)
        self.switch = rospy.ServiceProxy("/controller_manager/switch_controller", SwitchController)
        self.client = actionlib.SimpleActionClient("/%s/follow_joint_trajectory" % TRAJECTORY,
                                                   FollowJointTrajectoryAction)
        assert self.client.wait_for_server(rospy.Duration(90)), "no trajectory controller"
        while self.gantry.get_num_connections() == 0 and not rospy.is_shutdown():
            rospy.sleep(0.1)
        self.child = None

    def drive(self, value):
        self.gantry.publish(Float64MultiArray(data=[0.0, float(value), 0.0, 0.0]))

    def to_pose(self):
        goal = FollowJointTrajectoryGoal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [JointTrajectoryPoint(positions=POSE,
                                                       time_from_start=rospy.Duration(4.0))]
        goal.goal_time_tolerance = rospy.Duration(3.0)
        self.client.send_goal(goal)
        assert self.client.wait_for_result(rospy.Duration(20)), "arm did not reach the start pose"
        rospy.sleep(1.5)

    def start(self, method):
        self.to_pose()
        name, _, lead = method.partition(":")
        if name == "locked":
            return
        if name == "pid":
            self.launch("sim_pid_control", "pid_controller.launch")
            rospy.wait_for_message("/check", rospy.AnyMsg, timeout=60)
            rospy.sleep(2.0)
            assert self.switch([CARTESIAN], [TRAJECTORY], 2, False, 5.0).ok, "switch refused"
            state = rospy.wait_for_message("/%s/ee_state" % CARTESIAN, Odometry, timeout=20)
            target = PoseStamped(header=state.header, pose=state.pose.pose)
            target.header.frame_id = "pid"      # what makes the node start regulating
            self.hold.publish(target)
        else:
            predictor = "extrapolate" if name == "crash" else name
            self.launch("sim_joint_compensation", "joint_compensation.launch",
                        "predictor:=" + predictor, "lead_s:=" + lead)
            rospy.wait_for_service("/joint_compensator/enable", 30)
            rospy.sleep(3.0)                    # fill the predictor's window
            answer = rospy.ServiceProxy("/joint_compensator/enable", SetBool)(True)
            assert answer.success, answer.message
        rospy.sleep(2.0)

    def launch(self, *arguments):
        log = (self.out / "nodes.log").open("a")
        self.child = subprocess.Popen(["roslaunch"] + list(arguments), stdout=log, stderr=log)

    def stop(self, method):
        if method == "pid":
            self.switch([TRAJECTORY], [CARTESIAN], 2, False, 5.0)
        if self.child:
            self.child.send_signal(signal.SIGINT)
            self.child.wait()
            self.child = None

    def trial(self, method, wave, velocity):
        begin = rospy.get_time() + PRE
        end = begin + len(velocity) / RATE
        killed = None
        rate = rospy.Rate(RATE)
        while not rospy.is_shutdown():
            now = rospy.get_time()
            if now > end + POST:
                break
            index = int((now - begin) * RATE)
            self.drive(velocity[index] if 0 <= index < len(velocity) else 0.0)
            if method.startswith("crash") and killed is None and now > begin + 3.3:
                os.kill(node_pid("/joint_compensator"), signal.SIGKILL)
                killed = rospy.get_time()
            rate.sleep()
        rest = between(self.recorder.tool, begin - 1.0, begin)
        tool = between(self.recorder.tool, begin, end)
        base = between(self.recorder.base, begin, end)
        error = 1000 * np.linalg.norm(tool[:, 1:4] - rest[:, 1:4].mean(axis=0), axis=1)
        dots = np.clip(np.abs(tool[:, 4:] @ rest[-1, 4:]), 0, 1)
        row = dict(method=method, wave=wave,
                   rms_mm=float(np.sqrt(np.mean(error ** 2))), max_mm=float(error.max()),
                   rot_rms_deg=float(np.degrees(np.sqrt(np.mean((2 * np.arccos(dots)) ** 2)))),
                   base_travel_mm=float(1000 * np.ptp(base[:, 1])),
                   pre_roll_drift_mm=float(1000 * np.linalg.norm(rest[-1, 1:4] - rest[0, 1:4])),
                   joint_travel_after_kill_rad="", faults="; ".join(self.recorder.faults))
        if killed:
            # Leave the arm two cycles to finish the point it already had.
            after = between(self.recorder.joints, killed + 0.04, end + POST)
            row["joint_travel_after_kill_rad"] = float(np.max(np.ptp(after[:, 1:], axis=0)))
        self.recorder.faults = []
        label = "%s__%s" % (method.replace(":", "_"), wave)
        np.savetxt(self.out / (label + ".csv"), tool, delimiter=",",
                   header="t,x,y,z,qx,qy,qz,qw", comments="")
        return row


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", type=Path)
    parser.add_argument("--methods", default="locked,extrapolate:0.02,base_forward:0.02")
    parser.add_argument("--waves", default="zero,tone_1hz,tone_3hz,mixed")
    parser.add_argument("--repeats", type=int, default=1)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rospy.init_node("evaluate_hold")
    bench = Bench(args.out)
    catalogue = waveforms()
    rows = []
    for repeat in range(args.repeats):
        methods = args.methods.split(",")
        for method in methods[repeat % len(methods):] + methods[:repeat % len(methods)]:
            bench.start(method)
            try:
                for wave in args.waves.split(","):
                    row = dict(bench.trial(method, wave, catalogue[wave]), repeat=repeat)
                    rows.append(row)
                    print("%-20s %-9s rms %7.3f  max %7.3f mm  rot %6.3f deg  base %6.1f mm  drift %6.3f %s %s"
                          % (method, wave, row["rms_mm"], row["max_mm"], row["rot_rms_deg"],
                             row["base_travel_mm"], row["pre_roll_drift_mm"],
                             row["joint_travel_after_kill_rad"], row["faults"]), flush=True)
                    with (args.out / "trials.csv").open("w", newline="") as stream:
                        writer = csv.DictWriter(stream, fieldnames=list(row))
                        writer.writeheader()
                        writer.writerows(rows)
                    if method.startswith("crash"):
                        break
            finally:
                bench.drive(0.0)
                bench.stop(method)
    print("DONE")


if __name__ == "__main__":
    main()
