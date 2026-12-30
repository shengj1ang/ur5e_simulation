#!/usr/bin/env python3
"""Score how still the tool stays while the base rocks like the real one.

    roslaunch sim_joint_compensation rocking_sim.launch
    evaluate_rocking.py <out dir> <cases.yaml> [--repeats 3]

The case file lists `seeds` (one per repeat) and `cases`, each with
  name       label
  motion     arguments for base_motion.launch, e.g. {degraded: true, delay_s: 0.02}
  method     arguments for joint_compensation.launch (extra_config, like
             motion's replay_csv, is relative to the case file), or null: the trajectory
             controller holds the joints and the tool rides with the base
  pose       working (default), parked, turn or init
Errors are of the tool in world against where it was in the second before the
base moved. See metrics() for the units.
"""

import argparse
import csv
import os
from pathlib import Path
import signal
import subprocess
import threading

from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import ListControllers, LoadController, SwitchController
from nav_msgs.msg import Odometry
import numpy as np
import rospy
from scipy import signal as dsp
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
import yaml

from sim_joint_compensation import staging
from sim_joint_compensation.estimators import euler
from sim_joint_compensation.kinematics import quaternion_matrix, rotation_log

REST = 2.0
HEADERS = {"tool": "t_s,x_m,y_m,z_m,qx,qy,qz,qw", "base": "t_s,x_m,y_m,z_m,qx,qy,qz,qw",
           "command": "t_s," + ",".join(j + "_rad" for j in staging.JOINTS)}


class Recorder:
    def __init__(self):
        self.rows = {name: [] for name in HEADERS}
        self.faults = []
        self.motion_status = ""
        self.lock = threading.Lock()
        rospy.Subscriber("/ee_pose_ground_truth", Odometry, self.pose, "tool", queue_size=100)
        rospy.Subscriber("/base_pose_ground_truth", Odometry, self.pose, "base", queue_size=200)
        rospy.Subscriber("/arm_joint_controller/state", JointTrajectoryControllerState,
                         self.command, queue_size=200)
        rospy.Subscriber("/joint_compensator/status", String, self.status, queue_size=5)
        rospy.Subscriber("/realistic_base_motion/status", String, self.motion, queue_size=5)

    def pose(self, m, name):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.rows[name].append((m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def command(self, m):
        self.rows["command"].append((m.header.stamp.to_sec(),) + tuple(m.desired.positions))

    def status(self, m):
        if m.data.startswith("fault"):
            self.faults.append(m.data)

    def motion(self, m):
        self.motion_status = m.data

    def clear(self):
        self.rows = {name: [] for name in HEADERS}
        self.faults = []


def between(rows, begin, end):
    rows = np.array(rows)
    rows = rows[(rows[:, 0] >= begin) & (rows[:, 0] <= end)]
    return rows[np.concatenate(([True], np.diff(rows[:, 0]) > 0))]


def metrics(rows, begin, end):
    """Tool error (mm), its rotation about the world axes (mrad), and how rough
    the joint set point is: acceleration RMS (rad/s^2) and speed RMS between 30
    and 60 Hz (mrad/s), both over all joints together."""
    rest, tool = between(rows["tool"], begin - 1.0, begin), between(rows["tool"], begin, end)
    error = 1e3 * (tool[:, 1:4] - rest[:, 1:4].mean(axis=0))
    still = quaternion_matrix(*rest[-1, 4:])
    turned = 1e3 * np.array([rotation_log(quaternion_matrix(*q) @ still.T) for q in tool[:, 4:]])
    size, rms = np.linalg.norm(error, axis=1), lambda v: float(np.sqrt(np.mean(np.square(v))))
    out = {"rms_mm": rms(size), "peak_mm": float(size.max())}
    for i, axis in enumerate("xyz"):
        out["rms_%s_mm" % axis] = rms(error[:, i])
        out["peak_%s_mm" % axis] = float(np.abs(error[:, i]).max())
    for i, axis in enumerate(("roll", "pitch", "yaw")):
        out["rms_%s_mrad" % axis] = rms(turned[:, i])
    first = tool[:, 0] < begin + 4.0
    out["peak_first_4s_mm"] = float(size[first].max())

    command, rate = between(rows["command"], begin, end), 250.0
    grid = np.arange(command[0, 0], command[-1, 0], 1.0 / rate)
    q = np.column_stack([np.interp(grid, command[:, 0], c) for c in command[:, 1:].T])
    speed = np.gradient(q, 1.0 / rate, axis=0)
    out["command_acceleration_rad_s2"] = rms(np.linalg.norm(np.gradient(speed, 1.0 / rate, axis=0), axis=1))
    fast = dsp.sosfiltfilt(dsp.butter(4, (30.0, 60.0), "bandpass", fs=rate, output="sos"), speed, axis=0)
    out["command_30_60hz_mrad_s"] = 1e3 * rms(np.linalg.norm(fast, axis=1))
    out["command_samples_per_s"] = len(command) / (end - begin)

    base = between(rows["base"], begin, end)
    out["base_x_std_mm"] = 1e3 * float(base[:, 1].std())
    pitch = np.array([euler(quaternion_matrix(*q))[1] for q in base[::10, 4:]])
    out["base_pitch_std_mrad"] = 1e3 * float(pitch.std())
    late = tool[:, 0] > end - 5.0
    out["tool_last_5s_std_mm"] = float(np.linalg.norm(error[late].std(axis=0)))
    return out


def ensure_controllers(seconds=60.0):
    """Their spawners now and then die while Gazebo loads. Without the gantry's
    the base stands still and every score is great, so check, and start what
    is missing."""
    wanted = {"joint_state_controller", "arm_joint_controller",
              "gantry_velocity_controller", "gantry_attitude_controller"}
    service = "/controller_manager/"
    listing = rospy.ServiceProxy(service + "list_controllers", ListControllers)
    listing.wait_for_service(seconds)
    for waited in range(int(seconds)):
        state = {c.name: c.state for c in listing().controller}
        missing = [name for name in wanted if state.get(name) != "running"]
        if not missing:
            return
        if waited >= 5:                         # not just slow
            for name in missing:
                if name not in state:
                    rospy.ServiceProxy(service + "load_controller", LoadController)(name)
            rospy.ServiceProxy(service + "switch_controller", SwitchController)(
                start_controllers=missing, stop_controllers=[], strictness=1)
        rospy.sleep(1.0)
    raise AssertionError("controllers not running: %s" % ", ".join(missing))


class Bench:
    def __init__(self, out, cases="."):
        self.out, self.cases = out, Path(cases)         # folders
        self.recorder = Recorder()
        ensure_controllers()
        self.arm = staging.Arm()
        self.chain = staging.robot_chain()
        self.children = []

    def launch(self, name, arguments):
        log = (self.out / "nodes.log").open("a")
        words = ["%s:=%s" % (k, str(v).lower() if isinstance(v, bool) else v)
                 for k, v in arguments.items()]
        self.children.append(subprocess.Popen(
            ["roslaunch", "sim_joint_compensation", name] + words, stdout=log, stderr=log))

    def stop(self):
        for child in self.children[::-1]:
            child.send_signal(signal.SIGINT)
        for child in self.children:
            child.wait()
        self.children = []
        # Private parameters outlive their node; the next trial must not see them.
        for node in ("/joint_compensator", "/realistic_base_motion", "/degraded_base_odometry"):
            if rospy.has_param(node):
                rospy.delete_param(node)

    def run(self, case, seed, label, before_start=None):
        method, motion = case.get("method"), dict(case.get("motion") or {}, seed=seed)
        if motion.get("replay_csv"):
            motion["replay_csv"] = (self.cases / motion["replay_csv"]).resolve()
        self.recorder.motion_status = ""
        try:
            ensure_controllers()
            self.launch("base_motion.launch", motion)
            rospy.wait_for_service("/realistic_base_motion/start", 60)
            rospy.sleep(1.0)
            turn = 0.25 * 7.0 if motion.get("turn") else 0.0
            pose = case.get("pose", "turn" if turn else "working")
            self.arm.move(staging.pose_angles(self.chain, pose, turn))
            if method is not None:
                arguments = dict(method)
                if motion.get("degraded"):
                    arguments.setdefault("base_odom", "/degraded_base_odometry/odom")
                if "extra_config" in arguments:         # next to the case file
                    arguments["extra_config"] = (self.cases / arguments["extra_config"]).resolve()
                self.launch("joint_compensation.launch", arguments)
                rospy.wait_for_service("/joint_compensator/enable", 60)
                rospy.sleep(2.5)                # fill filters and history
                answer = rospy.ServiceProxy("/joint_compensator/enable", SetBool)(True)
                assert answer.success, answer.message
            self.recorder.clear()
            rospy.sleep(REST)
            if before_start:
                before_start(self.recorder)
            begin = float(rospy.ServiceProxy("/realistic_base_motion/start", Trigger)().message)
            self.begin = begin
            while self.recorder.motion_status != "done" and not rospy.is_shutdown():
                rospy.sleep(0.2)
            end = rospy.get_time() - 0.5
            row = dict(case=case["name"], seed=seed, **metrics(self.recorder.rows, begin, end))
            assert float(motion.get("scale", 1.0)) == 0.0 or row["base_pitch_std_mrad"] > 0.5, "the base did not move"
            row["faults"] = len(self.recorder.faults)
            row["fault_text"] = "; ".join(self.recorder.faults)
            for name, header in HEADERS.items():
                rows = np.array(self.recorder.rows[name])
                rows[:, 0] -= begin
                np.savetxt(self.out / ("%s.%s.csv" % (label, name)), rows, delimiter=",",
                           fmt="%.6f", header=header, comments="")
            return row
        finally:
            self.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", type=Path)
    parser.add_argument("cases", type=Path)
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--part", default="0/1", help="i/n: only every n-th trial, from the i-th")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    plan = yaml.safe_load(args.cases.read_text(encoding="utf-8"))
    trials = [(case, seed) for seed in plan["seeds"][:args.repeats] for case in plan["cases"]]
    part, parts = map(int, args.part.split("/"))
    rospy.init_node("evaluate_rocking")
    bench = Bench(args.out, args.cases.parent)
    table = args.out / ("trials.%d.csv" % part)
    rows = []
    for case, seed in trials[part::parts]:
        label = "%s__%d" % (case["name"], seed)
        try:
            row = bench.run(case, seed, label)
        except (AssertionError, rospy.ROSException, rospy.ServiceException) as error:
            print("%-40s FAILED %s" % (label, error), flush=True)
            continue
        rows.append(row)
        print("%-40s rms %7.3f peak %7.3f mm  cmd %6.2f rad/s2  30-60Hz %6.2f mrad/s  base pitch %5.2f mrad  faults %d %s"
              % (label, row["rms_mm"], row["peak_mm"], row["command_acceleration_rad_s2"],
                 row["command_30_60hz_mrad_s"], row["base_pitch_std_mrad"], row["faults"],
                 row["fault_text"]), flush=True)
        with table.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(row))
            writer.writeheader()
            writer.writerows(rows)
    print("DONE", flush=True)


if __name__ == "__main__":
    main()
