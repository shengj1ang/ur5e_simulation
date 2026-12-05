#!/usr/bin/env python3
"""Replay a saved matrix case and score the historical controllers in Gazebo."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np
import rospkg
import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState

import profiles
from closed_loop import hold_current_pose, start_controllers, tip_metrics, write_rows, write_trace
from compare_combinations import CombinationRecorder, Runner, ready


CASES = ("translation_1", "mixed_1", "translation_2", "mixed_2")
ATTITUDE_JOINTS = ("roll_joint", "pitch_joint", "r_joint")


class HistoricalRunner(Runner):
    def __init__(self, recorder, models):
        super().__init__(recorder, models)
        self.actuator_commands = []

    def send(self, value, acceleration, stamp, angles=(0., 0., 0.), omega=(0., 0., 0.),
             alpha=(0., 0., 0.)):
        # Keep the matrix's actuator commands and publish no acceleration feedforward.
        super().send(value, None, stamp, angles)
        self.actuator_commands.append((stamp.to_sec(), value, *angles))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("session", type=Path)
    parser.add_argument("case", choices=CASES)
    args = parser.parse_args(rospy.myargv()[1:])

    source = args.session.read_bytes()
    session = json.loads(source)
    assert set(session["cases"]) == set(CASES), "session must contain all four matrix cases"
    case = session["cases"][args.case]
    slot = 8 * CASES.index(args.case)

    scripts = Path(rospkg.RosPack().get_path("sim_bringup")) / "scripts"
    sys.path.insert(0, str(scripts))
    from gantry_kinematics import angular_motion
    from multisine import RotationMultisine

    t, v = profiles.command(case["linear"])
    angular = (RotationMultisine.from_config(case["angular"], on_exceed="error")[0]
               if case["angular"] else None)

    rospy.init_node("compare_historical_combinations", anonymous=True)
    recorder = CombinationRecorder()
    runner = HistoricalRunner(recorder, args.out)
    hold = rospy.Publisher("/now_equilibrium", PoseStamped, queue_size=1, latch=True)
    attitude = []

    def record_angles(message):
        if all(joint in message.name for joint in ATTITUDE_JOINTS):
            positions = dict(zip(message.name, message.position))
            attitude.append((message.header.stamp.to_sec(), *(positions[j] for j in ATTITUDE_JOINTS)))

    rospy.Subscriber("/joint_states", JointState, record_angles, queue_size=200)
    rospy.on_shutdown(lambda: runner.send(0., None, rospy.Time.now()))
    ready(recorder)
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        if attitude and runner.linear.get_num_connections() and runner.attitude.get_num_connections():
            break
        rospy.rostime.wallsleep(.05)
    else:
        raise RuntimeError("gantry actuators or measured joint angles unavailable")

    start_controllers(hold, session["pose"], manage_gantry=False)
    assert runner.trajectory.wait_for_server(rospy.Duration(10.)), "trajectory action unavailable"
    rospy.sleep(3.)
    recorder.neutral = recorder.base[-1][2]
    reference = runner.reset(hold, session["pose"])
    base_i, tip_i, attitude_i = len(recorder.base), len(recorder.tip), len(attitude)
    command_i = len(runner.actuator_commands)
    # Reuse the matrix runner's timing and interpolation. The historical send method
    # ignores the acceleration model output and sends the same plant inputs.
    begin, end, _, _ = runner.run((t, v, np.gradient(v, t), angular),
                                  ("second_order", "none"), slot, angular_motion)
    base, tip, attitude = recorder.base[base_i:], recorder.tip[tip_i:], attitude[attitude_i:]
    metric = tip_metrics(tip, reference, begin, end)
    quiet = tip_metrics(tip, reference, begin - .5, begin)
    base_window = np.asarray([row for row in base if begin <= row[0] <= end])
    angles_window = np.asarray([row for row in attitude if begin <= row[0] <= end])
    assert metric and quiet and len(base_window) > 5 and len(angles_window) > 5, "incomplete trial"
    angle_span = np.ptp(angles_window[:, 1:], axis=0)
    commands = runner.actuator_commands[command_i:]
    command_span = np.ptp(np.asarray(commands)[:, 2:], axis=0)
    assert np.all(command_span > 0) if angular is not None else np.all(command_span == 0)

    write_trace(args.out / "base.csv", ["t", "x", "y", "z", "vy", "wx", "wy", "wz"], base)
    write_trace(args.out / "tip.csv", ["t", "x", "y", "z", "qx", "qy", "qz", "qw"], tip)
    write_trace(args.out / "attitude.csv", ["t", "roll", "pitch", "yaw"], attitude)
    write_trace(args.out / "command.csv", ["t", "vy_command", "roll_command", "pitch_command", "yaw_command"],
                commands)
    write_rows(args.out / "trials.csv", [dict(
        case=args.case, seed=case["linear"]["seed"], phase_slot_ms=slot, pose=session["pose"],
        pre_roll_rms_mm=quiet["position_rms_mm"], begin_s=begin, end_s=end,
        base_velocity_rms=float(np.sqrt(np.mean(base_window[:, 4] ** 2))),
        base_omega_rms=float(np.sqrt(np.mean(np.sum(base_window[:, 5:] ** 2, axis=1)))),
        roll_span_rad=angle_span[0], pitch_span_rad=angle_span[1], yaw_span_rad=angle_span[2],
        **metric)])
    (args.out / "reference.json").write_text(json.dumps(dict(
        reference=reference.tolist(), case=case,
        source_session_sha256=hashlib.sha256(source).hexdigest()), indent=2), encoding="utf-8")
    rospy.loginfo("%s: RMS %.3f mm, pre-roll RMS %.3f mm, measured angle spans (rad) %s", args.case,
                  metric["position_rms_mm"], quiet["position_rms_mm"], angle_span)


if __name__ == "__main__":
    main()
