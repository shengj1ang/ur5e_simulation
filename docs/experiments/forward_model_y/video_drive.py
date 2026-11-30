#!/usr/bin/env python3
"""Drive one group's disturbance for a camera recording, and nothing else.

docs/video/record.sh injects its disturbance with the shipped
gantry_disturbance.launch, which always publishes the deployed second-order
estimate of the base acceleration. That is exactly one of the groups being
compared here, so the recording needs a driver that can be any of them.

This is that driver, and only that: it publishes the velocity command and the
group's acceleration on the same two topics, then exits. Staging the arm,
publishing the hold target, spawning the camera rig and recording the traces
are all left to docs/video/stage.py and the recording script, unchanged, so
the footage is made the same way the existing comparison video was.

The group definitions and the waveform come from closed_loop.py, so a clip can
never show a group that differs from the one in the results table.

Usage:  video_drive.py --group deployed --condition periodic_1hz
"""

import argparse
from pathlib import Path
import sys

import numpy as np

import rospy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dataset        # noqa: E402
import profiles       # noqa: E402
from closed_loop import (ACCELERATION_GROUPS, AXES, AXIS, GANTRY, PRE_ROLL, POST_ROLL,  # noqa: E402
                         BaseResponse, conditions, waveform, world_to_base)
from acceleration_model import AccelerationModel  # noqa: E402
from inference import Predictor   # noqa: E402

RATE = profiles.RATE


def main():
    parser = argparse.ArgumentParser()
    supported = ("none", "deployed", "aligned", "learned", "learned_centred") + ACCELERATION_GROUPS
    parser.add_argument("--group", required=True, choices=supported)
    parser.add_argument("--condition", default="periodic_1hz")
    parser.add_argument("--models",
                        default=str(Path(__file__).resolve().parent / "results"))
    parser.add_argument("--fits", default="")
    parser.add_argument("--phase-slot", type=int, default=0,
                        help="start the waveform at this many ms into the "
                             "40 ms frame the physics step and the three "
                             "control loops share, so a recorded run "
                             "reproduces the repetition it is standing in for")
    args = parser.parse_args(rospy.myargv()[1:])

    import json
    fits_path = Path(args.fits or (Path(args.models) / "second-order-fits.json"))
    with fits_path.open() as stream:
        fits = json.load(stream)

    condition = conditions()[args.condition]
    t, velocity = waveform(condition)
    commanded = np.gradient(velocity, t)
    step = 1.0 / RATE

    rospy.init_node("forward_model_video_drive", anonymous=True)
    command = rospy.Publisher("/%s/command" % GANTRY, Float64MultiArray,
                              queue_size=1, tcp_nodelay=True)
    acceleration = rospy.Publisher("/gantry/base_linear_acceleration",
                                   Vector3Stamped, queue_size=1, tcp_nodelay=True)

    state = dict(pose=None, vy=0.0, y=0.0, observation=None)

    def read_base(msg):
        state["pose"] = msg.pose.pose
        state["vy"] = msg.twist.twist.linear.y
        state["y"] = msg.pose.pose.position.y
        state["observation"] = (msg.header.stamp.to_sec(), msg.twist.twist.linear.y)

    rospy.Subscriber("/base_pose_ground_truth", Odometry, read_base,
                     queue_size=200, tcp_nodelay=True)
    rospy.on_shutdown(lambda: command.publish(
        Float64MultiArray(data=[0.0] * len(AXES))))

    deadline = rospy.Time.now() + rospy.Duration(120)
    while state["observation"] is None and rospy.Time.now() < deadline:
        rospy.sleep(0.1)
    assert state["observation"] is not None, "no /base_pose_ground_truth"
    for _ in range(200):
        if command.get_num_connections() and (args.group == "none" or acceleration.get_num_connections()):
            break
        rospy.sleep(0.05)
    else:
        raise RuntimeError("the selected group's control topics did not connect")

    filt = predictor = direct = None
    if args.group in ACCELERATION_GROUPS:
        filt = BaseResponse(20.61, 0.25)
        direct = AccelerationModel(Path(args.models) / ("model_%s.json" % args.group))
    elif args.group == "deployed":
        filt = BaseResponse(20.61, 0.25)
    elif args.group == "aligned":
        filt = BaseResponse(20.61, 0.25, fits["delay only"]["delay"])
    elif args.group in ("learned", "learned_centred"):
        predictor = Predictor(Path(args.models) / "model_mlp_narx.json",
                              RATE, dataset.FUTURE_TAPS)

    rospy.loginfo("video_drive: group %s, condition %s, %.1f s of waveform",
                  args.group, args.condition, t[-1])

    def ahead(seconds, now):
        return float(np.interp(now + seconds, t, velocity, left=0.0, right=0.0))

    start = rospy.Time.now()
    if args.phase_slot is not None:
        frame_ns = 40_000_000
        tick = ((start.to_nsec() // frame_ns + 1) * frame_ns
                + int(args.phase_slot) * 1_000_000)
        start = rospy.Time(0, tick)
        rospy.sleep(start - rospy.Time.now())
    rate = rospy.Rate(RATE)
    rate.last_time = start
    while not rospy.is_shutdown():
        stamp = rospy.Time.now()
        elapsed = (stamp - start).to_sec() - PRE_ROLL
        if elapsed > t[-1] + POST_ROLL:
            break
        if 0.0 <= elapsed <= t[-1]:
            value = float(np.interp(elapsed, t, velocity))
            raw = float(np.interp(elapsed, t, commanded))
        else:
            value = raw = 0.0

        if predictor is not None:
            predictor.push(state["y"], state["vy"], value)

        if args.group == "none":
            out = None
        elif filt is not None:
            shifted = raw
            if filt.delay:
                when = elapsed - filt.delay / RATE
                shifted = (float(np.interp(when, t, commanded))
                           if 0.0 <= when <= t[-1] else 0.0)
            out = filt(shifted, step)
            if direct is not None:
                observed_at, observed_speed = state["observation"]
                age = stamp.to_sec() - observed_at
                if -1e-8 <= age <= 2 * step + 1e-8:
                    out = direct.step(out, value, observed_speed, stamp.to_sec())
                else:
                    direct.samples = 0
                    direct.outputs.clear()
        elif args.group == "learned_centred":
            out = predictor.acceleration_centred(lambda s: ahead(s, elapsed))
        else:
            out = predictor.acceleration(lambda s: ahead(s, elapsed), state["vy"])

        message = Float64MultiArray()
        message.data = [0.0] * len(AXES)
        message.data[AXIS] = value
        command.publish(message)

        rotation = world_to_base(state["pose"])
        if out is not None and rotation is not None:
            msg = Vector3Stamped()
            msg.header.stamp = stamp
            msg.header.frame_id = "base_link"
            msg.vector.x, msg.vector.y, msg.vector.z = out * rotation[:, AXIS]
            acceleration.publish(msg)
        rate.sleep()

    for _ in range(10):
        command.publish(Float64MultiArray(data=[0.0] * len(AXES)))
        rospy.sleep(step)
    begin = start.to_sec() + PRE_ROLL
    print("DRIVE DONE %s %s %.6f %.6f" %
          (args.group, args.condition, begin, begin + t[-1]), flush=True)


if __name__ == "__main__":
    main()
