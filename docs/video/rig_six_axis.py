#!/usr/bin/env python3
"""Spawn the camera rig into a running six-axis feedforward comparison.

docs/video/stage.py spawns the same rig, but it also stages the arm, and the
driver this attaches to - forward_model_y/compare_combinations.py, run through
multisine_xyz/run_six_dof_feedforward.sh - already does that: it brings the arm
to its pose, latches the world target, and writes that target to session.json.
Staging a second time would move the arm out from under the trial, so this does
only the two things the driver does not.

  1. Spawn scene.build()'s cameras and world-fixed datum rod, once the driver
     has settled and written session.json. Gazebo numbers saved frames from the
     moment the sensor starts, on the simulation clock, so frame N is at
     RIG_SPAWNED + N/30 simulated seconds; that instant is printed and nothing
     is allowed to happen before it.
  2. Throttle the physics so the 30 Hz camera sensors can render every frame
     they owe. Without this they silently stop and the footage simply ends.

Nothing here publishes a command or touches a controller, so a recorded trial
is the same trial the experiment runs - the only differences are the static
model in the world and the real-time factor, and the driver's loops are all on
the simulation clock.

--centre pins the rig to coordinates measured in an earlier recording instead
of to this run's own latched target. Every pane of one comparison then shares a
camera pose, a scale and a datum, which is the point of putting them side by
side. The sub-millimetre difference between a pane's own target and the shared
centre is reported by the assembler rather than hidden by moving the camera to
follow it.

Usage:  rig_six_axis.py --session <dir>/session.json --frames <dir>/frames
                        [--centre X Y Z] [--rod-axis z] [--max-update-rate 250]
"""

import argparse
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))


def wait_for_session(path, timeout):
    """Block until the driver has staged the arm and recorded its target.

    The file is the driver's own announcement that the world reference is
    latched; polling it rather than a topic keeps this node out of the ROS
    graph until the staging it must not disturb is finished, and out of the
    port check run_six_dof_feedforward.sh makes before the master is up.
    """
    path = Path(path)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if path.exists():
            # The driver writes it in one call, but a reader can still catch a
            # partial file on a slow filesystem.
            try:
                return json.loads(path.read_text(encoding="utf-8"))
            except ValueError:
                pass
        time.sleep(0.2)
    raise SystemExit("the driver never wrote %s" % path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--session", required=True,
                        help="session.json the experiment driver writes once staged")
    parser.add_argument("--frames", required=True, help="save camera frames here")
    parser.add_argument("--centre", type=float, nargs=3, default=None,
                        metavar=("X", "Y", "Z"),
                        help="aim the rig here instead of at this run's own target")
    parser.add_argument("--rod-axis", default="z", choices=("y", "z"),
                        help="which way the world-fixed datum rod lies; it has "
                             "to be perpendicular to the disturbance")
    parser.add_argument("--max-update-rate", type=float, default=250.0,
                        help="physics steps per second; 0 leaves it alone")
    parser.add_argument("--timeout", type=float, default=1800.0)
    args = parser.parse_args()

    session = wait_for_session(args.session, args.timeout)
    target = session["reference"][:3]
    centre = list(args.centre) if args.centre else [float(v) for v in target]

    import rospy
    from geometry_msgs.msg import PoseStamped
    from gazebo_msgs.srv import (GetPhysicsProperties, SetPhysicsProperties,
                                 SpawnModel)
    import scene

    rospy.init_node("video_rig_six_axis", anonymous=True, disable_signals=True)
    # The driver's own target, next to the centre the cameras are aimed at, so
    # a later reader can see how far one pane sat from the shared datum.
    print("TARGET_WORLD %.6f %.6f %.6f" % tuple(target), flush=True)
    print("CENTRE_WORLD %.6f %.6f %.6f" % tuple(centre), flush=True)
    print("CENTRE_OFFSET_MM %.3f"
          % (1000.0 * sum((a - b) ** 2 for a, b in zip(target, centre)) ** 0.5),
          flush=True)

    frames = Path(args.frames)
    frames.mkdir(parents=True, exist_ok=True)
    # The wide camera frames the tool and the arm below it, so it is aimed a
    # little under the tool rather than at the midpoint of the whole arm.
    sdf = scene.build(tuple(centre), str(frames),
                      wide_centre=(centre[0], centre[1], centre[2] - 0.12),
                      rod_axis=args.rod_axis)
    (frames / "rig.sdf").write_text(sdf)

    rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=60.0)
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    result = spawn("video_rig", sdf, "", PoseStamped().pose, "world")
    assert result.success, result.status_message
    print("RIG_SPAWNED sim_time=%.3f" % rospy.Time.now().to_sec(), flush=True)
    for name, mm in scene.scales().items():
        print("SCALE %s %.4f mm_per_px" % (name, mm), flush=True)

    if args.max_update_rate > 0:
        rospy.wait_for_service("/gazebo/get_physics_properties", timeout=60.0)
        current = rospy.ServiceProxy("/gazebo/get_physics_properties",
                                     GetPhysicsProperties)()
        rospy.wait_for_service("/gazebo/set_physics_properties", timeout=60.0)
        applied = rospy.ServiceProxy("/gazebo/set_physics_properties",
                                     SetPhysicsProperties)(
            time_step=current.time_step, max_update_rate=args.max_update_rate,
            gravity=current.gravity, ode_config=current.ode_config)
        assert applied.success, applied.status_message
        print("PHYSICS time_step=%s max_update_rate=%s target_rtf=%.3f"
              % (current.time_step, args.max_update_rate,
                 args.max_update_rate * current.time_step), flush=True)

    # Hold open so the rig stays spawned for as long as the driver runs. The
    # wrapper kills this when the trial is done.
    rospy.spin()
    return 0


if __name__ == "__main__":
    sys.exit(main())
