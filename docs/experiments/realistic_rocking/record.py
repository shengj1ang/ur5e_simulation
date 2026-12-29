#!/usr/bin/env python3
"""Record one pane of the rocking video: the same trial evaluate_rocking.py
runs, seen by a camera sensor that writes its frames to disk.

    record.py <out dir> <case.yaml> <case name> <wide|macro> [--real-time 0.2]

Camera placement is docs/video/scene.py's: numeric, so every pane of a
comparison has the same view, and on the simulation clock, so slowing the
physics down only gives the renderer time and does not change the footage.
"""

import argparse
import json
import math
from pathlib import Path
import sys
import time

from gazebo_msgs.srv import GetPhysicsProperties, SetPhysicsProperties, SpawnModel
from geometry_msgs.msg import Pose
import numpy as np
import rospy
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "sim_joint_compensation" / "scripts"), str(ROOT / "docs" / "video")]
import evaluate_rocking  # noqa: E402
import rocking_markers  # noqa: E402
import scene  # noqa: E402
from sim_joint_compensation.kinematics import quaternion_matrix  # noqa: E402

scene.WIDTH, scene.HEIGHT = 960, 720
VIEWS = {
    "wide": dict(distance=3.6, azimuth=math.radians(-62), elevation=math.radians(9), field=2.10),
    "macro": dict(distance=1.3, azimuth=math.radians(-72), elevation=math.radians(7), field=0.20),
}
WIDE_CENTRE = (0.33, 0.0, 0.68)       # leaves room for the caption at the top


def speed(real_time):
    get = rospy.ServiceProxy("/gazebo/get_physics_properties", GetPhysicsProperties)()
    done = rospy.ServiceProxy("/gazebo/set_physics_properties", SetPhysicsProperties)(
        time_step=get.time_step, max_update_rate=real_time / get.time_step, gravity=get.gravity,
        ode_config=get.ode_config)
    assert done.success, done.status_message
    time.sleep(1.0)                 # wall clock: let queued messages drain


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", type=Path)
    parser.add_argument("cases", type=Path)
    parser.add_argument("name")
    parser.add_argument("view", choices=sorted(VIEWS))
    parser.add_argument("--real-time", type=float, default=0.2)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    plan = yaml.safe_load(args.cases.read_text(encoding="utf-8"))
    case = next(c for c in plan["cases"] if c["name"] == args.name)
    rospy.init_node("record_rocking")
    bench = evaluate_rocking.Bench(args.out, args.cases.parent)
    facts = dict(view=args.view, width=scene.WIDTH, height=scene.HEIGHT, case=case,
                 seed=plan["seeds"][0])

    def rig(recorder):
        rows = np.array(recorder.rows["tool"][-50:])
        turn = quaternion_matrix(*rows[-1, 4:])
        target = rows[:, 1:4].mean(axis=0) + turn @ rocking_markers.FINGERTIPS
        spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = target
        pose.orientation.w = 1.0
        size = 1.6 if args.view == "wide" else 0.4
        assert spawn("rocking_target", rocking_markers.target_sdf(size), "", pose, "world").success
        speed(args.real_time)
        view = VIEWS[args.view]
        centre = WIDE_CENTRE if args.view == "wide" else tuple(target + [0.0, 0.0, 0.016])
        sensor = scene._camera(args.view, centre, view, str(args.out / "frames"))
        answer = spawn("video_rig", '<?xml version="1.0"?><sdf version="1.6"><model name="video_rig">'
                       "<static>true</static><link name='cameras'>%s</link></model></sdf>" % sensor,
                       "", Pose(), "world")
        assert answer.success, answer.status_message
        facts.update(spawned=rospy.get_time(), target=target.tolist(),
                     camera=scene._place(centre, view["distance"], view["azimuth"], view["elevation"]),
                     fov=scene._fov(view["field"], view["distance"]))
        rospy.sleep(1.5)

    row = bench.run(case, plan["seeds"][0], "trial", rig)
    speed(1.0)
    facts["begin"] = bench.begin
    facts["metrics"] = row
    facts["frames"] = len(list((args.out / "frames" / args.view).glob("*.jpg")))
    (args.out / "facts.json").write_text(json.dumps(facts, indent=1))
    print("RECORDED", facts["frames"], "frames; rms %.3f mm, peak %.3f mm, faults %d"
          % (row["rms_mm"], row["peak_mm"], row["faults"]), flush=True)


if __name__ == "__main__":
    main()
