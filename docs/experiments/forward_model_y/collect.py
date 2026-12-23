#!/usr/bin/env python3
"""Drive the catalogue of Y-axis velocity commands and record what the base did.

One Gazebo bringup, every run in `profiles.catalogue()` driven once from rest,
three raw streams written per run and nothing resampled or filtered on the way
out. Alignment, windowing and normalisation are offline work and live in
dataset.py, so that a mistake there can be fixed without re-running Gazebo.

What is recorded, per run:

  command.csv  the sim time at which each velocity command was *published* and
               the value published. The controller command message carries no
               header, so this is the only record of when the command existed;
               the controller picks it up on its next update, and that offset
               is measured once per session into session.json rather than
               assumed.
  base.csv     /base_pose_ground_truth: base_link pose and twist in `world`,
               quaternion kept whole, at the p3d plugin's native rate.
  joints.csv   /joint_states: the driven axis first - position, velocity and
               the effort gazebo_ros_control reports, which is the axis force
               the explicit rigid-body route will want - then the six arm
               joints, positions and velocities. The arm columns are what let
               the offline work read back which pose a run was driven at
               instead of taking it on trust.

With `--pose-study` the catalogue carries a `pose` per run and the session
walks them in order: the axis is centred, the arm is moved to the next SRDF
pose, the axis is centred again under the new load, and only then does
recording resume. The configuration each pose was actually held at, and the
feedforward quantities that follow from it, go into arm_poses.csv. The arm is
never re-commanded between runs of one pose, so its own settling transient is
not in any run's data.

Each run is bracketed by a zero-command pre-roll, so a history window at the
first commanded sample is causal and real, and a zero-command post-roll, so the
decay back to rest is in the data rather than cut off at the moment the command
stops. Between runs the axis is driven back to y = 0 under a slow proportional
law and left to settle, so a cruise run that travels two metres does not walk
the axis into its own limit over a session. That recentring motion is closed
loop and is not part of any run's data; how long it took and where it left the
axis go into the manifest, because a run that starts off centre or still moving
is a run to distrust.

Usage:  collect.py <output dir> [--only NAME[,NAME...]] [--split train,val,...]
                                [--limit N] [--dry-run]
"""

import argparse
import csv
import json
import os
from pathlib import Path
import sys

import numpy as np

import actionlib
import rospkg
import rosparam
import rospy
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from controller_manager_msgs.srv import LoadController, SwitchController
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_state  # noqa: E402
import profiles   # noqa: E402

GANTRY = "gantry_velocity_controller"
TRAJECTORY = "arm_joint_controller"
# The arm joint order and the SRDF pose lookup live in arm_state, so that the
# collector and the thing that computes the pose's physics cannot disagree
# about which joint is which.
ARM_JOINTS = arm_state.ARM_JOINTS
pose_positions = arm_state.pose_positions
AXES = ("x", "y", "z", "r")
AXIS = AXES.index("y")

# Long enough that the longest history window compared offline (2 s) is fully
# inside the recording at the first commanded sample. Otherwise the start of
# motion falls outside the region every model can be scored on, and the start
# transient is one of the things worth scoring.
PRE_ROLL = 2.5          # s of zero command before the waveform
POST_ROLL = 1.5         # s of zero command after it
RECENTRE_GAIN = 0.8     # 1/s, proportional law on y
RECENTRE_SPEED = 0.25   # m/s cap while recentring
RECENTRE_TOLERANCE = 0.002
RECENTRE_SETTLE = 0.005
ARM_SETTLE = 2.0        # s to let the arm stop ringing after a pose change
ARM_SAMPLES = 25        # joint samples averaged into the recorded configuration


class Recorder:
    """Keeps every sample of the session, and hands out slices by sim time."""

    def __init__(self):
        self.base = []
        self.joints = []
        self.joint_names = []
        self.columns = None
        rospy.Subscriber("/base_pose_ground_truth", Odometry, self._base,
                         queue_size=400, tcp_nodelay=True)
        rospy.Subscriber("/joint_states", JointState, self._joint,
                         queue_size=400, tcp_nodelay=True)

    def wait(self, timeout):
        """Block until both streams are flowing, or say which one is not."""
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while rospy.Time.now() < deadline and not rospy.is_shutdown():
            if self.base and self.joints:
                return
            rospy.sleep(0.2)
        missing = []
        if not self.base:
            missing.append("/base_pose_ground_truth")
        if not self.joints:
            missing.append("/joint_states with a y_joint (saw %s)"
                           % (", ".join(self.joint_names) or "nothing"))
        raise AssertionError("no %s after %g s" % (" and no ".join(missing), timeout))

    def _base(self, msg):
        place, turn = msg.pose.pose.position, msg.pose.pose.orientation
        linear, angular = msg.twist.twist.linear, msg.twist.twist.angular
        self.base.append((msg.header.stamp.to_sec(), place.x, place.y, place.z,
                          turn.x, turn.y, turn.z, turn.w,
                          linear.x, linear.y, linear.z,
                          angular.x, angular.y, angular.z))

    def _joint(self, msg):
        """One row per message: the driven axis, then the whole arm.

        The arm columns are what makes a pose something the offline work can
        read back. They are recorded even though the trajectory controller is
        holding the arm still, because "is being held at the init pose" and
        "was measured at these six angles" are not the same claim, and only the
        second one can be checked afterwards.
        """
        if not self.joint_names:
            self.joint_names = list(msg.name)
        if self.columns is None or len(msg.name) != self.columns[0]:
            index = {name: position for position, name in enumerate(msg.name)}
            if "y_joint" not in index:
                return
            self.columns = (len(msg.name), index["y_joint"],
                            [index.get(name) for name in ARM_JOINTS])
        _, axis, arm = self.columns

        def at(values, position):
            if position is None or len(values) <= position:
                return float("nan")
            return values[position]

        self.joints.append(
            tuple([msg.header.stamp.to_sec(), msg.position[axis],
                   at(msg.velocity, axis), at(msg.effort, axis)]
                  + [at(msg.position, position) for position in arm]
                  + [at(msg.velocity, position) for position in arm]))

    def arm_q(self, samples=ARM_SAMPLES):
        """The measured arm configuration, averaged over the last `samples`."""
        rows = np.array(self.joints[-samples:], dtype=float)
        assert len(rows), "no joint states to read the arm configuration from"
        return rows[:, 4:4 + len(ARM_JOINTS)].mean(axis=0).tolist()

    def slice(self, stream, begin, end):
        rows = getattr(self, stream)
        return [row for row in rows if begin <= row[0] <= end]

    @property
    def y(self):
        return self.base[-1][2] if self.base else None

    @property
    def vy(self):
        return self.base[-1][9] if self.base else None


BASE_FIELDS = ["t", "x", "y", "z", "qx", "qy", "qz", "qw",
               "vx", "vy", "vz", "wx", "wy", "wz"]
# The first four are unchanged from the single-pose collections, so an older
# dataset still reads and the arm columns are purely an addition.
JOINT_FIELDS = (["t", "y_position", "y_velocity", "y_effort"]
                + ["q%d" % i for i in range(len(ARM_JOINTS))]
                + ["qd%d" % i for i in range(len(ARM_JOINTS))])


def write_csv(path, fields, rows):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        for row in rows:
            writer.writerow(["%.9g" % value for value in row])


def write_dict_csv(path, fields, rows):
    """Like write_csv, for rows that carry names as well as numbers."""
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        for row in rows:
            writer.writerow(["%.9g" % row[field]
                             if isinstance(row[field], float) else row[field]
                             for field in fields])


class Driver:
    """Publishes the y velocity command at the catalogue's rate, and logs it."""

    def __init__(self, rate_hz):
        self.publisher = rospy.Publisher("/%s/command" % GANTRY, Float64MultiArray,
                                         queue_size=1, tcp_nodelay=True)
        self.rate_hz = rate_hz
        self.sent = []

    def send(self, velocity):
        message = Float64MultiArray()
        message.data = [0.0] * len(AXES)
        message.data[AXIS] = float(velocity)
        self.publisher.publish(message)
        self.sent.append((rospy.Time.now().to_sec(), float(velocity)))

    def stop(self, repeats=10):
        for _ in range(repeats):
            self.send(0.0)
            rospy.sleep(1.0 / self.rate_hz)

    def hold(self, velocity, duration):
        """Publish one value for `duration` seconds of sim time."""
        rate = rospy.Rate(self.rate_hz)
        end = rospy.Time.now() + rospy.Duration(duration)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            self.send(velocity)
            rate.sleep()

    def play(self, t, values, guard):
        """Publish `values` on their own time grid, in sim time.

        The waveform is a function of time, not of sample index: if the
        simulation stalls for a step the command jumps to where it should be
        rather than stretching the run, so the recorded command stays the
        waveform the catalogue defines.
        """
        rate = rospy.Rate(self.rate_hz)
        start = rospy.Time.now()
        stopped = None
        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start).to_sec()
            if elapsed > t[-1]:
                break
            if guard is not None and not guard():
                stopped = elapsed
                break
            self.send(float(np.interp(elapsed, t, values)))
            rate.sleep()
        return start.to_sec(), stopped


def recentre(driver, recorder, label):
    """Bring y back to zero slowly, and say how long it took."""
    rate = rospy.Rate(driver.rate_hz)
    begin = rospy.Time.now()
    deadline = begin + rospy.Duration(90.0)
    inside = 0
    while not rospy.is_shutdown() and rospy.Time.now() < deadline:
        y, vy = recorder.y, recorder.vy
        if y is None:
            rate.sleep()
            continue
        if abs(y) <= RECENTRE_TOLERANCE and abs(vy) <= RECENTRE_SETTLE:
            inside += 1
            if inside >= driver.rate_hz // 4:     # a quarter second inside
                break
        else:
            inside = 0
        driver.send(float(np.clip(-RECENTRE_GAIN * y, -RECENTRE_SPEED, RECENTRE_SPEED)))
        rate.sleep()
    driver.stop()
    rospy.sleep(0.3)
    taken = (rospy.Time.now() - begin).to_sec()
    settled = abs(recorder.y) <= 10 * RECENTRE_TOLERANCE
    rospy.loginfo("%s: recentred to y=%+.4f m in %.1f s%s", label, recorder.y,
                  taken, "" if settled else "  NOT SETTLED")
    return dict(seconds=taken, y=recorder.y, settled=bool(settled))


def move_arm(client, pose, seconds=4.0):
    """Drive the arm to one SRDF pose and leave the controller holding it.

    Called once per pose block rather than once per run: the arm is a load on
    the gantry, not part of the excitation, and re-commanding it between runs
    of the same pose would put its own settling transient into the data.
    """
    goal = FollowJointTrajectoryGoal()
    goal.trajectory.joint_names = ARM_JOINTS
    goal.trajectory.points = [JointTrajectoryPoint(
        positions=pose_positions(pose), time_from_start=rospy.Duration(seconds))]
    goal.goal_time_tolerance = rospy.Duration(3.0)
    client.send_goal(goal)
    assert client.wait_for_result(rospy.Duration(seconds + 16.0)), (
        "arm did not reach %s" % pose)
    assert client.get_state() == 3, client.get_result()
    rospy.sleep(ARM_SETTLE)
    rospy.loginfo("arm is at the %s pose, and the trajectory controller is holding it",
                  pose)


def start_controllers(pose):
    config = Path(rospkg.RosPack().get_path("sim_bringup")) / "config" / ("%s.yaml" % GANTRY)
    for content, namespace in rosparam.load_file(str(config)):
        rosparam.upload_params(namespace, content)
    rospy.wait_for_service("/controller_manager/load_controller", timeout=120.0)
    load = rospy.ServiceProxy("/controller_manager/load_controller", LoadController)
    switch = rospy.ServiceProxy("/controller_manager/switch_controller", SwitchController)

    client = actionlib.SimpleActionClient("/%s/follow_joint_trajectory" % TRAJECTORY,
                                          FollowJointTrajectoryAction)
    assert client.wait_for_server(rospy.Duration(60)), "no arm trajectory action server"
    move_arm(client, pose)

    assert load(GANTRY).ok, "could not load %s" % GANTRY
    assert switch([GANTRY], [], 2, False, 5.0).ok, "could not start %s" % GANTRY
    rospy.loginfo("%s is running", GANTRY)
    return client


def measure_command_latency(driver, recorder):
    """How long after a command is published does the base start to move?

    One small step, read back from the ground truth. This is the send-to-execute
    offset the plan asks to be stated rather than assumed: the controller picks
    the command up on its next update, and Gazebo then integrates it.
    """
    recentre(driver, recorder, "latency")
    rospy.sleep(0.5)
    first = len(recorder.base)
    published = rospy.Time.now().to_sec()
    driver.hold(0.05, 0.4)
    driver.stop()
    samples = np.array(recorder.base[first:], dtype=float)
    moving = np.flatnonzero(np.abs(samples[:, 9]) > 1e-4)
    latency = float(samples[moving[0], 0] - published) if len(moving) else float("nan")
    rospy.loginfo("command to first base motion: %.4f s", latency)
    recentre(driver, recorder, "latency")
    return latency


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out")
    parser.add_argument("--only", default="")
    parser.add_argument("--split", default="")
    parser.add_argument("--limit", type=int, default=0)
    catalogue = parser.add_mutually_exclusive_group()
    catalogue.add_argument("--augment-training", action="store_true",
                           help="collect the additional Y-axis training runs only")
    catalogue.add_argument("--seed-study", action="store_true",
                           help="collect the new seed-study training, validation and test runs")
    catalogue.add_argument("--band-study", action="store_true",
                           help="collect the 2 to 5 Hz band catalogue only")
    catalogue.add_argument("--pose-study", action="store_true",
                           help="collect the multi-pose catalogue: the whole "
                                "catalogue at the main pose and a subset at "
                                "each of the others")
    parser.add_argument("--poses", default="",
                        help="restrict the pose catalogue to these poses")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--probe", action="store_true",
                        help="report what the bringup publishes, then stop")
    args = parser.parse_args(rospy.myargv()[1:])

    if args.pose_study:
        runs = profiles.pose_catalogue()
    elif args.seed_study:
        runs = profiles.seed_study_catalogue()
    elif args.band_study:
        runs = profiles.band_study_catalogue()
    elif args.augment_training:
        runs = profiles.augmentation_catalogue()
    else:
        runs = profiles.catalogue()
    if args.only:
        wanted = set(args.only.split(","))
        runs = [r for r in runs if r["run"] in wanted or r["family"] in wanted]
    if args.split:
        wanted = set(args.split.split(","))
        runs = [r for r in runs if r["split"] in wanted]
    if args.poses:
        # Without --pose-study the catalogue carries no pose at all, so every
        # run would fall back to the main pose and a filter that names it would
        # quietly keep the whole single-pose catalogue instead of selecting
        # anything. Refuse rather than collect the wrong thing.
        assert args.pose_study, (
            "--poses selects among the poses of the pose study, so it needs "
            "--pose-study as well; without it there are no poses to select")
        wanted = set(args.poses.split(","))
        unknown = wanted - {pose for pose, _ in profiles.POSES}
        assert not unknown, "unknown pose(s): %s" % ", ".join(sorted(unknown))
        runs = [r for r in runs if r.get("pose", profiles.MAIN_POSE) in wanted]
    if args.limit:
        runs = runs[:args.limit]
    assert runs, "no runs selected"

    out = Path(args.out)
    (out / "runs").mkdir(parents=True, exist_ok=True)
    if args.dry_run:
        for run in runs:
            print(profiles.describe(run))
        tally = {}
        for run in runs:
            pose = run.get("pose", profiles.MAIN_POSE)
            tally[pose] = tally.get(pose, 0) + 1
        print("%d runs over %d pose(s): %s"
              % (len(runs), len(tally),
                 ", ".join("%s %d" % item for item in tally.items())))
        return

    rospy.init_node("forward_model_collect", anonymous=True)
    rate_hz = profiles.RATE
    recorder = Recorder()
    driver = Driver(rate_hz)

    recorder.wait(240)
    if args.probe:
        base = np.array(recorder.base[-50:], dtype=float)
        joints = np.array(recorder.joints[-20:], dtype=float)
        print("joint_states carries %d joints: %s"
              % (len(recorder.joint_names), ", ".join(recorder.joint_names)))
        print("y_joint position %+.6f velocity %+.6f effort %+.6f"
              % tuple(joints[-1, 1:4]))
        print("arm configuration %s"
              % " ".join("%+.4f" % value
                         for value in joints[-1, 4:4 + len(ARM_JOINTS)]))
        print("base rate %.1f Hz, joint rate %.1f Hz"
              % (1.0 / np.median(np.diff(base[:, 0])),
                 1.0 / np.median(np.diff(joints[:, 0]))))
        print("base y %+.6f vy %+.6f, frame checks below"
              % (base[-1, 2], base[-1, 9]))
        print("quaternion %s" % np.round(base[-1, 4:8], 6))
        print("PROBE DONE")
        return
    rospy.on_shutdown(lambda: driver.publisher.publish(
        Float64MultiArray(data=[0.0] * len(AXES))))
    poses = [run.get("pose", profiles.MAIN_POSE) for run in runs]
    roles = dict(profiles.POSES)
    trajectory = start_controllers(poses[0])
    for _ in range(100):
        if driver.publisher.get_num_connections():
            break
        rospy.sleep(0.05)
    assert driver.publisher.get_num_connections(), "nobody is listening to the gantry command"

    configured_rate = rospy.get_param("/forward_model_base_rate", float("nan"))
    latency = measure_command_latency(driver, recorder)

    manifest = []
    measured_poses = {}

    def note_pose(pose):
        """Record the configuration the arm is actually holding right now."""
        entry = measured_poses.setdefault(
            pose, dict(role=roles.get(pose, ""), runs=0, q=None))
        entry["q"] = recorder.arm_q()
        rospy.loginfo("pose %s measured at %s", pose,
                      " ".join("%+.4f" % value for value in entry["q"]))

    current_pose = poses[0]
    note_pose(current_pose)
    for index, run in enumerate(runs):
        pose = poses[index]
        if pose != current_pose:
            # Centre the axis before the arm moves, so the pose change starts
            # from the same place every time, and let the new load settle
            # before anything is recorded under it.
            recentre(driver, recorder, "before %s" % pose)
            move_arm(trajectory, pose)
            recentre(driver, recorder, "at %s" % pose)
            current_pose = pose
            note_pose(pose)
        measured_poses[pose]["runs"] += 1
        t, values = profiles.command(run)
        directory = out / "runs" / run["run"]
        directory.mkdir(parents=True, exist_ok=True)

        first_base, first_joint, first_sent = (len(recorder.base), len(recorder.joints),
                                               len(driver.sent))
        pre_start = rospy.Time.now().to_sec()
        driver.hold(0.0, PRE_ROLL)
        guard = lambda: abs(recorder.y) < profiles.TRAVEL_GUARD
        command_start, stopped = driver.play(t, values, guard)
        driver.hold(0.0, POST_ROLL)
        driver.stop()
        end = rospy.Time.now().to_sec()

        base = recorder.base[first_base:]
        joints = recorder.joints[first_joint:]
        sent = driver.sent[first_sent:]
        write_csv(directory / "base.csv", BASE_FIELDS, base)
        write_csv(directory / "joints.csv", JOINT_FIELDS, joints)
        write_csv(directory / "command.csv", ["t", "vy_command"], sent)

        measured = np.array(base, dtype=float)
        inside = (measured[:, 0] >= command_start) & (measured[:, 0] <= command_start + t[-1])
        peak_velocity = float(np.max(np.abs(measured[inside, 9]))) if inside.any() else 0.0
        peak_travel = float(np.max(np.abs(measured[inside, 2]))) if inside.any() else 0.0
        gaps = np.diff(measured[:, 0])
        row = dict(run=run["run"], family=run["family"], split=run["split"],
                   holdout=run["holdout"], duration=run["duration"],
                   pose=pose,
                   parameters=json.dumps({k: v for k, v in run.items()
                                          if k not in ("run", "family", "split",
                                                       "holdout", "duration",
                                                       "pose")},
                                         sort_keys=True),
                   pre_roll=PRE_ROLL, post_roll=POST_ROLL,
                   command_start=command_start, command_end=command_start + t[-1],
                   record_start=pre_start, record_end=end,
                   commands=len(sent), base_samples=len(base), joint_samples=len(joints),
                   base_rate_hz=float(1.0 / np.median(gaps)) if len(gaps) else float("nan"),
                   base_gap_max_ms=float(1000 * gaps.max()) if len(gaps) else float("nan"),
                   commanded_peak=float(np.max(np.abs(values))),
                   measured_peak_velocity=peak_velocity,
                   measured_peak_travel=peak_travel,
                   aborted="" if stopped is None else "travel guard at %.2f s" % stopped)
        manifest.append(row)
        rospy.loginfo("[%d/%d] %s  cmd peak %.3f  base peak %.3f  %d base samples at %.1f Hz%s",
                      index + 1, len(runs), run["run"], row["commanded_peak"],
                      peak_velocity, len(base), row["base_rate_hz"],
                      "  ABORTED" if stopped is not None else "")
        if stopped is not None:
            rospy.logerr("%s hit the travel guard at y=%+.2f m", run["run"], recorder.y)

        back = recentre(driver, recorder, run["run"])
        row["recentre_seconds"] = back["seconds"]
        row["recentre_y"] = back["y"]
        row["recentre_settled"] = back["settled"]
        rospy.sleep(0.5)

    with (out / "runs.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(manifest[0]))
        writer.writeheader()
        writer.writerows(manifest)
    # The arm configuration each pose was actually held at, and what the
    # deployed feedforward's own arithmetic makes of it. This is the file the
    # `physical` feature set is built from; without it only the recorded joint
    # angles are available, which is still enough for the `joints` one.
    arm_rows = arm_state.report(measured_poses)
    if arm_rows:
        write_dict_csv(out / "arm_poses.csv", arm_state.FIELDS, arm_rows)
        for row in arm_rows:
            rospy.loginfo("%s: reach %.3f m, centre of mass (%+.3f %+.3f %+.3f), "
                          "tau per unit a_y %.3f",
                          row["pose"], row["reach_xy"], row["com_x"],
                          row["com_y"], row["com_z"], row["tau_per_a_y"])

    with (out / "session.json").open("w") as stream:
        json.dump(dict(rate_hz=rate_hz, pose=poses[0], axis="y",
                       poses=list(measured_poses),
                       pose_runs={pose: entry["runs"]
                                  for pose, entry in measured_poses.items()},
                       arm_state_available=arm_state.available(arm_rows),
                       configured_base_rate_hz=configured_rate,
                       command_to_motion_s=latency,
                       pre_roll_s=PRE_ROLL, post_roll_s=POST_ROLL,
                       peak_velocity_cap=profiles.PEAK_VELOCITY,
                       peak_acceleration_cap=profiles.PEAK_ACCELERATION,
                       travel_guard_m=profiles.TRAVEL_GUARD,
                       runs=len(manifest),
                       aborted=[r["run"] for r in manifest if r["aborted"]],
                       unsettled=[r["run"] for r in manifest
                                  if not r["recentre_settled"]]),
                  stream, indent=2, sort_keys=True)
    driver.stop()
    print("\n%d runs written to %s" % (len(manifest), out))
    bad = [r["run"] for r in manifest if r["aborted"]]
    if bad:
        print("ABORTED: %s" % ", ".join(bad))
    print("ALL DONE")


if __name__ == "__main__":
    main()
