#!/usr/bin/env python3
"""Paired closed-loop trials: does a better forward model hold the tool stiller?

The arm holds a world-frame point with the deployed Cartesian PID stack while
the gantry shakes its base. The arm's inertial feedforward reads one topic,
/gantry/base_linear_acceleration, which is supposed to carry the acceleration
the base is actually undergoing. That topic is the only thing that changes
between groups. The controller, its gains, the alignment threshold, the world
target, the start pose, the disturbance waveform and its initial phase, the
sample rates and the limits are identical everywhere.

Groups:

  none      nothing is published, so the feedforward never sees a fresh sample
            and switches itself off. Context for how large the whole effect is,
            not one of the prediction groups.
  deployed  the commanded acceleration through the second-order velocity loop
            at 20.61 Hz and damping 0.25. This is what ships today, and it is
            the main baseline.
  aligned   the same filter with the delay refitted offline, and nothing else
            changed. Stage 1 found this was the single largest offline
            improvement available.
  learned   the small network's prediction, turned into an acceleration. See
            inference.Predictor for how, and for why that is a derived quantity
            rather than something the network was trained to emit.

Pairing. A trial is one whole run of one group on one condition. Repetitions
cycle the group order, so a slow drift over the session cannot line up with one
group. Everything is scored per trial and paired by (condition, repetition), so
two groups are always compared on runs that sit next to each other in time.

Why the repetitions matter here. Stage 1 measured several milliseconds of
run-to-run jitter between publishing a command and seeing the base move, worth
about 0.2 mm of position error at a 200 ms horizon. `deployed` and `aligned`
differ by a deliberate 2.1 ms, which is the same size. A single pair cannot
separate them; the point of repeating is to average that jitter down.

Usage:  closed_loop.py <output dir> [--models DIR] [--repeats N]
                       [--conditions a,b,c] [--groups a,b,c]
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys
from xml.etree import ElementTree

import numpy as np

import actionlib
import rospkg
import rosparam
import rospy
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from controller_manager_msgs.srv import LoadController, SwitchController
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from tf.transformations import quaternion_matrix
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dataset      # noqa: E402
import profiles     # noqa: E402
from inference import Predictor   # noqa: E402

ARM = "sim_cartesian_velocity_controller_sim"
GANTRY = "gantry_velocity_controller"
TRAJECTORY = "arm_joint_controller"
ARM_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
AXES = ("x", "y", "z", "r")
AXIS = AXES.index("y")
# The arm pose the trials run at. It matters more than it looks: the deployed
# inertia_feedforward_gain carries -0.75 on Y, which is the picking pose's
# sign. sim_vel_controller.yaml records what that costs at `init` - it "raises
# init's Y displacement RMS by 1.2 to 1.5 %" - so a Y comparison at `init` is
# run where the compensation is known to be slightly harmful and no better
# input to it can help. `1st_reco_start` is where Y actually has authority,
# at a 25 to 27 % reduction.
DEFAULT_POSE = "1st_reco_start"

RATE = profiles.RATE
PRE_ROLL = 2.5          # the learned model needs its history window filled
POST_ROLL = 3.0         # long enough to measure how long recovery takes
SETTLE = 2.0
GROUPS = ("none", "deployed", "aligned", "learned")
# The error bands and dwell that define "recovered", fixed in advance and
# measured at all three rather than at one. Every waveform in the catalogue
# ramps out over a second rather than stopping dead, so a loose band is already
# satisfied at the moment the disturbance ends and discriminates nothing; a
# tight one may never be reached. Reporting the set keeps the choice from being
# load-bearing, and from being made after seeing which band flatters which
# group.
RECOVERY_BANDS_MM = (1.0, 0.2, 0.1)
RECOVERY_DWELL = 0.5


def conditions():
    """The disturbance waveforms, as entries the profiles module can render.

    Most are inside stage 1's training distribution; the sweep is the waveform
    family that was held out there, so the comparison covers both conditions
    the models were fitted on and one no model has seen.

    The inertial feedforward compensates a torque proportional to base
    acceleration, so how much it can possibly be worth is set by how much
    acceleration there is. A 1 Hz tone at 0.30 m/s is only 1.88 m/s², and at
    that level the position feedback already absorbs nearly all of it - the
    whole feedforward is worth about 5 %, which leaves no room to tell two
    predictions of its input apart. The existing comparison video used about
    10.7 m/s² for that reason.

    `tone_3hz` and `tone_5hz` therefore sit at the 4 m/s² cap that stage 1
    collected under, which is the most acceleration available without asking
    the models to extrapolate on amplitude as well. Both are single tones that
    appear in stage 1's training set.
    """
    return {
        "periodic_1hz": dict(family="single", duration=8.0, frequency=1.0,
                             peak=0.30, seen="in training"),
        "tone_3hz": dict(family="single", duration=8.0, frequency=3.0,
                         peak=0.2122, seen="in training"),
        "tone_5hz": dict(family="single", duration=8.0, frequency=5.0,
                         peak=0.1273, seen="in training"),
        "reversal_1s": dict(family="reversal", duration=10.0, half_period=1.0,
                            peak=0.30, seen="in training"),
        "sweep_0.5_8hz": dict(family="chirp", duration=14.0, first=0.5,
                              last=8.0, peak=0.30, seen="held out"),
    }


def waveform(condition):
    run = dict(condition)
    run.pop("seen", None)
    run.update(split="", holdout="", run="")
    t = np.arange(0.0, run["duration"] + 0.5 / RATE, 1.0 / RATE)
    parameters = {k: v for k, v in run.items()
                  if k not in ("family", "split", "holdout", "run")}
    return t, profiles.WAVEFORMS[run["family"]](t, **parameters)


def pose_positions(name):
    package = Path(rospkg.RosPack().get_path("sim_moveit_config"))
    srdf = ElementTree.parse(package / "config" / "sim.srdf")
    pose = srdf.find("./group_state[@name='%s'][@group='manipulator']" % name)
    assert pose is not None, "unknown manipulator pose: %s" % name
    joints = {j.attrib["name"]: float(j.attrib["value"]) for j in pose.findall("joint")}
    return [joints[name] for name in ARM_JOINTS]


class BaseResponse:
    """The deployed gantry velocity loop, transcribed from gantry_disturbance.py.

    Copied rather than imported so that a `delay` can be added without touching
    the shipped node. With delay = 0 and the deployed frequency and damping it
    is arithmetically the same filter the default controller runs.
    """

    def __init__(self, frequency, damping, delay=0.0):
        self.omega = 2.0 * math.pi * frequency
        self.damping = damping
        self.delay = delay
        self.output = 0.0
        self.output_rate = 0.0
        self.last_input = None

    def __call__(self, acceleration, time_step):
        if self.last_input is None or time_step <= 0.0:
            self.last_input = acceleration
            return self.output
        half = 0.5 * time_step
        stiffness = half * self.omega * self.omega
        decay = 2.0 * half * self.damping * self.omega
        determinant = 1.0 + decay + half * stiffness
        first = self.output + half * self.output_rate
        second = (-stiffness * self.output + (1.0 - decay) * self.output_rate
                  + stiffness * (self.last_input + acceleration))
        self.output = ((1.0 + decay) * first + half * second) / determinant
        self.output_rate = (-stiffness * first + second) / determinant
        self.last_input = acceleration
        return self.output


class Recorder:
    def __init__(self):
        self.base = []
        self.tip = []
        self.published = []
        self.base_pose = None
        self.base_velocity = 0.0
        rospy.Subscriber("/base_pose_ground_truth", Odometry, self._base,
                         queue_size=400, tcp_nodelay=True)
        rospy.Subscriber("/ee_pose_ground_truth", Odometry, self._tip,
                         queue_size=200, tcp_nodelay=True)

    def _base(self, msg):
        place = msg.pose.pose.position
        self.base_pose = msg.pose.pose
        self.base_velocity = msg.twist.twist.linear.y
        self.base.append((msg.header.stamp.to_sec(), place.x, place.y, place.z,
                          msg.twist.twist.linear.y))

    def _tip(self, msg):
        place, turn = msg.pose.pose.position, msg.pose.pose.orientation
        self.tip.append((msg.header.stamp.to_sec(), place.x, place.y, place.z,
                         turn.x, turn.y, turn.z, turn.w))

    @property
    def y(self):
        return self.base[-1][2] if self.base else None


def world_to_base(pose):
    q = [pose.orientation.x, pose.orientation.y, pose.orientation.z,
         pose.orientation.w]
    if not all(math.isfinite(v) for v in q) or sum(v * v for v in q) <= 0.0:
        return None
    return quaternion_matrix(q)[:3, :3].T


def tip_metrics(tip, reference, begin, end):
    """World-frame position and orientation error over a window."""
    trace = np.asarray([row for row in tip if begin <= row[0] <= end], dtype=float)
    if len(trace) < 5:
        return None
    time = trace[:, 0] - begin
    displacement = 1000.0 * np.linalg.norm(trace[:, 1:4] - reference[:3], axis=1)
    rotations = trace[:, 4:]
    cosine = (np.abs(rotations @ reference[3:])
              / (np.linalg.norm(rotations, axis=1) * np.linalg.norm(reference[3:])))
    angle = np.degrees(2.0 * np.arccos(np.clip(cosine, 0.0, 1.0)))
    span = time[-1] - time[0]
    return dict(
        samples=len(trace),
        position_rms_mm=float(np.sqrt(np.trapz(displacement ** 2, time) / span)),
        position_p95_mm=float(np.percentile(displacement, 95)),
        position_peak_mm=float(displacement.max()),
        orientation_rms_deg=float(np.sqrt(np.trapz(angle ** 2, time) / span)),
        orientation_peak_deg=float(angle.max()))


def recovery_time(tip, reference, disturbance_end, limit):
    """How long after the disturbance stops before the tool stays inside the band.

    Defined in advance: the first instant after which the world-frame position
    error stays below `limit` for RECOVERY_DWELL continuously. Returns
    None if it never does within the window recorded, which is itself a result.
    """
    trace = np.asarray([row for row in tip if row[0] >= disturbance_end], dtype=float)
    if len(trace) < 5:
        return None
    time = trace[:, 0] - disturbance_end
    error = 1000.0 * np.linalg.norm(trace[:, 1:4] - reference[:3], axis=1)
    inside = error < limit
    start = None
    for index, ok in enumerate(inside):
        if not ok:
            start = None
            continue
        if start is None:
            start = index
        if time[index] - time[start] >= RECOVERY_DWELL:
            return float(time[start])
    return None


def write_rows(path, rows):
    if not rows:
        return
    fields = []
    for row in rows:
        fields.extend(key for key in row if key not in fields)
    with Path(path).open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, restval="")
        writer.writeheader()
        writer.writerows(rows)


def write_trace(path, header, rows):
    with Path(path).open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        for row in rows:
            writer.writerow(["%.9g" % v for v in row])


class Trial:
    """Drives one group over one condition, and records what happened."""

    def __init__(self, recorder, command_pub, acceleration_pub, fits, models_dir):
        self.recorder = recorder
        self.command = command_pub
        self.acceleration = acceleration_pub
        self.fits = fits
        self.predictors = {}
        self.models_dir = Path(models_dir) if models_dir else None

    def predictor(self, name):
        if name not in self.predictors:
            path = self.models_dir / ("model_%s.json" % name)
            self.predictors[name] = Predictor(path, RATE, dataset.FUTURE_TAPS)
        return self.predictors[name]

    def send(self, velocity, acceleration, stamp):
        message = Float64MultiArray()
        message.data = [0.0] * len(AXES)
        message.data[AXIS] = float(velocity)
        self.command.publish(message)
        if acceleration is None:
            return
        rotation = world_to_base(self.recorder.base_pose)
        if rotation is None:
            return
        out = Vector3Stamped()
        out.header.stamp = stamp
        out.header.frame_id = "base_link"
        out.vector.x, out.vector.y, out.vector.z = acceleration * rotation[:, AXIS]
        self.acceleration.publish(out)

    def run(self, group, condition, directory, phase_slot=None):
        t, velocity = waveform(condition)
        step = 1.0 / RATE
        # The command acceleration, as the shipped node computes it: the
        # derivative of the velocity it is about to publish.
        commanded = np.gradient(velocity, t)
        filt = None
        predictor = None
        if group == "deployed":
            filt = BaseResponse(20.61, 0.25)
        elif group == "aligned":
            filt = BaseResponse(20.61, 0.25, self.fits["delay only"]["delay"])
        elif group == "learned":
            predictor = self.predictor("mlp_narx")

        def ahead(seconds, now):
            return float(np.interp(now + seconds, t, velocity, left=0.0, right=0.0))

        first_base, first_tip = len(self.recorder.base), len(self.recorder.tip)
        published = []
        start = rospy.Time.now()
        # Start every trial at the same phase inside the 40 ms frame that the
        # 1 ms physics step, the 200 Hz base publisher, the 125 Hz arm
        # publisher and the 250 Hz PID loop all share. Without this a trial
        # lands at an arbitrary sub-frame offset, the disturbance meets each
        # loop at a different point in its cycle, and the tool error moves by
        # far more between two runs of the same group than between groups.
        # bench.py in the neighbouring experiment does the same thing and
        # records what it is worth: the median paired difference fell from
        # 0.98 to 0.17 percentage points.
        if phase_slot is not None:
            frame_ns = 40_000_000
            tick = ((start.to_nsec() // frame_ns + 1) * frame_ns
                    + int(phase_slot) * 1_000_000)
            start = rospy.Time(0, tick)
            rospy.sleep(start - rospy.Time.now())
        rate = rospy.Rate(RATE)
        if phase_slot is not None:
            rate.last_time = start

        # Pre-roll at zero command, so the learned model's history window is
        # full of real measurements before the disturbance starts.
        while not rospy.is_shutdown():
            stamp = rospy.Time.now()
            elapsed = (stamp - start).to_sec() - PRE_ROLL
            if elapsed > t[-1] + POST_ROLL:
                break
            if elapsed < 0.0:
                value, raw = 0.0, 0.0
            elif elapsed > t[-1]:
                value, raw = 0.0, 0.0
            else:
                value = float(np.interp(elapsed, t, velocity))
                raw = float(np.interp(elapsed, t, commanded))

            if predictor is not None:
                predictor.push(self.recorder.base[-1][2] if self.recorder.base else 0.0,
                               self.recorder.base_velocity, value)

            if group == "none":
                out = None
            elif filt is not None:
                # The delayed filter is fed the command it would have seen that
                # much earlier, which is what a transport delay is.
                shifted = raw
                if filt.delay:
                    when = elapsed - filt.delay / RATE
                    shifted = (float(np.interp(when, t, commanded))
                               if 0.0 <= when <= t[-1] else 0.0)
                out = filt(shifted, step)
            else:
                out = predictor.acceleration(lambda s: ahead(s, elapsed),
                                             self.recorder.base_velocity)
            if out is not None:
                published.append((stamp.to_sec(), out))
            self.send(value, out, stamp)
            rate.sleep()

        for _ in range(10):
            self.send(0.0, 0.0 if group != "none" else None, rospy.Time.now())
            rospy.sleep(step)

        base = self.recorder.base[first_base:]
        tip = self.recorder.tip[first_tip:]
        write_trace(directory / "base.csv", ["t", "x", "y", "z", "vy"], base)
        write_trace(directory / "ee.csv",
                    ["t", "x", "y", "z", "qx", "qy", "qz", "qw"], tip)
        write_trace(directory / "published.csv", ["t", "ay"], published)
        return dict(start=start.to_sec(),
                    disturbance_begin=start.to_sec() + PRE_ROLL,
                    disturbance_end=start.to_sec() + PRE_ROLL + t[-1],
                    base=base, tip=tip, published=published)


def start_controllers(hold, pose):
    config = Path(rospkg.RosPack().get_path("sim_bringup")) / "config" / ("%s.yaml" % GANTRY)
    for content, namespace in rosparam.load_file(str(config)):
        rosparam.upload_params(namespace, content)
    rospy.wait_for_service("/controller_manager/load_controller", timeout=180.0)
    load = rospy.ServiceProxy("/controller_manager/load_controller", LoadController)
    switch = rospy.ServiceProxy("/controller_manager/switch_controller", SwitchController)
    assert load(GANTRY).ok, "could not load %s" % GANTRY
    assert switch([GANTRY], [], 2, False, 5.0).ok, "could not start %s" % GANTRY

    client = actionlib.SimpleActionClient("/%s/follow_joint_trajectory" % TRAJECTORY,
                                          FollowJointTrajectoryAction)
    assert client.wait_for_server(rospy.Duration(90)), "no trajectory action server"
    goal = FollowJointTrajectoryGoal()
    goal.trajectory.joint_names = ARM_JOINTS
    goal.trajectory.points = [JointTrajectoryPoint(positions=pose_positions(pose),
                                                   time_from_start=rospy.Duration(4.0))]
    goal.goal_time_tolerance = rospy.Duration(3.0)
    client.send_goal(goal)
    assert client.wait_for_result(rospy.Duration(25.0)), "arm did not reach %s" % pose
    assert switch([ARM], [TRAJECTORY], 2, False, 5.0).ok, "could not start %s" % ARM
    rospy.sleep(1.5)

    state = rospy.wait_for_message("/%s/ee_state" % ARM, Odometry, timeout=30)
    target = PoseStamped(header=state.header, pose=state.pose.pose)
    target.header.frame_id = "pid"
    hold.publish(target)
    rospy.sleep(SETTLE)
    rospy.loginfo("holding the world target set from the %s pose", pose)


def recentre(trial, recorder):
    rate = rospy.Rate(RATE)
    deadline = rospy.Time.now() + rospy.Duration(60.0)
    inside = 0
    while not rospy.is_shutdown() and rospy.Time.now() < deadline:
        y = recorder.y
        if y is None:
            rate.sleep()
            continue
        if abs(y) <= 0.002:
            inside += 1
            if inside >= RATE // 4:
                break
        else:
            inside = 0
        trial.send(float(np.clip(-0.8 * y, -0.25, 0.25)), None, rospy.Time.now())
        rate.sleep()
    for _ in range(10):
        trial.send(0.0, None, rospy.Time.now())
        rospy.sleep(1.0 / RATE)
    rospy.sleep(1.0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out")
    parser.add_argument("--models", default=str(Path(__file__).resolve().parent / "results"))
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--conditions", default="")
    parser.add_argument("--groups", default=",".join(GROUPS))
    parser.add_argument("--pose", default=DEFAULT_POSE)
    parser.add_argument("--max-update-rate", type=float, default=0.0,
                        help="physics steps per second; below 1/time_step this "
                             "slows the simulation down. 0 leaves it alone. "
                             "Only the learned group reads the measurement "
                             "inside its loop, so only it can be affected by "
                             "how much wall time a simulated step gets - which "
                             "makes this the control for whether its closed-"
                             "loop score is about the model or about the rig.")
    args = parser.parse_args(rospy.myargv()[1:])

    out = Path(args.out)
    (out / "trials").mkdir(parents=True, exist_ok=True)
    catalogue = conditions()
    if args.conditions:
        catalogue = {k: v for k, v in catalogue.items()
                     if k in args.conditions.split(",")}
    groups = [g for g in args.groups.split(",") if g in GROUPS]
    assert catalogue and groups, "nothing to run"

    with (Path(args.models) / "second-order-fits.json").open() as stream:
        fits = json.load(stream)

    rospy.init_node("forward_model_closed_loop", anonymous=True)
    assert rospy.get_param("/regulate_in_world") is True, \
        "the PID stack must be regulating in world for this comparison"
    assert rospy.get_param("/%s/inertia_feedforward" % ARM) is True, \
        "the inertial feedforward must be enabled; the groups vary its input"

    recorder = Recorder()
    hold = rospy.Publisher("/now_equilibrium", PoseStamped, queue_size=1, latch=True)
    command = rospy.Publisher("/%s/command" % GANTRY, Float64MultiArray,
                              queue_size=1, tcp_nodelay=True)
    acceleration = rospy.Publisher("/gantry/base_linear_acceleration", Vector3Stamped,
                                   queue_size=1, tcp_nodelay=True)
    rospy.on_shutdown(lambda: command.publish(
        Float64MultiArray(data=[0.0] * len(AXES))))

    deadline = rospy.Time.now() + rospy.Duration(300)
    while (not recorder.base or not recorder.tip) and rospy.Time.now() < deadline:
        rospy.sleep(0.2)
    assert recorder.base and recorder.tip, "no ground truth"
    start_controllers(hold, args.pose)
    if args.max_update_rate > 0:
        from gazebo_msgs.srv import GetPhysicsProperties, SetPhysicsProperties
        rospy.wait_for_service("/gazebo/get_physics_properties", timeout=30.0)
        current = rospy.ServiceProxy("/gazebo/get_physics_properties",
                                     GetPhysicsProperties)()
        rospy.wait_for_service("/gazebo/set_physics_properties", timeout=30.0)
        applied = rospy.ServiceProxy("/gazebo/set_physics_properties",
                                     SetPhysicsProperties)(
            time_step=current.time_step, max_update_rate=args.max_update_rate,
            gravity=current.gravity, ode_config=current.ode_config)
        assert applied.success, applied.status_message
        rospy.loginfo("physics throttled to %g steps/s, target real-time "
                      "factor %.3f", args.max_update_rate,
                      args.max_update_rate * current.time_step)
    for _ in range(200):
        if command.get_num_connections() and acceleration.get_num_connections():
            break
        rospy.sleep(0.05)
    assert command.get_num_connections(), "nobody is listening to the gantry command"

    trial = Trial(recorder, command, acceleration, fits, args.models)
    reference = np.array(recorder.tip[-1][1:], dtype=float)
    rospy.loginfo("world target at %s", np.round(reference[:3], 4))

    rows = []
    total = len(catalogue) * len(groups) * args.repeats
    done = 0
    for repeat in range(args.repeats):
        for name, condition in catalogue.items():
            # Rotate the group order every repetition, so no group always runs
            # first and inherits the same settled state.
            order = [groups[(i + repeat) % len(groups)] for i in range(len(groups))]
            # One phase slot per repetition, shared by every group in it. The
            # pair is then two runs that meet the control loops identically,
            # which is what makes the difference between them readable; across
            # repetitions the slot walks the 40 ms frame, so the answer is not
            # specific to one phase.
            slot = (repeat * 8) % 40
            for group in order:
                label = "%s__%s__r%d" % (name, group, repeat)
                directory = out / "trials" / label
                directory.mkdir(parents=True, exist_ok=True)
                before = np.array(recorder.tip[-1][1:], dtype=float)
                offset = 1000.0 * float(np.linalg.norm(before[:3] - reference[:3]))

                result = trial.run(group, condition, directory,
                                   phase_slot=slot)
                during = tip_metrics(result["tip"], reference,
                                     result["disturbance_begin"],
                                     result["disturbance_end"])
                recoveries = {}
                for band in RECOVERY_BANDS_MM:
                    value = recovery_time(result["tip"], reference,
                                          result["disturbance_end"], band)
                    recoveries["recovery_%gmm_s" % band] = (
                        value if value is not None else "")
                after = recoveries["recovery_0.2mm_s"]
                after = after if after != "" else None
                base = np.asarray(result["base"], dtype=float)
                window = ((base[:, 0] >= result["disturbance_begin"])
                          & (base[:, 0] <= result["disturbance_end"]))
                published = np.asarray(result["published"], dtype=float)

                row = dict(trial=label, condition=name, group=group, repeat=repeat,
                           seen=condition["seen"], phase_slot_ms=slot,
                           start_offset_mm=offset,
                           base_travel_mm=float(1000 * (base[window, 2].max()
                                                        - base[window, 2].min())),
                           base_velocity_rms=float(np.sqrt(np.mean(
                               base[window, 4] ** 2))),
                           base_velocity_peak=float(np.max(np.abs(base[window, 4]))),
                           published_rms=float(np.sqrt(np.mean(published[:, 1] ** 2)))
                           if len(published) else 0.0,
                           published_samples=len(published),
                           **recoveries, **(during or {}))
                rows.append(row)
                done += 1
                rospy.loginfo("[%d/%d] %-34s tip RMS %7.3f mm  peak %7.3f  "
                              "rot RMS %6.3f deg  recovery(0.2mm) %s  base RMS %.4f",
                              done, total, label,
                              row.get("position_rms_mm", float("nan")),
                              row.get("position_peak_mm", float("nan")),
                              row.get("orientation_rms_deg", float("nan")),
                              "%.2f s" % after if after is not None else "never",
                              row["base_velocity_rms"])
                write_rows(out / "trials.csv", rows)
                recentre(trial, recorder)

    with (out / "session.json").open("w") as stream:
        json.dump(dict(groups=groups, repeats=args.repeats,
                       conditions={k: {a: b for a, b in v.items()}
                                   for k, v in catalogue.items()},
                       pose=args.pose, rate_hz=RATE,
                       max_update_rate=args.max_update_rate,
                       pre_roll_s=PRE_ROLL, post_roll_s=POST_ROLL,
                       recovery_bands_mm=list(RECOVERY_BANDS_MM),
                       recovery_dwell_s=RECOVERY_DWELL,
                       second_order_fits=fits,
                       world_target=reference.tolist(),
                       trials=len(rows)), stream, indent=2, sort_keys=True)
    print("\n%d trials written to %s" % (len(rows), out))
    print("ALL DONE")


if __name__ == "__main__":
    main()
