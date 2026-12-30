#!/usr/bin/env python3
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
"""Run a Stage 5 block: one controller mode over the whole condition grid.

Stage 4's `verify_six_dof_feedforward.py` ran six stimuli against one mode and
latched its own hold target while doing it. This runs the grid in
`cases_stage5.py` - nineteen conditions by default - and takes the target from
a file instead, so that the three modes of a block are compared at the same
target rather than at three targets that happen to be close.

WHAT IS HELD IDENTICAL ACROSS THE THREE MODES, AND HOW IT IS SHOWN

  disturbance   The waveform YAMLs are generated once per block by
                `cases_stage5.py --write` and launched from that one
                directory by all three modes. Each run records the SHA-256 of
                every file it launched, so `analyze_stage5.py` can refuse to
                pair runs that did not get the same stimulus instead of
                assuming they did.
  seed          Carried inside those files; recorded per case.
  target        Each mode latches and is scored against its own handover
                pose, which is Stage 4's behaviour and, measured, the only
                sound choice here. See THE TARGET, below.
  initial pose  Every mode drives to the same SRDF `init` pose through the
                trajectory controller before handover. The Cartesian
                controller is not running yet at that point, so the mode
                cannot influence where the arm starts; what it can do is
                settle a little differently, and `arm_pin_offset_mm`,
                `arm_pin_offset_mrad` and `initial_joint_delta_rad` report how
                far this run's own measured handover state sat from the pinned
                one. They are diagnostics, not corrections: nothing is
                adjusted to make them zero.
  scored window Taken from the manifest - `score_start` after the first
                stamped stimulus sample, `score_duration` long - so it is the
                same arithmetic on the same waveform in every mode. Both
                bounds and the sample counts are recorded.

THE TARGET, AND WHY IT IS NOT SHARED

The obvious way to compare three modes at "the same target" is to let one of
them latch its handover pose and make the other two hold that. This was built
that way, run, and measured, and it is wrong. The numbers, from the Stage 5
smoke run at seed 60241:

    mode      settled from the reference    zero-case position RMS
    off                        0.00 mm                    2.60 mm
    legacy                     2.15 mm                    7.83 mm
    six_dof                    0.25 mm                    3.18 mm

Legacy's 7.83 mm is not disturbance rejection. Its error over that window was
mean (4.75, 2.79, -5.57) mm with a standard deviation of (0.008, 0.020,
0.008) mm: the arm sat still, 7.8 mm from a pose it had never occupied. Each
mode runs in its own Gazebo instance, each instance settles the init pose a
little differently - here shoulder_pan rested at +1.85 mrad in one run and
-2.23 mrad in another, 4.1 mrad apart, which is 2.1 mm at the tip - and these
joints are springs with no integral term, so commanding one of them 2.1 mm
away from its rest point buys a permanent offset rather than a move. The
Cartesian loop's finite stiffness then turned 2.1 mm of command into 7.8 mm
of measured error.

That offset is a draw, not a property of the law: 2.15 mm for legacy and
0.25 mm for six_dof on the same three runs. It lands directly on top of
effects of a few tenths of a millimetre, which is the size of what Stage 5
exists to resolve. Pinning does not make the comparison fair; it adds a large
random per-mode bias to it.

So each mode holds where it settled and is scored against that, and the
question each metric answers is "how far did this law let the tip drift from
the pose it was asked to hold" - which is the question worth asking, and the
one Stage 4 asked. What the modes genuinely share is the stimulus, the seed,
the window and the commanded init pose.

What replaces the guarantee is a measurement. `arm_ref_offset_mm`,
`arm_ref_offset_mrad` and `ref_joint_delta_rad` record how far this run
settled from the reference run's conditions, whether or not anything is being
held from them, and `analyze_stage5.py` reports the spread across the modes of
a block. A condition that is measured and reported beats one that is forced
and then quietly distorts the result.

Two things reduce the spread rather than hide it. The arm is held until the
slowest joint stops drifting before anything is latched - see `settle`; the
trajectory action reports success well before shoulder_pan has stopped, and
latching through that was most of the 4.1 mrad. And the commanded init pose
is identical in every run, so what is left is the plant's own scatter.

`--pin-target` still exists, with `--shared`, for reproducing the above or
for a plant where it is defensible. It warns when used.

WHAT IS MEASURED

Everything Stage 4 recorded, under the same column names and the same
arithmetic, so its rows stay comparable - plus, per the Stage 5 brief:

  position      per-axis RMS and peak as well as the norm, so an error can be
                attributed to an axis rather than to a magnitude.
  orientation   the total angle Stage 4 reported, and the error rotation
                vector's three world components beside it.
  cross-axis    the position error on the translation axes this case does not
                drive, and the orientation error about the rotation axes it
                does not drive. Blank when the case drives all of them. This
                is the number a feedforward law can make worse without moving
                the norm much, and nothing in Stage 4 reported it.
  velocity      tip linear and angular rate from the ground-truth twist, and
                joint speed from /joint_states.
  control       the four weighted torque contributions and the bounded sum, as
                RMS and peak; the inertial position offset; the measured joint
                effort; the rate of change of the final joint command, which
                is what chatter shows up in; and the clip count accumulated
                inside the window.

A case that throws is recorded as a failure and the block carries on. A block
is forty minutes of simulator time and one gating anomaly in case nine is not
a reason to lose cases ten to nineteen. Exit status is non-zero if anything
failed, and the summary CSV is rewritten after every case so a kill leaves
the cases that did finish behind.
"""
import argparse
from collections import Counter, deque
import csv
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import rospkg
import rospy
import tf
import tf.transformations as tft
import yaml
import actionlib
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectoryPoint
from sim_bringup.msg import BaseMotionState
from sim_cartesian_velocity_control.msg import InertialFeedforwardState

ARM = 'sim_cartesian_velocity_controller_sim'
TRAJECTORY = 'arm_joint_controller'
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# Below this a torque counts as zero. Stage 4's value, kept so its off-mode
# and zero-case checks mean the same thing here.
NEGLIGIBLE = 1e-3

# The world axis each rotation joint turns about, for the cross-axis split.
# Every joint between world and base_link has rpy 0 - see
# sim/sim_description/urdf/xacro/main.xacro - so roll, pitch and yaw are world
# X, Y and Z and an error rotation vector's components index straight into
# them. True for the small excursions here; it is not a general Euler mapping.
ROTATION_AXIS_INDEX = {'roll': 0, 'pitch': 1, 'yaw': 2}
TRANSLATION_AXIS_INDEX = {'x': 0, 'y': 1, 'z': 2}

# The gantry's own joints, driven by velocity command with no position loop
# anywhere in the stack. See rehome().
GANTRY_TRANSLATION = ('x_joint', 'y_joint', 'z_joint')
# /gantry_attitude_controller is a JointGroupPositionController, and its
# command order is the one in gantry_velocity_controller_6dof.yaml: r (yaw),
# then pitch, then roll. There is no yaw_joint; yaw is r_joint. The
# disturbance node sends sample.position[::-1] for the same reason.
GANTRY_ATTITUDE = ('r_joint', 'pitch_joint', 'roll_joint')


def stage4():
    """The Stage 4 runner, imported by path for the helpers it already has.

    Importing rather than copying keeps one definition of how a pose, a stamp
    or a CSV row is read, so the two stages cannot drift into reporting
    subtly different things under the same column name. Nothing is called that
    touches the simulator; `main()` there is not run.
    """
    path = Path(__file__).resolve().parent/'verify_six_dof_feedforward.py'
    spec = importlib.util.spec_from_file_location('verify_six_dof_feedforward', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


HELPERS = stage4()
srdf_pose = HELPERS.srdf_pose
peak = HELPERS.peak
vector = HELPERS.vector
pose_vector = HELPERS.pose_vector
stamp = HELPERS.stamp
write_rows = HELPERS.write_rows


def rms(values):
    values = np.asarray(values, dtype=float)
    if values.size == 0:
        return 0.0
    return float(np.sqrt(np.mean(values**2)))


def recovery_metrics(times, errors_mm, start, end, tolerance_mm, hold_s):
    """Find the first in-tolerance sample backed by a full steady interval."""
    result = dict(recover_status='not_applicable', recover_s='',
                  recover_entered_s='', recover_residual_mm='')
    if start is None:
        return result

    post = (times >= start) & (times < end)
    times, errors_mm = times[post], errors_mm[post]
    # Ground-truth pose normally arrives at 50 Hz. Allow short drops but
    # distinguish a missing trace or a longer gap from a measured timeout.
    steps = np.diff(np.r_[start, times, end])
    if (not len(times) or not np.all(np.isfinite(errors_mm))
            or np.any(steps < 0.0) or np.any(steps > 0.10)):
        result['recover_status'] = 'incomplete'
        return result

    result.update(recover_status='timeout', recover_residual_mm=float(errors_mm[-1]))
    inside_since = None
    for time, error in zip(times, errors_mm):
        if error >= tolerance_mm:
            inside_since = None
            continue
        if inside_since is None:
            inside_since = time
        if result['recover_entered_s'] == '':
            result['recover_entered_s'] = float(time - start)
        if time - inside_since >= hold_s - 1e-9:
            result.update(recover_status='recovered', recover_s=float(inside_since - start))
            break
    return result


def norm_rms(rows):
    """RMS of the Euclidean norm of a sequence of vectors."""
    rows = np.asarray(rows, dtype=float)
    if rows.size == 0:
        return 0.0
    return float(np.sqrt(np.mean(np.sum(rows**2, axis=1))))


def norm_peak(rows):
    rows = np.asarray(rows, dtype=float)
    if rows.size == 0:
        return 0.0
    return float(np.max(np.linalg.norm(rows, axis=1)))


def field_rms(rows, name):
    """RMS over joints and samples of one float64[] diagnostics field."""
    if not rows:
        return 0.0
    return rms(np.array([getattr(row, name) for row in rows]).ravel())


def arm_columns(messages, field):
    """One /joint_states field for the six arm joints, with its stamps.

    Returns (stamps, values) with values shaped (samples, 6) in JOINTS order.

    /joint_states carries the whole model - in this bringup thirteen joints,
    the gantry's three prismatic drives and the gripper knuckle among them -
    so the arrays are indexed by name. Taking them whole would add a 0.08 m/s
    gantry velocity to a 0.01 rad/s joint rate and call the sum a joint speed.
    Indexed per message, because nothing promises the order is stable.
    """
    stamps, rows = [], []
    for message in messages:
        values = getattr(message, field)
        if not values or len(values) != len(message.name):
            continue
        places = dict(zip(message.name, values))
        if all(joint in places for joint in JOINTS):
            stamps.append(stamp(message))
            rows.append([places[joint] for joint in JOINTS])
    return np.asarray(stamps, dtype=float), np.asarray(rows, dtype=float)


def differentiate(stamps, values):
    """d(values)/dt on the published stamps, dropping non-advancing samples."""
    if len(stamps) < 2:
        return np.zeros((1, values.shape[1] if values.ndim == 2 else 1))
    steps = np.diff(stamps)
    good = steps > 0
    if not good.any():
        return np.zeros((1, values.shape[1]))
    return (np.diff(values, axis=0)[good].T/steps[good]).T


def joint_rates(messages):
    """Arm joint speed, differenced from the published position.

    Returns (differenced, reported). The differenced one is the headline.

    /joint_states' own `velocity` field is not usable in this simulation. In
    the Stage 5 smoke run, shoulder_pan reported 7.38 rad/s RMS and a 8.81
    rad/s peak while the position it publishes in the same message moved
    14.6 mrad peak to peak over the entire scored window; differencing that
    position gives 0.050 rad/s. A factor of 150, on a joint that is visibly
    holding still. Whatever the Gazebo velocity interface reports there, it is
    not the rate of change of the position beside it.

    The position trace is self-consistent and agrees with the tip motion, so
    the rate is taken from it. The reported figure is recorded alongside
    rather than discarded: a column that disagrees with its neighbour by two
    orders of magnitude is evidence about the interface, and silently
    dropping it would leave the next person to rediscover this.
    """
    stamps, position = arm_columns(messages, 'position')
    _, reported = arm_columns(messages, 'velocity')
    if position.size == 0:
        return np.zeros((1, 6)), reported
    return differentiate(stamps, position), reported


def low_pass(rows, samples=25):
    """Moving average over `samples`, column by column. 25 at 200 Hz is ~8 Hz.

    The fitted base state carries real sample-to-sample attitude jitter - its
    own docstring says so - and in the Stage 5 smoke run 56 % of the zero
    case's angular-rate power sat above 8 Hz. An RMS taken over the raw trace
    therefore mixes "the base moved" with "the fit is noisy", and those two
    want different responses. Both are reported.
    """
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or len(rows) < samples:
        return rows
    kernel = np.ones(samples)/samples
    return np.stack([np.convolve(rows[:, i], kernel, mode='valid')
                     for i in range(rows.shape[1])], axis=1)


def quiesce(deadline_s, tolerance_rad, window_s=2.0):
    """Wait after handover for the base attitude to stop moving.

    Returns (seconds waited, worst excursion over the final window, quiet?).

    The six-axis profile leaves a lightly damped mode between the softened
    shoulder_pan and the gantry's yaw, and handing the arm to the Cartesian
    controller excites it. How much it rings is not reproducible: across three
    runs of the same configuration the zero case's fitted angular rate came
    out at 3.9, 6.2 and 48.6 mrad/s, and in the third the base attitude
    wandered 7.4 mrad instead of 1.3. Measured from a plant that is still
    ringing, the no-disturbance case reports the ring rather than the floor it
    exists to establish, and the ring lands in the first stimulus case too.

    So the first case waits for quiet instead of assuming it. What is reached
    is recorded either way: a run that times out here is still run, and says
    so, rather than being silently averaged in with the quiet ones.
    """
    history = []
    start = rospy.Time.now().to_sec()
    worst = float('inf')
    while not rospy.is_shutdown():
        now = rospy.Time.now().to_sec()
        try:
            message = rospy.wait_for_message('/gantry/base_motion_state',
                                             BaseMotionState, timeout=5.0)
        except rospy.ROSException:
            break
        history.append((now, pose_vector(message.pose)[1]))
        history = [(t, q) for t, q in history if now - t <= window_s]
        if len(history) > 40 and now - start >= window_s:
            first = history[0][1]
            worst = max(float(np.linalg.norm(rotation_vector(q, first)))
                        for _, q in history)
            if worst < tolerance_rad:
                return now - start, worst, True
        if now - start > deadline_s:
            return now - start, worst, False
    return rospy.Time.now().to_sec() - start, worst, False


def settle(deadline_s, tolerance_rad, window_s=1.5):
    """Hold until the arm stops drifting, and report what it reached.

    Returns (seconds waited, worst drift over the final window, settled?).

    The handover pose has to be latched from an arm that has stopped moving,
    and after the trajectory controller reports success it has not. The six-
    axis profile softens shoulder_pan to keep it from ringing against yaw, so
    that joint is the slowest, and in the smoke run it was still 4.1 mrad
    apart between two runs of the same commanded pose - 2.1 mm at the tip.
    Latching through that spread is what made a shared target inject a
    standing error larger than the effects being measured.

    Drift is the peak-to-peak of each arm joint over a trailing window, which
    catches a slow one-way creep that a sample-to-sample difference would
    read as zero.
    """
    from sensor_msgs.msg import JointState
    history = []
    start = rospy.Time.now().to_sec()
    worst = float('inf')
    while not rospy.is_shutdown():
        now = rospy.Time.now().to_sec()
        try:
            message = rospy.wait_for_message('/joint_states', JointState, timeout=5.0)
        except rospy.ROSException:
            break
        places = dict(zip(message.name, message.position))
        if all(joint in places for joint in JOINTS):
            history.append((now, [places[joint] for joint in JOINTS]))
        history = [(t, q) for t, q in history if now - t <= window_s]
        if len(history) > 10 and now - start >= window_s:
            block = np.asarray([q for _, q in history])
            worst = float(np.max(block.max(axis=0) - block.min(axis=0)))
            if worst < tolerance_rad:
                return now - start, worst, True
        if now - start > deadline_s:
            return now - start, worst, False
        rospy.sleep(0.05)
    return rospy.Time.now().to_sec() - start, worst, False


def gantry_places():
    """The gantry's own joint positions, by name."""
    from sensor_msgs.msg import JointState
    message = rospy.wait_for_message('/joint_states', JointState, timeout=15.0)
    return dict(zip(message.name, message.position))


def gantry_offset(places, home):
    """Metres the three prismatic drives sit from `home`."""
    return float(np.linalg.norm([places[j] - home[j] for j in GANTRY_TRANSLATION]))


def rehome(home, publishers, deadline_s=20.0, tolerance_m=1e-4,
           gain=10.0, trim=4.0, speed_cap=0.02, ramp_s=0.6,
           settle_s=8.0, settle_tolerance=0.004, settle_window_s=0.6):
    """Drive the gantry back to the pose it held at the start of the run.

    Returns (seconds, offset before, offset while held, offset after the
    command is released, reached?, settle seconds, settled rate rad/s);
    offsets in m.

    Two offset residuals because they answer different questions. The held one
    is how well the loop closes. The released one is what the case actually
    starts from: the axis resumes sinking the moment the command reaches zero
    and the disturbance node has to own the topic before the case runs. The
    tolerance is checked against the released value, so it is set above that
    floor rather than below it, which is the mistake the always-zero
    `quiesced` flag made.

    The gantry is commanded in velocity on /gantry_velocity_controller/command
    and there is no position loop behind it, so a steady-state velocity error
    integrates into position and never comes back. Under gravity the z drive
    sinks at a constant 0.1038 mm/s - measured identical in the zero, roll,
    trans_x and pulse_rot cases of one block, so it is the drive's own droop
    and not anything the waveform does - which walked the base 23 mm down over
    the nineteen cases of the first sweep. x and y moved 0.03 mm in the same
    run, so this is a z-axis effect.

    A displaced base is not a pairing problem: every mode runs the same
    sequence and reaches each case at the same sag. It is a comparability
    problem. Case 19 ran 23 mm below case 1, at a different arm configuration
    and a different gravity load, so absolute numbers could not be read across
    the grid.

    This closes the missing position loop in the harness, between cases only,
    and leaves the system under test alone: during a case the disturbance node
    owns the command topic and must not be fought for it. The sag therefore
    still runs during a case - about 0.9 mm over a 9 s case - but every case
    now starts from the same place instead of from wherever the previous
    eighteen left it.

    Four phases, in this order for a reason. The first sweep with a re-home
    did phases two and four only, and that cost more than it bought: it
    removed the walk-off but multiplied the per-seed scatter of the paired
    difference by a median 2.66x, because driving the gantry and then dropping
    the command to zero leaves the base moving, by a residual that varied 16
    to 81 mrad/s case to case.

    1. Ramp the attitude command in. That group is a position controller, so
       commanding it straight to home is a step, and the step rings the base -
       it is what produced 29 and 39 mrad/s readings on `pitch` and `yaw` in a
       mode that cannot latch. Interpolating from where it is over ramp_s
       makes the correction continuous.
    2. Close the position loop on the three prismatic drives until the worst
       axis is well inside tolerance.
    3. Wait for the base to go quiet *while still holding position*. This is
       the phase the earlier version did not have. Ringdown from the previous
       case decays here at no cost in sag, because the loop is still holding
       the drives against gravity, and the attitude group is holding its angles
       at home. Waiting after the release instead would buy quiet at 0.1 mm/s
       of sink.
    4. Ramp the velocity command out over ramp_s rather than stepping it to
       zero, so the drives are not kicked on the way out, then hand the topic
       over at exactly zero.

    Phases 3 and 4 are also what makes the recorded pre-case rate comparable
    across modes. The earlier version measured it after a variable number of
    re-home retries, so one mode's value could be post-retry and another's
    pre-retry, and the cross-mode spread that produced is a measurement
    artifact rather than a difference in starting state.
    """
    velocity, attitude = publishers
    start = rospy.Time.now().to_sec()
    before = gantry_offset(gantry_places(), home)
    entry = gantry_places() if attitude is not None else {}
    # Both ends of the interpolation have to exist: `home` for the target and
    # the live reading for the start. /joint_states carries every gantry joint,
    # but a missing name here would be a KeyError in the middle of a sweep.
    attitude_live = (attitude is not None
                     and all(j in home and j in entry for j in GANTRY_ATTITUDE))

    def send_attitude(fraction):
        """Absolute positions, this group takes positions, not corrections."""
        if not attitude_live:
            return
        blend = float(np.clip(fraction, 0.0, 1.0))
        attitude.publish(Float64MultiArray(data=[
            float(entry[j] + blend*(home[j] - entry[j]))
            for j in GANTRY_ATTITUDE]))

    # Proportional alone cannot hold station against a constant sink: it
    # settles at sag_rate/gain, which measured 0.056 mm at gain 3 against the
    # 0.1038 mm/s droop. The integral term carries that bias so the residual
    # is not a function of how fast the axis happens to be sinking. Bounded
    # well under the cap, so a stuck axis cannot wind it up into a lurch.
    bias = {j: 0.0 for j in GANTRY_TRANSLATION}
    bias_cap = speed_cap/2.0
    last = [None]

    def drive(scale=1.0, integrate=True):
        """One pass of the position loop. Returns the worst axis offset."""
        now = rospy.Time.now().to_sec()
        places = gantry_places()
        step = 0.0 if last[0] is None else min(now - last[0], 0.1)
        last[0] = now
        linear = []
        for j in GANTRY_TRANSLATION:
            error = home[j] - places[j]
            if integrate:
                bias[j] = float(np.clip(bias[j] + trim*error*step,
                                        -bias_cap, bias_cap))
            linear.append(scale*float(np.clip(gain*error + bias[j],
                                              -speed_cap, speed_cap)))
        velocity.publish(Float64MultiArray(data=linear))
        return gantry_offset(places, home)

    # Phase 1: bring the attitude group to home continuously.
    ramp_in = rospy.Time.now().to_sec()
    while not rospy.is_shutdown():
        elapsed = rospy.Time.now().to_sec() - ramp_in
        if elapsed >= ramp_s:
            break
        send_attitude(elapsed/ramp_s)
        drive()
        rospy.sleep(0.02)
    send_attitude(1.0)

    # Phase 2: close the loop on the prismatic drives.
    worst = before
    while not rospy.is_shutdown():
        worst = drive()
        send_attitude(1.0)
        if worst < tolerance_m/4.0:
            break
        if rospy.Time.now().to_sec() - start > deadline_s:
            break
        rospy.sleep(0.02)
    held = worst

    # Phase 3: let any ringdown decay under the hold. The command has to keep
    # going out while this waits: a JointGroupVelocityController holds its
    # last command, so going quiet on the topic would leave the drives running
    # at whatever the loop asked for last.
    settle_start = rospy.Time.now().to_sec()
    window = deque()
    rate = float('nan')
    while not rospy.is_shutdown():
        drive()
        send_attitude(1.0)
        now = rospy.Time.now().to_sec()
        try:
            message = rospy.wait_for_message('/gantry/base_motion_state',
                                             BaseMotionState, timeout=1.0)
            window.append((now, float(np.linalg.norm(
                vector(message.twist.angular)))))
        except rospy.ROSException:
            break
        while window and now - window[0][0] > settle_window_s:
            window.popleft()
        covered = window and (window[-1][0] - window[0][0]) >= settle_window_s*0.8
        if covered:
            rate = float(np.median([r for _, r in window]))
            if rate < settle_tolerance:
                break
        if now - settle_start > settle_s:
            break
    settled = rospy.Time.now().to_sec() - settle_start

    # Phase 4: bleed the command out instead of dropping it. No integration
    # here - the error grows as the axis starts to sink, and winding the bias
    # up against a command that is going to zero anyway only adds a kick.
    ramp_out = rospy.Time.now().to_sec()
    while not rospy.is_shutdown():
        elapsed = rospy.Time.now().to_sec() - ramp_out
        if elapsed >= ramp_s:
            break
        drive(scale=1.0 - elapsed/ramp_s, integrate=False)
        rospy.sleep(0.02)
    # Always hand the topic back at exactly zero, whatever happened above.
    velocity.publish(Float64MultiArray(data=[0.0]*len(GANTRY_TRANSLATION)))
    send_attitude(1.0)
    rospy.sleep(0.05)
    after = gantry_offset(gantry_places(), home)
    return (rospy.Time.now().to_sec() - start, before, held, after,
            after < tolerance_m, settled, rate)


def base_unrest(window_s=1.5):
    """Measure the base's free-running motion before a stimulus starts.

    Returns (median |omega| rad/s, peak-to-peak attitude excursion rad).

    This exists to catch a latch-up in the six_dof law, which the first sweep
    hit in the zero case of two of three seeds and which is a property of the
    law rather than of the plant:

      rotation_excited is a bare deadband on the measured rate - omega.Norm()
      > 0.025 rad/s - with no hysteresis and no requirement that anything
      actually commanded a rotation. At rest the fitted rate sits at 0.0003
      rad/s, 83x below the gate, so the gate is not marginal against the
      noise floor. But one transient kick over 0.025 engages the tool and
      field terms, the arm's reaction torque turns the base, the fit reports
      that rotation 35 ms later, and the gate is then legitimately satisfied
      by the law's own output. It holds there: a 2.81 Hz, 3 mrad limit cycle
      with |omega| pinned at 0.044 rad/s and rotation_excited true 86.6% of
      the samples, in a case where nothing was commanded to rotate at all.
      Whether the first kick clears 0.025 decides it, which is why it is
      bistable across seeds and not reproducible.

    Measured, not assumed, and measured per case rather than once per run: the
    first sweep's single post-handover check could not say which cases were
    affected, and reading it off the angular-rate column led me to blame the
    first two or three cases of a block when it was only ever the zero case.

    A LEVEL ALONE DOES NOT IDENTIFY THE LATCH. The second sweep showed why: in
    `legacy`, which has no rotational terms at all and cannot latch, the base
    read 41-65 mrad/s before `mixed_low` and `trans_xyz_phase` - the cases
    that follow the two most vigorous ones in the grid. That is ringdown from
    the previous stimulus, and it decays. The latch does not: it holds |omega|
    at 0.0438 rad/s indefinitely because the law keeps feeding it.

    So this returns the trend as well as the level. `decay` is the ratio of the
    rate over the second half of the window to the first half: well under 1
    for a ringdown, about 1 for a latch. The caller waits out a ringdown and
    only condemns a case whose motion is not going away.
    """
    history = []
    start = rospy.Time.now().to_sec()
    while not rospy.is_shutdown() and rospy.Time.now().to_sec() - start < window_s:
        try:
            message = rospy.wait_for_message('/gantry/base_motion_state',
                                             BaseMotionState, timeout=5.0)
        except rospy.ROSException:
            break
        history.append((float(np.linalg.norm(vector(message.twist.angular))),
                        pose_vector(message.pose)[1]))
    if not history:
        return float('nan'), float('nan'), float('nan')
    rates = [rate for rate, _ in history]
    first = history[0][1]
    spread = max(float(np.linalg.norm(rotation_vector(q, first))) for _, q in history)
    half = max(1, len(rates)//2)
    early, late = np.median(rates[:half]), np.median(rates[half:])
    decay = float(late/early) if early > 1e-9 else 1.0
    return float(np.median(rates)), spread, decay


def rotation_vector(measured, target):
    """The error rotation as an axis-angle vector in the frame both are in.

    q_error = q_measured * conj(q_target), taken to the half-turn side so the
    sign does not flip sample to sample, then axis * angle. For the
    milliradian excursions here this is very nearly twice the vector part, but
    it is written out in full so the peak columns stay honest if something
    ever moves further.
    """
    error = tft.quaternion_multiply(measured, tft.quaternion_conjugate(target))
    if error[3] < 0.0:
        error = -error
    vec = error[:3]
    length = float(np.linalg.norm(vec))
    if length < 1e-15:
        return np.zeros(3)
    return vec / length * (2.0 * np.arctan2(length, error[3]))


def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_manifest(directory):
    manifest = yaml.safe_load((Path(directory)/'manifest.yaml').read_text())
    return manifest, {case['name']: case for case in manifest['cases']}


def pinned_conditions(path):
    return yaml.safe_load(Path(path).read_text())


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('output', type=Path)
    parser.add_argument('--manifest', type=Path, required=True,
                        help='directory holding manifest.yaml and the case waveforms')
    parser.add_argument('--mode', choices=('off', 'legacy', 'six_dof'), default='six_dof')
    # The controller mode is what the plugin reports; the variant is what the
    # comparison is between. They differ once one controller mode is run at
    # more than one gate or gain, which is the whole point of this block:
    # six_dof, six_dof_gated and six_dof_tuned are all mode six_dof.
    parser.add_argument('--variant', default=None,
                        help='label for this run in the output; defaults to --mode')
    # Asserted against the running controller, so a block that was launched
    # with the wrong gate or weight fails at the first case instead of
    # producing rows that are labelled one variant and measured as another.
    parser.add_argument('--expect-gate', choices=('measured', 'commanded'),
                        help='fail unless the controller reports this rotation_gate')
    parser.add_argument('--expect-gain', type=float,
                        help='fail unless the controller reports this inertia_rotation_gain')
    parser.add_argument('--recover-tolerance', type=float, default=6.0,
                        help='mm of tip position error the arm must come back '
                             'inside to count as recovered. It has to clear the '
                             'quiet floor of EVERY variant in the comparison, or '
                             'the comparison measures the floor instead of the '
                             'recovery: on the archived grid the zero case peaks '
                             'at 2.4 mm under legacy and 4.6 mm under six_dof, so '
                             'any tolerance under 4.6 reads as "legacy recovers, '
                             'six_dof never does" purely because six_dof holds '
                             'less still at rest. 6.0 clears every variant and is '
                             'well inside the 17 to 29 mm the pulse itself '
                             'reaches. The raw traces are written out, so another '
                             'tolerance can be recomputed without re-running.')
    parser.add_argument('--recover-hold', type=float, default=0.5,
                        help='s the tip must stay inside the tolerance for')
    parser.add_argument('--recover-window', type=float, default=2.0,
                        help='s to observe the tip after the waveform ramp-down ends')
    parser.add_argument('--cases', nargs='+', help='a subset of the manifest, in manifest order')
    parser.add_argument('--shared', type=Path,
                        help='another run conditions, to record and optionally hold')
    parser.add_argument('--write-shared', type=Path,
                        help='write this run measured conditions out for the other modes')
    parser.add_argument('--pin-target', action='store_true',
                        help='hold and score against --shared instead of this run own '
                             'latched pose. Measured to inject a standing error; see '
                             'the note in the module docstring before using it.')
    parser.add_argument('--settle', type=float, default=4.0,
                        help='s to hold after handover before the first case')
    parser.add_argument('--latch-settle', type=float, default=20.0,
                        help='s to wait for the arm to stop drifting before latching')
    parser.add_argument('--no-rehome', action='store_true',
                        help='do not return the gantry to its start pose between '
                             'cases. Reproduces the first sweep, which walked the '
                             'base 23 mm down over nineteen cases; see rehome()')
    parser.add_argument('--rehome-deadline', type=float, default=20.0,
                        help='s to spend returning the gantry before giving up')
    parser.add_argument('--rehome-tolerance', type=float, default=1e-4,
                        help='m from the start pose that counts as home, checked '
                             'after the command is released. The floor is the sag '
                             'over that release, 0.021 mm; see rehome()')
    parser.add_argument('--rehome-ramp', type=float, default=0.6,
                        help='s to ramp the attitude command in and the velocity '
                             'command out. Stepping either kicks the base, which '
                             'is what made the second sweep 2.66x noisier than '
                             'the first; see rehome()')
    parser.add_argument('--rehome-settle', type=float, default=8.0,
                        help='s to wait for the base to go quiet while the '
                             'position loop is still holding, before releasing. '
                             'Held rather than released so the wait costs no sag')
    parser.add_argument('--rehome-settle-tolerance', type=float, default=0.004,
                        help='rad/s median fitted base rate that ends the settle '
                             'wait. Above the 0.0003 quiet floor and well under '
                             'the 0.012 unrest bar, so settling is not required '
                             'to reach a level the plant cannot hold')
    parser.add_argument('--unrest-tolerance', type=float, default=0.012,
                        help='rad/s median fitted base rate above which the base '
                             'is taken to be in the six_dof latch-up. The quiet '
                             'floor is 0.0003 and the latch sits at 0.042, so this '
                             'is an order of magnitude clear of both; see base_unrest()')
    parser.add_argument('--unrest-decay', type=float, default=0.8,
                        help='ratio of the late to the early half of the unrest '
                             'window below which the motion counts as a ringdown '
                             'from the previous case rather than a latch')
    parser.add_argument('--unrest-retries', type=int, default=2,
                        help='times to re-home and re-check before running a case '
                             'anyway and marking it unclean')
    parser.add_argument('--latch-tolerance', type=float, default=3e-5,
                        help='rad of peak-to-peak joint drift that counts as settled')
    parser.add_argument('--quiesce', type=float, default=15.0,
                        help='s to wait after handover for the base to stop ringing')
    parser.add_argument('--quiesce-tolerance', type=float, default=5e-4,
                        help='rad of peak-to-peak base attitude that counts as quiet')
    arguments = parser.parse_args()
    if not (np.isfinite(arguments.recover_tolerance) and arguments.recover_tolerance > 0.0
            and np.isfinite(arguments.recover_hold)
            and np.isfinite(arguments.recover_window)
            and 0.0 < arguments.recover_hold < arguments.recover_window):
        parser.error('recovery requires a positive tolerance and 0 < hold < window, all finite')
    out = arguments.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    manifest, by_name = load_manifest(arguments.manifest)
    selected = arguments.cases or [case['name'] for case in manifest['cases']]
    unknown = [name for name in selected if name not in by_name]
    assert not unknown, 'not in the manifest: %s' % unknown
    package = Path(rospkg.RosPack().get_path('sim_bringup'))

    rospy.init_node('verify_stage5_batch', anonymous=True)
    # Wait for /clock before anything with a ROS-time deadline. Under
    # simulated time rospy.Time.now() is 0 until the first /clock message and
    # actionlib fixes its deadline at entry, so a wait_for_server called before
    # the clock lands can return False after no wall time at all. See the long
    # note in verify_six_dof_feedforward.py.
    while not rospy.is_shutdown() and rospy.Time.now().is_zero():
        rospy.rostime.wallsleep(0.05)
    rospy.loginfo('clock is running at %.3f s', rospy.Time.now().to_sec())
    transforms = tf.TransformListener()
    assert rospy.get_param('/%s/inertia_feedforward' % ARM) is True
    mode = rospy.get_param('/%s/base_feedforward_mode' % ARM, 'legacy')
    assert mode == arguments.mode, 'the controller is in %r, expected %r' % (mode, arguments.mode)
    variant = arguments.variant or arguments.mode
    if arguments.expect_gate is not None:
        gate = rospy.get_param('/%s/rotation_gate' % ARM, 'measured')
        assert gate == arguments.expect_gate, (
            'the controller gate is %r, expected %r' % (gate, arguments.expect_gate))
    if arguments.expect_gain is not None:
        gain = rospy.get_param('/%s/inertia_rotation_gain' % ARM, 1.0)
        assert abs(float(gain) - arguments.expect_gain) < 1e-9, (
            'the controller weight is %r, expected %r' % (gain, arguments.expect_gain))

    # The model spawns fully extended and singular, which gates the
    # feedforward off every cycle. Drive to the SRDF init pose first, as
    # bench.py and Stage 4 do, and hand over from there.
    client = actionlib.SimpleActionClient('/%s/follow_joint_trajectory' % TRAJECTORY,
                                          FollowJointTrajectoryAction)
    assert client.wait_for_server(rospy.Duration(60)), 'no trajectory action server'
    goal = FollowJointTrajectoryGoal()
    goal.trajectory.joint_names = JOINTS
    target_positions = srdf_pose('init')
    goal.trajectory.points = [JointTrajectoryPoint(positions=target_positions,
                                                   time_from_start=rospy.Duration(5.0))]
    goal.goal_time_tolerance = rospy.Duration(3.0)
    client.send_goal(goal)
    client.wait_for_result(rospy.Duration(20))
    measured = rospy.wait_for_message('/joint_states', JointState, timeout=15.0)
    places = {name: value for name, value in zip(measured.name, measured.position)}
    worst = max(abs(places[name] - want) for name, want in zip(JOINTS, target_positions))
    # The trajectory controller's own goal constraint is 0.1 rad. These joints
    # are springs with no integral term, so each droops by whatever torque it
    # holds over its p gain. What matters is only that the arm is off the
    # singular all-zeros pose.
    assert worst < 0.1, ('the arm is %.4f rad from the init pose, action said %s'
                         % (worst, client.get_result()))
    assert max(abs(places[name]) for name in JOINTS) > 0.5, 'still near the singular pose'
    rospy.loginfo('at the init pose to %.4f rad', worst)

    # The harness' own handle on the gantry, used only between cases.
    gantry_publishers = (
        rospy.Publisher('/gantry_velocity_controller/command',
                        Float64MultiArray, queue_size=1),
        rospy.Publisher('/gantry_attitude_controller/command',
                        Float64MultiArray, queue_size=1))

    # Latch from a stopped arm, not from the end of the trajectory action.
    settle_s, settle_drift, settled = settle(arguments.latch_settle,
                                             arguments.latch_tolerance)
    rospy.loginfo('settled for %.2f s, worst joint drift %.6f rad over the last window%s',
                  settle_s, settle_drift, '' if settled else ' (NOT settled)')
    measured = rospy.wait_for_message('/joint_states', JointState, timeout=15.0)
    places = {name: value for name, value in zip(measured.name, measured.position)}
    initial_joints = [places[joint] for joint in JOINTS]

    rospy.wait_for_service('/controller_manager/switch_controller', timeout=90.0)
    switch = rospy.ServiceProxy('/controller_manager/switch_controller', SwitchController)
    diagnostics, states, tool, joints, stimulus = [], [], [], [], []
    rospy.Subscriber('/%s/inertial_feedforward_state' % ARM, InertialFeedforwardState,
                     diagnostics.append, queue_size=800, tcp_nodelay=True)
    rospy.Subscriber('/gantry/base_motion_state', BaseMotionState, states.append,
                     queue_size=800, tcp_nodelay=True)
    rospy.Subscriber('/ee_pose_ground_truth', Odometry, tool.append,
                     queue_size=400, tcp_nodelay=True)
    rospy.Subscriber('/joint_states', JointState, joints.append,
                     queue_size=800, tcp_nodelay=True)
    for topic in ('/gantry/target_angular_acceleration', '/gantry/base_linear_acceleration'):
        rospy.Subscriber(topic, Vector3Stamped,
                         lambda message: stimulus.append(stamp(message)),
                         queue_size=400, tcp_nodelay=True)

    # Measure where this run would have held, then decide what it actually
    # holds. Both are recorded either way.
    transforms.waitForTransform('base_link', 'ee_link', rospy.Time(0), rospy.Duration(10))
    arm_p, arm_q = transforms.lookupTransform('base_link', 'ee_link', rospy.Time(0))
    base = rospy.wait_for_message('/gantry/base_odometry_fitted', Odometry, timeout=30.0)
    base_p, base_q = pose_vector(base.pose.pose)
    own = dict(arm_position=list(map(float, arm_p)), arm_quaternion=list(map(float, arm_q)),
               base_position=base_p.tolist(), base_quaternion=base_q.tolist(),
               target_position=(base_p + tft.quaternion_matrix(base_q)[:3, :3] @ arm_p).tolist(),
               target_quaternion=tft.quaternion_multiply(base_q, arm_q).tolist(),
               initial_joint_positions=initial_joints, joint_names=JOINTS)

    reference = pinned_conditions(arguments.shared) if arguments.shared else None
    if arguments.pin_target:
        assert reference is not None, '--pin-target needs --shared'
        pinned = reference
        source = 'pinned'
        rospy.logwarn('holding another run target: this adds a standing error, '
                      'measured at 2.1 mm for 4.1 mrad of settling difference')
    else:
        pinned = own
        source = 'measured'
    hold_p = np.asarray(pinned['arm_position'], dtype=float)
    hold_q = np.asarray(pinned['arm_quaternion'], dtype=float)
    target_p = np.asarray(pinned['target_position'], dtype=float)
    target_q = np.asarray(pinned['target_quaternion'], dtype=float)
    # Two different numbers, both worth having.
    #
    # pin_offset is how far the pose being held sits from where this run
    # actually settled. Zero unless --pin-target, and when it is not zero it
    # is a standing error added straight to every metric.
    #
    # ref_offset is how far this run settled from the reference run,
    # regardless of what is being held. That is the evidence for or against
    # "the three modes ran at the same condition", and it is a measurement
    # rather than something forced to be true.
    pin_offset_mm = 1000.0*float(np.linalg.norm(np.asarray(own['arm_position']) - hold_p))
    pin_offset_mrad = 1000.0*float(np.linalg.norm(
        rotation_vector(np.asarray(own['arm_quaternion']), hold_q)))
    joint_delta = float(np.max(np.abs(np.asarray(initial_joints)
                                      - np.asarray(pinned['initial_joint_positions']))))
    if reference is None:
        ref_offset_mm = ref_offset_mrad = ref_joint_delta = 0.0
    else:
        ref_offset_mm = 1000.0*float(np.linalg.norm(
            np.asarray(own['arm_position']) - np.asarray(reference['arm_position'])))
        ref_offset_mrad = 1000.0*float(np.linalg.norm(rotation_vector(
            np.asarray(own['arm_quaternion']), np.asarray(reference['arm_quaternion']))))
        ref_joint_delta = float(np.max(np.abs(
            np.asarray(initial_joints) - np.asarray(reference['initial_joint_positions']))))
    rospy.loginfo('holding the %s target: %.4f mm from this run own, '
                  '%.4f mm from the reference run', source, pin_offset_mm, ref_offset_mm)

    target = PoseStamped()
    target.header.stamp = rospy.Time.now()
    target.header.frame_id = 'pid'
    target.pose.position.x, target.pose.position.y, target.pose.position.z = hold_p
    (target.pose.orientation.x, target.pose.orientation.y,
     target.pose.orientation.z, target.pose.orientation.w) = hold_q
    hold = rospy.Publisher('/now_equilibrium', PoseStamped, queue_size=1, latch=True)
    deadline = time.monotonic() + 10
    while hold.get_num_connections() == 0 and time.monotonic() < deadline:
        rospy.rostime.wallsleep(0.05)
    assert hold.get_num_connections() > 0, 'PID did not subscribe to the hold target'
    hold.publish(target)
    rospy.sleep(0.2)
    assert switch([ARM], [TRAJECTORY], 2, False, 5.0).ok, 'could not start %s' % ARM
    rospy.loginfo('%s is running at the init pose', ARM)

    if arguments.write_shared:
        arguments.write_shared.parent.mkdir(parents=True, exist_ok=True)
        arguments.write_shared.write_text(yaml.safe_dump(own, sort_keys=True))
        rospy.loginfo('wrote the shared conditions to %s', arguments.write_shared)
    (out/'conditions.yaml').write_text(yaml.safe_dump(
        dict(mode=mode, target_source=source, measured=own, held=pinned,
             reference=reference,
             arm_pin_offset_mm=pin_offset_mm, arm_pin_offset_mrad=pin_offset_mrad,
             initial_joint_delta_rad=joint_delta,
             arm_ref_offset_mm=ref_offset_mm, arm_ref_offset_mrad=ref_offset_mrad,
             ref_joint_delta_rad=ref_joint_delta,
             latch_settle_s=settle_s, latch_drift_rad=settle_drift,
             latch_settled=settled), sort_keys=True))
    # The gantry pose every case is returned to. Taken after the arm has
    # settled and before the first case, so it is the same reference the
    # scoring target was latched against.
    start_places = gantry_places()
    gantry_home = {j: start_places[j] for j in GANTRY_TRANSLATION + GANTRY_ATTITUDE
                   if j in start_places}
    rospy.loginfo('gantry home: %s', ', '.join('%s %+0.6f' % (j, gantry_home[j])
                                               for j in sorted(gantry_home)))

    # A floor for parity with Stage 4, then wait for the base to actually be
    # quiet before the no-disturbance case measures the floor. See quiesce().
    rospy.sleep(arguments.settle)
    quiet_s, quiet_drift, quiet = quiesce(arguments.quiesce, arguments.quiesce_tolerance)
    rospy.loginfo('quiesced for %.2f s, worst base attitude excursion %.6f rad%s',
                  quiet_s, quiet_drift, '' if quiet else ' (STILL RINGING)')

    # Carried onto every row, so a single CSV answers "did the three modes run
    # at the same condition" without opening three conditions.yaml files.
    context = dict(target_source=source,
                   quiesce_s=quiet_s, quiesce_drift_rad=quiet_drift,
                   quiesced=int(quiet),
                   arm_pin_offset_mm=pin_offset_mm, arm_pin_offset_mrad=pin_offset_mrad,
                   initial_joint_delta_rad=joint_delta,
                   arm_ref_offset_mm=ref_offset_mm, arm_ref_offset_mrad=ref_offset_mrad,
                   ref_joint_delta_rad=ref_joint_delta,
                   latch_settle_s=settle_s, latch_drift_rad=settle_drift,
                   latch_settled=int(settled),
                   hold_px_m=float(hold_p[0]), hold_py_m=float(hold_p[1]),
                   hold_pz_m=float(hold_p[2]),
                   target_px_m=float(target_p[0]), target_py_m=float(target_p[1]),
                   target_pz_m=float(target_p[2]))

    rows, failures = [], []
    for name in selected:
        case = by_name[name]
        try:
            rows.append(run_case(case, arguments, out, package, mode, variant,
                                 (diagnostics, states, tool, joints, stimulus),
                                 target_p, target_q, np.asarray(pinned['base_position']),
                                 context, failures,
                                 gantry_home, gantry_publishers))
        except Exception as error:                  # keep the rest of the block
            failures.append('%s raised %s: %s' % (name, type(error).__name__, error))
            rospy.logerr('case %s failed: %s', name, error)
        write_rows(out/'stage5-checks.csv', rows)
    (out/'run.json').write_text(json.dumps(dict(
        mode=mode, variant=variant,
        rotation_gate=rospy.get_param('/%s/rotation_gate' % ARM, 'measured'),
        inertia_rotation_gain=rospy.get_param('/%s/inertia_rotation_gain' % ARM, 1.0),
        manifest=str(arguments.manifest), seed=manifest['seed'],
        target_source=source, cases=selected, failures=failures,
        waveform_sha256={case['name']: case['config_sha256'] for case in manifest['cases']
                         if case['config_file']}), indent=2, sort_keys=True))
    if failures:
        raise SystemExit('\n'.join(failures))


def run_case(case, arguments, out, package, mode, variant, groups,
             target_p, target_q, home_p, context, failures,
             gantry_home, gantry_publishers):
    """Drive one stimulus, score its window and write its raw traces."""
    diagnostics, states, tool, joints, stimulus = groups
    name = case['name']

    # Put the gantry back where the run started and check that the base is
    # actually at rest before driving anything. Both are measured onto the
    # row: a case that could not be brought home, or that ran with the base
    # in the six_dof latch-up, says so rather than being averaged in.
    preflight = dict(rehome_s='', rehome_before_mm='', rehome_held_mm='',
                     rehome_after_mm='', rehomed='', rehome_settle_s='',
                     rehome_settled_mrad_s='', rehome_settled='',
                     unrest_rate_mrad_s='',
                     unrest_spread_mrad='', unrest_decay='',
                     unrest_attempts=0, case_clean=1)
    attempts = 0
    while True:
        if not arguments.no_rehome:
            took, before, held, after, reached, settled, settle_rate = rehome(
                gantry_home, gantry_publishers, arguments.rehome_deadline,
                arguments.rehome_tolerance, ramp_s=arguments.rehome_ramp,
                settle_s=arguments.rehome_settle,
                settle_tolerance=arguments.rehome_settle_tolerance)
            quiet = settle_rate == settle_rate and (
                settle_rate < arguments.rehome_settle_tolerance)
            preflight.update(rehome_s=took, rehome_before_mm=before*1000,
                             rehome_held_mm=held*1000,
                             rehome_after_mm=after*1000, rehomed=int(reached),
                             rehome_settle_s=settled,
                             rehome_settled_mrad_s=settle_rate*1000,
                             rehome_settled=int(quiet))
            if not reached:
                rospy.logwarn('%s: gantry still %.4f mm from home after %.1f s',
                              name, after*1000, took)
            if not quiet:
                rospy.logwarn('%s: base still at %.1f mrad/s after %.1f s of '
                              'settling under hold', name, settle_rate*1000,
                              settled)
        rate, spread, decay = base_unrest()
        preflight.update(unrest_rate_mrad_s=rate*1000,
                         unrest_spread_mrad=spread*1000, unrest_decay=decay,
                         unrest_attempts=attempts)
        if not (rate > arguments.unrest_tolerance):      # NaN counts as quiet
            break
        # Decaying means the previous case is still ringing down. Wait it out
        # with the gate that exists for exactly that, rather than re-homing
        # into it - the re-home moves the attitude drives and re-excites it.
        if decay < arguments.unrest_decay:
            rospy.loginfo('%s: base ringing down (%.1f mrad/s, decay %.2f), waiting',
                          name, rate*1000, decay)
            quiesce(arguments.quiesce, arguments.quiesce_tolerance)
            rate, spread, decay = base_unrest()
            preflight.update(unrest_rate_mrad_s=rate*1000,
                             unrest_spread_mrad=spread*1000, unrest_decay=decay)
            if not (rate > arguments.unrest_tolerance) or decay < arguments.unrest_decay:
                break
        if attempts >= arguments.unrest_retries:
            preflight['case_clean'] = 0
            failures.append('%s/%s ran with the base in sustained motion: median '
                            'fitted rate %.1f mrad/s, decay %.2f, attitude '
                            'wandering %.2f mrad, after %d attempts. Sustained '
                            'rather than decaying; in six_dof that is the '
                            'rotation_excited latch-up, in any mode it means this '
                            'case did not start from the same state as its '
                            'pair. See base_unrest()'
                            % (mode, name, rate*1000, decay, spread*1000,
                               attempts + 1))
            break
        rospy.logwarn('%s: base unquiet at %.1f mrad/s (decay %.2f), retrying',
                      name, rate*1000, decay)
        attempts += 1
        rospy.sleep(2.0)

    indices = [len(group) for group in groups]
    wall_start = time.monotonic()
    first_stamp = rospy.Time.now().to_sec()

    stimulus_t0 = None
    stimulus_end = None
    if not case['config_file']:
        # `zero`: no disturbance node at all, so there is no stamped stimulus
        # to key the window to. Start it a second in, as Stage 4 did.
        begin = first_stamp + case['score_start'] + 1.0
        config_sha = ''
    else:
        config = Path(arguments.manifest).resolve()/case['config_file']
        config_sha = sha256_file(config)
        assert config_sha == case['config_sha256'], (
            '%s changed since the manifest was written' % config)
        with (out/(name + '.log')).open('w') as log:
            subprocess.run(['roslaunch', str(package/'launch'/'gantry_disturbance.launch'),
                            'six_dof_gantry:=true', 'config:=' + str(config)],
                           stdout=log, stderr=subprocess.STDOUT, check=True, timeout=180)
        assert len(stimulus) > indices[4], (name, 'missing stamped input')
        stimulus_t0 = stimulus[indices[4]]
        begin = stimulus_t0 + case['score_start']
        stimulus_end = stimulus_t0 + case['stimulus_duration']
    end = begin + case['score_duration']
    recovery_end = None if stimulus_end is None else stimulus_end + arguments.recover_window
    # Stage 6 regenerates the commanded waveform from the manifest, which is
    # deterministic in the seed, and needs the stamp its first sample went out
    # on to lay it against the measured trace. Recording the window too means
    # a re-windowing does not have to re-derive it from score_start.
    preflight.update(
        stimulus_t0=stimulus_t0 if stimulus_t0 is not None else '',
        window_begin=begin, window_end=end)
    # Take measurements before re-homing or starting the next case. Keep the
    # original scoring window for disturbance RMS and the independent window
    # after the complete waveform (including its ramp-down) for recovery.
    record_end = max(end, recovery_end) if recovery_end is not None else end
    while not rospy.is_shutdown() and rospy.Time.now().to_sec() < record_end + 0.25:
        rospy.sleep(0.05)
    elapsed = time.monotonic() - wall_start

    samples = [group[index:] for group, index in zip(groups[:4], indices[:4])]
    diag, motion, ee, joint = [[msg for msg in group if begin <= stamp(msg) < end]
                               for group in samples]
    duration = case['score_duration']
    # Measured rates in this bringup: 125 Hz diagnostics, 200 Hz fitted base
    # state, 50 Hz ground-truth pose and 50 Hz /joint_states - not the 150 Hz
    # its publish_rate asks for, which is why the bar below is 20 and not 50.
    # At 50 a 6 s window needs 300 samples and gets about 300, so a single
    # dropped message failed the case. These bars are under half of each
    # measured rate: they catch a stream that died, not one that hiccuped.
    assert (len(diag) >= 50*duration and len(motion) >= 40*duration
            and len(ee) >= 20*duration and len(joint) >= 20*duration), (
        name, list(map(len, (diag, motion, ee, joint))))

    positions, orientations = zip(*(pose_vector(msg.pose.pose) for msg in ee))
    p_error = np.asarray(positions) - target_p
    # Stage 4's orientation metric, unchanged, so its rows stay comparable.
    angles = 2*np.arccos(np.clip(np.abs(np.asarray(orientations) @ target_q), 0, 1))
    rotations = np.asarray([rotation_vector(q, target_q) for q in orientations])

    excited_translation = [TRANSLATION_AXIS_INDEX[a] for a in case['translation_axes'].split()]
    excited_rotation = [ROTATION_AXIS_INDEX[a] for a in case['rotation_axes'].split()]
    cross_translation = [i for i in range(3) if i not in excited_translation]
    cross_rotation = [i for i in range(3) if i not in excited_rotation]

    tip_linear = np.asarray([vector(msg.twist.twist.linear) for msg in ee])
    tip_angular = np.asarray([vector(msg.twist.twist.angular) for msg in ee])
    joint_speed, joint_speed_reported = joint_rates(joint)
    _, joint_effort = arm_columns(joint, 'effort')

    base_p, base_q = zip(*(pose_vector(msg.pose) for msg in motion))
    base_angle = 2*np.arccos(np.clip(np.abs(np.asarray(base_q) @ base_q[0]), 0, 1))
    base_rates = np.asarray([vector(m.twist.angular) for m in motion])
    base_accel = np.asarray([vector(m.acceleration.linear) for m in motion])
    tilts = np.asarray([tft.euler_from_quaternion(q)[:2] for q in base_q])

    # The rate of change of the joint command: where chatter shows, and the
    # part of the control cost a peak torque does not show.
    final = np.asarray([row.final_position for row in diag])
    stamps = np.asarray([stamp(row) for row in diag])
    steps = np.diff(stamps)
    good = steps > 0
    command_rate = (np.diff(final, axis=0)[good].T/steps[good]).T if good.any() else np.zeros((1, 6))
    clips = np.asarray([row.torque_clip_count for row in diag], dtype=float)

    raw_ee = samples[2]
    ee_stamps = np.asarray([stamp(msg) for msg in raw_ee])
    ee_positions = np.asarray([pose_vector(msg.pose.pose)[0] for msg in raw_ee])
    recovery = recovery_metrics(ee_stamps, np.linalg.norm(ee_positions - target_p, axis=1)*1000,
                                stimulus_end, recovery_end, arguments.recover_tolerance,
                                arguments.recover_hold)
    if recovery['recover_status'] == 'incomplete':
        failures.append('%s/%s has incomplete end-effector recovery samples' % (variant, name))

    reasons = Counter(msg.status for msg in diag)
    row = dict(
        case=name, mode=mode, variant=variant,
        family=case['family'], band=case['band'], kind=case['kind'],
        holdout=case['holdout'], seed=case['seed'], waveform_seed=case['waveform_seed'],
        translation_axes=case['translation_axes'], rotation_axes=case['rotation_axes'],
        config_sha256=config_sha, **context,
        duration_s=end-begin, score_start_s=begin, score_end_s=end,
        arm_samples=len(ee), diagnostics_samples=len(diag), motion_samples=len(motion),
        joint_samples=len(joint), final_stamp_s=stamp(ee[-1]),
        simulated_elapsed_s=rospy.Time.now().to_sec()-first_stamp, wall_elapsed_s=elapsed,

        # Position. The first two are Stage 4's columns, unchanged.
        xyz_rms_mm=norm_rms(p_error)*1000, xyz_peak_mm=norm_peak(p_error)*1000,
        x_rms_mm=rms(p_error[:, 0])*1000, y_rms_mm=rms(p_error[:, 1])*1000,
        z_rms_mm=rms(p_error[:, 2])*1000,
        x_peak_mm=float(np.max(np.abs(p_error[:, 0])))*1000,
        y_peak_mm=float(np.max(np.abs(p_error[:, 1])))*1000,
        z_peak_mm=float(np.max(np.abs(p_error[:, 2])))*1000,

        **recovery,
        recover_begin_s=stimulus_end if stimulus_end is not None else '',
        recover_end_s=recovery_end if recovery_end is not None else '',
        recover_window_s=arguments.recover_window,
        recover_tolerance_mm=arguments.recover_tolerance,
        recover_hold_s=arguments.recover_hold,

        # Orientation: Stage 4's angle, then the error rotation vector.
        orientation_rms_mrad=rms(angles)*1000,
        orientation_peak_mrad=float(np.max(angles))*1000,
        rx_rms_mrad=rms(rotations[:, 0])*1000, ry_rms_mrad=rms(rotations[:, 1])*1000,
        rz_rms_mrad=rms(rotations[:, 2])*1000,

        # Cross-axis: the axes this case does not drive. Blank when it drives
        # all of them, which is not the same as zero.
        cross_translation_rms_mm=(norm_rms(p_error[:, cross_translation])*1000
                                  if cross_translation else ''),
        cross_translation_peak_mm=(norm_peak(p_error[:, cross_translation])*1000
                                   if cross_translation else ''),
        cross_orientation_rms_mrad=(norm_rms(rotations[:, cross_rotation])*1000
                                    if cross_rotation else ''),
        cross_orientation_peak_mrad=(norm_peak(rotations[:, cross_rotation])*1000
                                     if cross_rotation else ''),

        # Velocity.
        tip_speed_rms_mm_s=norm_rms(tip_linear)*1000,
        tip_speed_peak_mm_s=norm_peak(tip_linear)*1000,
        tip_rate_rms_mrad_s=norm_rms(tip_angular)*1000,
        tip_rate_peak_mrad_s=norm_peak(tip_angular)*1000,
        # Differenced from the published position. See joint_rates: the
        # velocity field of this /joint_states disagrees with the position
        # beside it by two orders of magnitude, so it is reported separately
        # rather than used.
        joint_speed_rms_rad_s=norm_rms(joint_speed) if joint_speed.size else '',
        joint_speed_peak_rad_s=norm_peak(joint_speed) if joint_speed.size else '',
        reported_joint_speed_rms_rad_s=(norm_rms(joint_speed_reported)
                                        if joint_speed_reported.size else ''),

        # Control effort.
        translation_rms_nm=field_rms(diag, 'translation_torque'),
        tool_rms_nm=field_rms(diag, 'tool_torque'),
        field_rms_nm=field_rms(diag, 'field_torque'),
        tilt_rms_nm=field_rms(diag, 'tilt_torque'),
        applied_rms_nm=field_rms(diag, 'commanded_torque'),
        translation_peak_nm=peak(diag, 'translation_torque'),
        tool_peak_nm=peak(diag, 'tool_torque'), field_peak_nm=peak(diag, 'field_torque'),
        tilt_peak_nm=peak(diag, 'tilt_torque'), applied_peak_nm=peak(diag, 'commanded_torque'),
        offset_rms_mrad=field_rms(diag, 'inertial_offset')*1000,
        offset_peak_mrad=peak(diag, 'inertial_offset')*1000,
        joint_effort_rms_nm=norm_rms(joint_effort) if joint_effort.size else '',
        joint_effort_peak_nm=norm_peak(joint_effort) if joint_effort.size else '',
        command_rate_rms_rad_s=norm_rms(command_rate),
        command_rate_peak_rad_s=norm_peak(command_rate),
        torque_clip_delta=int(np.max(clips[-1] - clips[0])) if len(clips) > 1 else 0,

        # The base, for context, and the gating, to say whether the law ran.
        base_attitude_excursion_mrad=float(np.max(base_angle))*1000,
        base_tilt_peak_mrad=norm_peak(tilts)*1000,
        base_angular_rate_rms_mrad_s=norm_rms(base_rates)*1000,
        # The same rate with the fit's jitter taken out. Stage 4's column is
        # the raw one above; this one is what "the base moved" means.
        base_angular_rate_lp_rms_mrad_s=norm_rms(low_pass(base_rates))*1000,
        base_accel_rms_m_s2=norm_rms(base_accel), base_accel_peak_m_s2=norm_peak(base_accel),
        # Nineteen cases run back to back in one simulator, and each waveform
        # is a displacement commanded as a velocity. If the gantry does not
        # return to where it started, the later cases are run at a base pose
        # the earlier ones were not, and the arm is at a different
        # configuration and gravity load. The drift is the same sequence in
        # every mode so it does not break the pairing, but unmeasured it
        # would be invisible, and a growing value is the reason to stop
        # trusting the tail of a block.
        base_drift_mm=1000.0*float(np.linalg.norm(np.mean(np.asarray(base_p), axis=0) - home_p)),
        **preflight,
        active_pct=100*np.mean([d.active for d in diag]),
        attitude_fresh_pct=100*np.mean([d.attitude_fresh for d in diag]),
        rotation_excited_pct=100*np.mean([d.rotation_excited for d in diag]),
        rotation_active_pct=100*np.mean([d.active and d.rotation_excited
                                         and d.angular_target_fresh for d in diag]),
        ik_singular_pct=100*reasons['ik_singular']/len(diag),
        velocity_limited_pct=100*reasons['velocity_limited']/len(diag),
        solver_error_pct=100*reasons['solver_error']/len(diag), reasons=dict(reasons))

    write_traces(out, name, samples)
    print('%s %s: xyz RMS %.3f mm, orientation RMS %.3f mrad, cross %s, '
          'excited %.1f%%, recover %s, active %.1f%%, status %s'
          % (variant, name, row['xyz_rms_mm'], row['orientation_rms_mrad'],
             ('%.3f mm' % row['cross_translation_rms_mm']) if cross_translation else '-',
             row['rotation_excited_pct'],
             ('%.3f s' % row['recover_s']) if row['recover_s'] != '' else row['recover_status'],
             row['active_pct'], row['reasons']), flush=True)

    if mode == 'off' and row['applied_peak_nm'] > NEGLIGIBLE:
        failures.append('%s/%s produced torque in off mode' % (mode, name))
    if mode == 'six_dof':
        if row['attitude_fresh_pct'] < 90:
            failures.append('%s lost the six-axis attitude stream' % name)
        # Stage 4 put this bar on the raw fitted rate at 10 mrad/s. The raw
        # rate is over half jitter above 8 Hz and is not reproducible - 3.9,
        # 6.2 and 48.6 mrad/s across three runs of one configuration - so the
        # bar is on the low-passed rate, which is what base motion means.
        # The torque bars stay where Stage 4 put them: with the base quiet,
        # the rotational law has nothing to ask for and must ask for nothing.
        if name == 'zero' and (row['base_angular_rate_lp_rms_mrad_s'] > 10.0
                               or row['tool_peak_nm'] > NEGLIGIBLE
                               or row['field_peak_nm'] > NEGLIGIBLE):
            failures.append('zero case moved (%.2f mrad/s low-passed) or produced '
                            'dynamic torque (tool %.4f, field %.4f N*m)'
                            % (row['base_angular_rate_lp_rms_mrad_s'],
                               row['tool_peak_nm'], row['field_peak_nm']))
        # A pulse excites rotation for 1 s inside a 3 s scored window, so at
        # most a third of its samples can have the law active and a flat 70 %
        # bar is unreachable by construction - it failed pulse_rot in the
        # smoke run while tool and field torque were 1.46 and 1.53 N*m, which
        # is the law working hard. The bar scales with how much of the window
        # the stimulus actually covers.
        duty = min(1.0, case['stimulus_duration']/case['score_duration'])
        # A deliberate zero weight makes the tool and field torque zero by
        # construction: it is the floor a weight scan is read against, and the
        # magnitude half of this guard would fail it for doing exactly what it
        # was asked. Only that half is waived - the gate must still have opened
        # for the right number of samples, which is the part that catches a run
        # whose rotation law never ran at all.
        weight = rospy.get_param('/%s/inertia_rotation_gain' % ARM, 1.0)
        weight = (sum(weight)/len(weight) if isinstance(weight, (list, tuple))
                  else float(weight))
        unweighted = weight == 0.0
        if excited_rotation and ((not unweighted
                                  and (row['tool_peak_nm'] <= NEGLIGIBLE
                                       or row['field_peak_nm'] <= NEGLIGIBLE))
                                 or row['rotation_active_pct'] < 70*duty):
            failures.append('%s did not exercise the rotation law for enough samples '
                            '(%.1f%% active against a %.1f%% bar)'
                            % (name, row['rotation_active_pct'], 70*duty))
    return row


def write_traces(out, name, samples):
    """The raw time series for one case: the whole run, ramps included.

    Not the scored slice. Stage 6 aligns on the timestamp and applies its own
    window, and a trace cut to the window cannot be re-windowed later.
    """
    diagnostics, states, tool, joints = samples
    write_rows(out/(name + '-ee.csv'),
               [dict(stamp=stamp(msg),
                     position=pose_vector(msg.pose.pose)[0].tolist(),
                     quaternion=pose_vector(msg.pose.pose)[1].tolist(),
                     linear=vector(msg.twist.twist.linear),
                     angular=vector(msg.twist.twist.angular)) for msg in tool])
    write_rows(out/(name + '-base.csv'),
               [dict(stamp=stamp(msg), position=pose_vector(msg.pose)[0].tolist(),
                     quaternion=pose_vector(msg.pose)[1].tolist(),
                     velocity=vector(msg.twist.linear), omega=vector(msg.twist.angular),
                     acceleration=vector(msg.acceleration.linear),
                     alpha=vector(msg.acceleration.angular),
                     valid=msg.acceleration_valid) for msg in states])
    write_rows(out/(name + '-controller.csv'),
               [dict(stamp=stamp(msg), status=msg.status, mode=msg.mode, active=msg.active,
                     attitude_fresh=msg.attitude_fresh, rotation_excited=msg.rotation_excited,
                     angular_target_fresh=msg.angular_target_fresh,
                     nominal=list(msg.nominal_position), feedback=list(msg.feedback_position),
                     final=list(msg.final_position), offset=list(msg.inertial_offset),
                     translation=list(msg.translation_torque), tool=list(msg.tool_torque),
                     field=list(msg.field_torque), tilt=list(msg.tilt_torque),
                     bounded=list(msg.commanded_torque),
                     clips=list(msg.torque_clip_count)) for msg in diagnostics])
    write_rows(out/(name + '-joints.csv'),
               [dict(stamp=stamp(msg), name=list(msg.name), position=list(msg.position),
                     velocity=list(msg.velocity), effort=list(msg.effort)) for msg in joints])


if __name__ == '__main__':
    main()
