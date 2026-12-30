#!/usr/bin/env python3
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
"""Run a paired Y-axis estimator × residual grid on the six-axis Gazebo plant."""

import argparse
import itertools
import json
from pathlib import Path
import sys
import time

import actionlib
import numpy as np
import rospy
import rospkg
from control_msgs.msg import FollowJointTrajectoryAction
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from sim_cartesian_velocity_control.msg import InertialFeedforwardState
from std_msgs.msg import Float64MultiArray

import profiles
from acceleration_model import AccelerationModel
from closed_loop import (ARM, BaseResponse, DEFAULT_POSE, GANTRY, POST_ROLL, PRE_ROLL,
                         RATE, Recorder, TRAJECTORY, hold_current_pose, move_arm_to_pose,
                         recovery_time, recentre, start_controllers, tip_metrics,
                         world_to_base, write_rows, write_trace)
from dynamics_feedforward import DynamicsResponse


ESTIMATORS = ("second_order", "explicit")
RESIDUALS = ("none", "ridge", "mlp128", "mlp256")
STEP = 1.0 / RATE


def angle_configuration(seed, index):
    bands = ((0.60, 1.10), (0.85, 1.36), (1.10, 1.61)) if index == 0 else (
             (0.92, 1.56), (1.21, 1.78), (1.43, 2.08))
    return dict(type="multisine", duration=8., ramp_up=1., ramp_down=1.,
                rate=RATE, envelope="septic", seed=seed, normalisation="peak",
                axes={axis: dict(frequencies=list(tones), amplitude=.008 if index == 0 else .005)
                      for axis, tones in zip(("roll", "pitch", "yaw"), bands)})


SPECTRA = ((.58, .94, 1.48, 2.42, 3.61), (.81, 1.69, 3.17, 5.09, 7.63))
# The single tone is the middle of that index's multisine spectrum, so the two
# families sit at the same place in the band rather than at arbitrary points of
# it. The pulse widths are the ones the training catalogue already drives. Both
# keep the multisine's 10 s window, which is what the mixed cases' rotation
# waveform is cut to and what the scoring window assumes.
#
# The gap is per width, and it is chosen so the bump train holds an even number
# of alternating bumps inside the window: an odd count leaves the carriage a
# bump's worth of travel downrail, which accumulates over a session until the
# arm is reaching from somewhere the published matrix never measured. The gap
# does not touch how hard the bump itself is, so both widths keep their peak
# velocity and peak acceleration.
SINGLE_TONES = (1.48, 3.17)
PULSE_WIDTHS = (.30, .15)
PULSE_GAPS = (1.2, 1.5)
FAMILIES = ("multisine", "single", "pulse")
# The commanded peak Y velocity every grid so far has been driven at. It is
# also where the 4 m/s2 command-acceleration cap starts to bind, so --peak
# only ever lowers it: a smaller request passes through the catalogue
# untouched and keeps the carriage inside the joint servos' linear range,
# which is the one thing moving the band did not do.
DEFAULT_PEAK = .20
# The narrow-band variant of the grid, selected with --band. Nothing about the
# comparison changes; only where the disturbance sits moves. Below about 1 Hz
# the arm's position feedback absorbs the base motion on its own and the
# inertial feedforward has little left to add; above about 5 Hz the joint
# servos are past their corner and into their resonance, so a correct torque
# does not reach the tool. The broadband spectra above cross both edges, which
# spends most of the disturbance where no feedforward can be measured.
#
# The spectra are the band catalogue's test split, so a residual fitted on that
# collection has never seen them; the closed loop then draws its own phases
# from its own seeds on top of that. The single tones are the middle of each
# spectrum, as they are for the broadband grid.
BAND_SPECTRA = profiles.BAND_CLOSED_LOOP_SPECTRA
BAND_SINGLE_TONES = (3.25, 3.90)

# The fixed-signature variant of the grid, selected with --machine. It answers
# the objection that both grids above share: they draw a fresh phase seed per
# run, and in places a fresh tone set, so how hard a run is depends on the
# draw. A real base disturbance is not like that - machine vibration sits at
# frequencies the plant fixes and does not move between runs - and the draw
# has a measurable cost here. At a requested 0.20 m/s the 4 m/s^2
# command-acceleration cap clips the two band spectra to 0.2000 and 0.1831 m/s,
# so the cases being compared are not even driven at the same amplitude.
#
# Under --machine the tones and the phases are constants in profiles.py, the
# phases were chosen to put the acceleration cap out of reach, and both cases
# realise exactly the peak they are asked for. Difficulty is then one knob,
# --peak, usable over the whole 0 to 0.30 m/s command range instead of only
# downwards from 0.20.
#
# The two cases differ in structure rather than in numbers: `drive` is a pure
# harmonic stack and so periodic within a run, `hall` is five unrelated tones
# and so periodic only over the whole window. A learnt residual that helps on
# the first and not the second learnt the period, not the response.
#
# Both span about 1 to 7 Hz. The band is wide because the ceiling on what any
# feedforward can remove was measured on four archived grids and tracked the
# drive's width, not its amplitude; profiles.py carries that table and the
# reasoning. One tone set is selected per session, not per run, and which one
# depends on profiles.MACHINE_ON_MODE - set UR5E_MACHINE_ON_MODE=1 in the
# environment to add a line on the 1.954 Hz shoulder_pan mode and nothing
# else. That flag is read inside profiles.machine_closed_loop, so --machine
# here means the same thing either way and session.json records the tones and
# phases that were actually driven.
MACHINE_SIGNATURES = profiles.machine_signatures()


def linear_configuration(family, seed, index, band=False, peak=DEFAULT_PEAK,
                         machine=False):
    """One case's commanded Y velocity, in whichever stimulus family is asked for.

    `seed` only draws phases, and only the multisine has phases to draw; the
    other two carry it so that every trial still records which draw it belongs
    to and so the three families pair up case for case.

    Under `machine` the Y axis draws nothing: its tones and phases are
    constants, so `seed` is ignored for this axis and the run carries no seed
    key at all. The rotation column still draws from it, which is the only
    reason --seeds is still required.
    """
    if machine:
        if family != "multisine":
            raise ValueError("the machine profile is its own stimulus family")
        return profiles.machine_closed_loop(index, peak)
    if family == "multisine":
        rows = []
        spectra = BAND_SPECTRA if band else SPECTRA
        profiles.add_seed_study_multisine(rows, "test", (spectra[index],), seed, (peak,))
        return rows[0]
    if family == "single":
        tones = BAND_SINGLE_TONES if band else SINGLE_TONES
        return dict(run=f"combination_{index + 1}_single", family="single", split="test",
                    holdout="", duration=10., frequency=tones[index], peak=peak, seed=seed)
    if band:
        raise ValueError("the pulse family is wideband by construction")
    if peak != DEFAULT_PEAK:
        raise ValueError("the pulse family carries its own peak velocity")
    return dict(run=f"combination_{index + 1}_pulse", family="pulse", split="test",
                holdout="", duration=10., width=PULSE_WIDTHS[index],
                gap=PULSE_GAPS[index], peak=.30, seed=seed)


def configurations(seeds, family="multisine", band=False, peak=DEFAULT_PEAK,
                   machine=False):
    """The four cases: two phase draws, each with and without base rotation.

    Rotation stays the same multisine in every family. The column it feeds is
    "is the base turning as well", and holding it fixed keeps that question the
    same one whichever way the Y axis is being driven. --band and --machine
    move the Y axis only, for the same reason: the rotation column has to stay
    comparable with the broadband runs. Rotation is also the one place a phase
    draw is still wanted, which is why --seeds survives --machine: two
    rotation draws are what make the two cases independent repeats of the "is
    the base turning as well" question, while the Y axis they sit on top of is
    now identical from run to run.
    """
    cases = {}
    for index, seed in enumerate(seeds):
        linear = linear_configuration(family, seed, index, band, peak, machine)
        for mixed in (False, True):
            name = f"{'mixed' if mixed else 'translation'}_{index + 1}"
            cases[name] = dict(linear=linear, angular=angle_configuration(seed, index) if mixed else None)
    return cases


class CombinationRecorder(Recorder):
    def __init__(self):
        self.observation = None
        self.rotation = None
        self.omega = (0., 0., 0.)
        self.diagnostics = []
        super().__init__()
        rospy.Subscriber("/feedforward_combinations/carriage", Odometry, self._carriage,
                         queue_size=400, tcp_nodelay=True)
        rospy.Subscriber("/gantry/base_odometry_fitted", Odometry, self._motion,
                         queue_size=200, tcp_nodelay=True)
        rospy.Subscriber(f"/{ARM}/inertial_feedforward_state", InertialFeedforwardState,
                         self.diagnostics.append, queue_size=200, tcp_nodelay=True)

    def _base(self, msg):
        self.rotation = world_to_base(msg.pose.pose)

    def _motion(self, msg):
        omega = msg.twist.twist.angular
        self.omega = (omega.x, omega.y, omega.z)

    def _carriage(self, msg):
        pose, velocity = msg.pose.pose.position, msg.twist.twist.linear.y
        stamp = msg.header.stamp.to_sec()
        self.observation = (stamp, velocity)
        self.base.append((stamp, pose.x, pose.y, pose.z, velocity, *self.omega))

    @property
    def y(self):
        return self.base[-1][2] - self.neutral if self.base else None


class Runner:
    def __init__(self, recorder, models):
        self.recorder, self.models = recorder, models
        self.linear = rospy.Publisher(f"/{GANTRY}/command", Float64MultiArray, queue_size=1)
        self.attitude = rospy.Publisher("/gantry_attitude_controller/command",
                                        Float64MultiArray, queue_size=1)
        self.acceleration = rospy.Publisher("/gantry/base_linear_acceleration",
                                            Vector3Stamped, queue_size=1)
        self.angular_rate = rospy.Publisher("/gantry/target_angular_velocity", Vector3Stamped, queue_size=1)
        self.angular_acc = rospy.Publisher("/gantry/target_angular_acceleration", Vector3Stamped, queue_size=1)
        self.switch = rospy.ServiceProxy("/controller_manager/switch_controller", SwitchController)
        self.trajectory = actionlib.SimpleActionClient(f"/{TRAJECTORY}/follow_joint_trajectory",
                                                       FollowJointTrajectoryAction)

    def reset(self, hold, pose):
        # Driving through the trajectory controller clears the previous arm
        # reference before each trial. Otherwise a quiet command can still
        # leave the arm ringing after the preceding disturbance.
        assert self.switch([TRAJECTORY], [ARM], 2, False, 5.0).ok, "trajectory reset failed"
        recentre(self, self.recorder)
        move_arm_to_pose(self.trajectory, pose, duration=2.0)
        assert self.switch([ARM], [TRAJECTORY], 2, False, 5.0).ok, "Cartesian reset failed"
        rospy.sleep(1.5)
        hold_current_pose(hold)
        rospy.sleep(2.0)
        return np.asarray(self.recorder.tip[-1][1:])

    @staticmethod
    def vector(pub, stamp, frame, coordinate):
        msg = Vector3Stamped()
        msg.header.stamp, msg.header.frame_id = stamp, frame
        msg.vector.x, msg.vector.y, msg.vector.z = (float(value) for value in coordinate)
        pub.publish(msg)

    def send(self, value, acceleration, stamp, angles=(0., 0., 0.), omega=(0., 0., 0.),
             alpha=(0., 0., 0.)):
        self.linear.publish(Float64MultiArray(data=[0., float(value), 0.]))
        self.attitude.publish(Float64MultiArray(data=[float(angle) for angle in reversed(angles)]))
        self.vector(self.angular_rate, stamp, "world", omega)
        self.vector(self.angular_acc, stamp, "world", alpha)
        if acceleration is not None:
            self.vector(self.acceleration, stamp, "base_link", self.recorder.rotation[:, 1] * acceleration)

    def run(self, wave, group, slot, kinematics):
        estimator, residual = group
        model_dir = self.models / estimator
        physics = BaseResponse(20.61, 0.25) if estimator == "second_order" else (
            DynamicsResponse.load(model_dir / "model_dynamics.json"))
        model = None if residual == "none" else AccelerationModel(model_dir / f"model_{residual}.json")
        t, v, a, angular = wave
        rate = rospy.Rate(RATE)
        now = rospy.Time.now()
        tick = ((now.to_nsec() // 40_000_000) + 2) * 40_000_000 + slot * 1_000_000
        start = rospy.Time(0, tick)
        rospy.sleep(start - rospy.Time.now())
        rate.last_time = start
        begin = start.to_sec() + PRE_ROLL
        end = begin + t[-1]
        data = []
        fallback = 0
        while not rospy.is_shutdown():
            stamp = rospy.Time.now()
            elapsed = (stamp - start).to_sec() - PRE_ROLL
            if elapsed > t[-1] + POST_ROLL:
                break
            velocity = float(np.interp(elapsed, t, v, left=0., right=0.))
            shifted = float(np.interp(elapsed - physics.delay * STEP, t, a, left=0., right=0.))
            acceleration = physics(shifted, STEP)
            observed_stamp, observed_y = self.recorder.observation
            if model is not None:
                if -1e-8 <= stamp.to_sec() - observed_stamp <= 2 * STEP + 1e-8:
                    acceleration = model.step(acceleration, velocity, observed_y, stamp.to_sec())
                else:
                    model.samples = 0
                    model.outputs.clear()
                    fallback += 1
            if angular is not None and 0. <= elapsed <= t[-1]:
                turn = angular(elapsed)
                omega, alpha = kinematics(turn.position, turn.velocity, turn.acceleration)
                self.send(velocity, acceleration, stamp, turn.position, omega, alpha)
            else:
                self.send(velocity, acceleration, stamp)
            data.append((stamp.to_sec(), velocity, shifted, acceleration))
            if abs(self.recorder.y) > profiles.TRAVEL_GUARD:
                raise RuntimeError("Y axis exceeded the existing travel guard")
            rate.sleep()
        self.send(0., 0., rospy.Time.now())
        return begin, end, data, fallback


def ready(recorder):
    deadline = time.monotonic() + 50
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        if recorder.base and recorder.tip and recorder.rotation is not None and not rospy.Time.now().is_zero():
            return
        rospy.rostime.wallsleep(.05)
    raise RuntimeError("no stamped base and tool data")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--mode", choices=("off", "legacy", "six_dof"), required=True)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--seeds", type=int, nargs=2, required=True)
    parser.add_argument("--pose", default=DEFAULT_POSE)
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument("--band", action="store_true",
                         help="drive the Y axis inside 2 to 5 Hz instead of the broadband spectra")
    profile.add_argument("--machine", action="store_true",
                         help="drive the Y axis with the two fixed machine signatures: no "
                              "phase or spectrum draw, every case driven at exactly --peak, "
                              "and --peak usable up to the %.2f m/s command limit"
                              % profiles.MACHINE_PEAK_CEILING)
    parser.add_argument("--peak", type=float, default=DEFAULT_PEAK,
                        help="commanded peak Y velocity in m/s; the default is where the "
                             "command-acceleration cap binds, so only lower values do anything")
    parser.add_argument("--family", choices=FAMILIES, default="multisine",
                        help="stimulus family for the Y axis; rotation stays multisine")
    subset = parser.add_mutually_exclusive_group()
    subset.add_argument("--smoke", action="store_true")
    subset.add_argument("--reset-probe", action="store_true", help="test resets in two consecutive mixed trials")
    subset.add_argument("--only-cell", nargs=3, metavar=("CASE", "ESTIMATOR", "RESIDUAL"),
                        help="run one matrix cell in a fresh simulation")
    subset.add_argument("--only-seed", choices=(1, 2), type=int,
                        help="run both cases for one seed, preserving the full matrix's order and phase slots")
    subset.add_argument("--only-option", nargs=2, metavar=("ESTIMATOR", "RESIDUAL"),
                        help="run all four cases with one estimator and residual, for a screen "
                             "over a controller setting rather than over the matrix")
    args = parser.parse_args(rospy.myargv()[1:])
    options = list(itertools.product(RESIDUALS, ESTIMATORS))
    options = [(estimator, residual) for residual, estimator in options]
    if args.mode == "off":
        if args.reset_probe or args.smoke:
            parser.error("use --only-seed or --only-cell to select a feedback-only subset")
        options = [("second_order", "none")]
    if args.machine and args.family != "multisine":
        parser.error("--machine is its own stimulus family; leave --family at multisine")
    # The seeded profiles are already at the acceleration cap at DEFAULT_PEAK, so
    # --peak can only lower them. The machine signatures are phased to keep the
    # cap out of reach, so there --peak is a real knob in both directions and the
    # only limit is the command velocity itself.
    ceiling = profiles.MACHINE_PEAK_CEILING if args.machine else DEFAULT_PEAK
    if args.peak > ceiling:
        parser.error("--peak above %.2f m/s %s" % (ceiling,
                     "is past the command velocity limit" if args.machine
                     else "only hits the command-acceleration cap"))
    cases = configurations(args.seeds, args.family, args.band, args.peak, args.machine)
    case_order = {name: index for index, name in enumerate(cases)}
    slots = {name: 8 * index % 40 for name, index in case_order.items()}
    if args.only_cell:
        name, estimator, residual = args.only_cell
        if name not in cases or (estimator, residual) not in options:
            parser.error("unknown matrix cell")
        cases = {name: cases[name]}
        options = [(estimator, residual)]
    elif args.smoke:
        cases = {"mixed_1": cases["mixed_1"]}
        options = [("second_order", "none")]
    elif args.reset_probe:
        cases = {"mixed_1": cases["mixed_1"]}
        options = [("second_order", "none"), ("second_order", "ridge")]
    elif args.only_option:
        option = (args.only_option[0], args.only_option[1])
        if option not in options:
            parser.error("unknown estimator and residual")
        options = [option]
    elif args.only_seed:
        cases = {name: case for name, case in cases.items() if name.endswith(f"_{args.only_seed}")}

    path = Path(rospkg.RosPack().get_path("sim_bringup")) / "scripts"
    sys.path.insert(0, str(path))
    from gantry_kinematics import angular_motion
    from multisine import RotationMultisine

    waves = {}
    for name, config in cases.items():
        t, v = profiles.command(config["linear"])
        angular = (RotationMultisine.from_config(config["angular"], on_exceed="error")[0]
                   if config["angular"] else None)
        waves[name] = (t, v, np.gradient(v, t), angular)

    rospy.init_node("compare_feedforward_combinations", anonymous=True)
    assert rospy.get_param(f"/{ARM}/base_feedforward_mode") == args.mode
    assert rospy.get_param(f"/{ARM}/inertia_feedforward") is True
    reference_pd = rospy.get_param(f"/{ARM}/inertia_reference_pd", None)
    if args.mode == "six_dof":
        assert rospy.get_param(f"/{ARM}/rotation_gate") == "commanded"
    recorder = CombinationRecorder()
    hold = rospy.Publisher("/now_equilibrium", PoseStamped, queue_size=1, latch=True)
    runner = Runner(recorder, args.models)
    rospy.on_shutdown(lambda: runner.linear.publish(Float64MultiArray(data=[0., 0., 0.])))
    ready(recorder)
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        if runner.linear.get_num_connections() and runner.attitude.get_num_connections():
            break
        rospy.rostime.wallsleep(.05)
    assert runner.linear.get_num_connections() and runner.attitude.get_num_connections(), "gantry not ready"
    start_controllers(hold, args.pose, manage_gantry=False)
    assert runner.trajectory.wait_for_server(rospy.Duration(10.0)), "trajectory action unavailable"
    rospy.sleep(3.)
    reference = np.asarray(recorder.tip[-1][1:])
    recorder.neutral = recorder.base[-1][2]
    rospy.loginfo("world reference %s", reference[:3])
    (args.out / "session.json").write_text(json.dumps(dict(mode=args.mode, pose=args.pose,
        family=args.family, band=args.band, machine=args.machine, peak=args.peak,
        cases=cases, reference=reference.tolist(),
        neutral_y=recorder.neutral,
        reference_pd=reference_pd), indent=2), encoding="utf-8")

    rows = []
    for name, wave in waves.items():
        shift = 2 * case_order[name] % len(options)
        order = options[shift:] + options[:shift]
        if args.mode == "six_dof":
            order = order[::-1]
        for estimator, residual in order:
            trial_reference = runner.reset(hold, args.pose)
            base_i, tip_i, diag_i = len(recorder.base), len(recorder.tip), len(recorder.diagnostics)
            offset = 1000 * float(np.linalg.norm(trial_reference[:3] - reference[:3]))
            begin, end, commands, fallback = runner.run(wave, (estimator, residual),
                                                       slots[name], angular_motion)
            base, tip = recorder.base[base_i:], recorder.tip[tip_i:]
            diag = [msg for msg in recorder.diagnostics[diag_i:] if begin <= msg.header.stamp.to_sec() <= end]
            metric = tip_metrics(tip, trial_reference, begin, end)
            quiet = tip_metrics(tip, trial_reference, begin - .5, begin)
            assert metric and quiet and (args.mode == "off" or diag), f"missing scores for {name}/{estimator}/{residual}"
            if args.mode == "off":
                assert not any(msg.active for msg in diag), "feedforward active in feedback-only mode"
            max_offset = max((abs(value) for msg in diag for value in msg.inertial_offset), default=0.)
            if reference_pd is not None and args.mode != "off":
                assert 0. < max_offset <= .025 + 1.e-8, f"missing or unbounded position offset: {max_offset}"
                for msg in diag:
                    assert np.allclose(np.asarray(msg.final_position) - msg.nominal_position,
                                       msg.inertial_offset, rtol=0., atol=1.e-9)
            in_window = np.asarray([row for row in base if begin <= row[0] <= end])
            trace = args.out / "trials" / f"{name}__{estimator}__{residual}"
            trace.mkdir(parents=True)
            write_trace(trace / "base.csv", ["t", "x", "y", "z", "vy", "wx", "wy", "wz"], base)
            write_trace(trace / "tip.csv", ["t", "x", "y", "z", "qx", "qy", "qz", "qw"], tip)
            write_trace(trace / "command.csv", ["t", "vy_command", "ay_input", "ay_published"], commands)
            write_trace(trace / "target.csv", ["x", "y", "z", "qx", "qy", "qz", "qw"], [trial_reference])
            # The controller's own view of the cycle, which is what an
            # output-side correction has to be fitted against: the model torque
            # it asked for, the learned correction added to it, and the offset
            # the servo inversion turned the pair into. Without this the
            # relationship between the published base acceleration and the
            # torque the model derives from it has to be re-derived from the
            # kinematics instead of simply read off.
            if diag:
                fields = ("inertial_torque", "correction_torque", "inertial_offset",
                          "final_position")
                names = ["t", "active"] + [f"{field}_{j}" for field in fields
                                           for j in range(len(diag[0].joint_names))]
                write_trace(trace / "diagnostics.csv", names,
                            [(msg.header.stamp.to_sec(), float(msg.active),
                              *msg.inertial_torque, *msg.correction_torque,
                              *msg.inertial_offset, *msg.final_position) for msg in diag])
            recover = recovery_time(tip, trial_reference, end, 1.0)
            recover_loose = recovery_time(tip, trial_reference, end, 6.0)
            rows.append(dict(mode=args.mode, family=args.family, case=name,
                             estimator=estimator, residual=residual,
                             phase_seed=cases[name]["linear"].get("seed"), start_offset_mm=offset,
                             pre_roll_rms_mm=quiet["position_rms_mm"],
                             base_velocity_rms=float(np.sqrt(np.mean(in_window[:,4]**2))),
                             base_omega_rms=float(np.sqrt(np.mean(np.sum(in_window[:,5:]**2, axis=1)))),
                             active=float(np.mean([msg.active for msg in diag])) if diag else 0.,
                             max_inertia_offset_rad=max_offset,
                             rotation_active=float(np.mean([msg.rotation_excited for msg in diag])) if diag else 0.,
                             attitude_fresh=float(np.mean([msg.attitude_fresh for msg in diag])) if diag else None,
                             fallback_steps=fallback, recovery_1mm_s=recover, recovery_6mm_s=recover_loose,
                             **metric))
            write_rows(args.out / "trials.csv", rows)
            rospy.loginfo("[%d/%d] %s %s %s RMS %.3f mm, rot active %.1f%%", len(rows),
                          len(waves)*len(options), name, estimator, residual, metric["position_rms_mm"],
                          100*rows[-1]["rotation_active"])
    print("ALL DONE", flush=True)


if __name__ == "__main__":
    main()
