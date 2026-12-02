#!/usr/bin/env python3
"""Does the XYZ multisine put into the base what it says it does?

Three questions, one per tone of every enabled axis, answered from the same
steady window of one Gazebo run:

  stroke       the base's measured displacement amplitude against the
               amplitude the generator was configured with. The generator
               commands a velocity, the gantry's velocity loop follows it, and
               the base's position is what the arm actually feels - so this is
               the end-to-end check that the configured waveform is the
               waveform the base gets.

  acceleration the acceleration the node published on
               /gantry/base_linear_acceleration against the acceleration the
               base reached, taken as its velocity phasor times j*omega. This
               is verify_base_response.py's question, asked of a multisine and
               of all three axes rather than of one tone on Y: with
               BaseResponse on the ratio should be 1 in magnitude and 0 in
               phase. A multisine asks it of every tone at once, and - with
               three axes running - asks whether one scalar velocity-loop
               model per axis is still enough.

  separation   how much of a tone belonging to one axis shows up in the
               others' motion. gantry_multisine_xyz.yaml interleaves the three
               bands so that no two axes share a frequency, which makes this
               directly measurable: a tone driven on X should appear in X's
               displacement and not in Y's or Z's. Leakage here is cross-axis
               coupling in the gantry or the arm's reaction, not the
               generator, which is checked tone by tone off-line in
               sim_bringup/test/test_multisine.py.

The commanded amplitudes come from multisine.py reading the same YAML the node
read, so the reference is the configuration rather than a number retyped here.

It asks the same question of the multisine that
docs/experiments/inertia_mapping_200hz/verify_base_response.py asks of a
single tone, and is started the same way, but it lives here because what it
verifies is this generator rather than that experiment's results.

Usage: verify_multisine.py <output dir> [config.yaml ...]
       Default configs: sim_bringup's gantry_multisine.yaml and
       gantry_multisine_xyz.yaml.
"""
import csv
import importlib.util
import subprocess
import sys
from pathlib import Path

import numpy as np
import rosparam
import rospkg
import rospy
from controller_manager_msgs.srv import LoadController, SwitchController
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry

GANTRY = "gantry_velocity_controller"
AXES = ("x", "y", "z")
# Skip the ramp and the first second of steady state, then fit most of what is
# left. One second of margin at the end keeps the ramp-down out of the window.
SETTLE = 1.0
TAIL = 1.0
# How much of the band the fit has to resolve: two tones 0.25 Hz apart need
# 4 s to separate, and the closest pair in the shipped configs is 0.25 Hz.
MINIMUM_FIT = 4.0


def load_module(package, name):
    path = Path(rospkg.RosPack().get_path(package))/"scripts"/name
    spec = importlib.util.spec_from_file_location(name[:-3], path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def phasors(samples, begin, duration, omega):
    """Least squares offset + drift + every tone at once, as a - jb each.

    All the tones in one fit, not one at a time: fitting a single tone over a
    window that is not a whole number of periods of the others leaves their
    residue in the estimate.
    """
    data = np.asarray(samples)
    window = data[(data[:, 0] >= begin) & (data[:, 0] < begin + duration)]
    if len(window) < 50 * duration:
        raise AssertionError("only %d samples in %.1f s" % (len(window), duration))
    t = window[:, 0] - begin
    angles = t[:, None] * np.asarray(omega)
    design = np.column_stack((np.ones(len(t)), t, np.cos(angles), np.sin(angles)))
    coefficients = np.linalg.lstsq(design, window[:, 1], rcond=None)[0]
    n = len(omega)
    return coefficients[2:2+n] - 1j*coefficients[2+n:], len(window)


def start_gantry():
    config = Path(rospkg.RosPack().get_path("sim_bringup"))/"config"/("%s.yaml" % GANTRY)
    for content, namespace in rosparam.load_file(str(config)):
        rosparam.upload_params(namespace, content)
    rospy.wait_for_service("/controller_manager/load_controller", timeout=90.0)
    load = rospy.ServiceProxy("/controller_manager/load_controller", LoadController)
    switch = rospy.ServiceProxy("/controller_manager/switch_controller", SwitchController)
    assert load(GANTRY).ok, "could not load the gantry controller"
    assert switch([GANTRY], [], 2, False, 5.0).ok, "could not start the gantry controller"
    rospy.loginfo("gantry velocity controller is running")


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    package = Path(rospkg.RosPack().get_path("sim_bringup"))
    configs = [Path(name) for name in sys.argv[2:]] or [
        package/"config"/"gantry_multisine.yaml",
        package/"config"/"gantry_multisine_xyz.yaml",
    ]
    multisine = load_module("sim_bringup", "multisine.py")

    rospy.init_node("verify_multisine", anonymous=True)
    published, measured = [], []
    rospy.Subscriber("/gantry/base_linear_acceleration", Vector3Stamped,
                     lambda m: published.append((m.header.stamp.to_sec(),
                                                 m.vector.x, m.vector.y, m.vector.z)),
                     queue_size=400, tcp_nodelay=True)
    rospy.Subscriber("/base_pose_ground_truth", Odometry,
                     lambda m: measured.append((m.header.stamp.to_sec(),
                                                m.pose.pose.position.x,
                                                m.pose.pose.position.y,
                                                m.pose.pose.position.z,
                                                m.twist.twist.linear.x,
                                                m.twist.twist.linear.y,
                                                m.twist.twist.linear.z)),
                     queue_size=400, tcp_nodelay=True)

    deadline = rospy.Time.now() + rospy.Duration(90)
    while not measured and rospy.Time.now() < deadline:
        rospy.sleep(0.2)
    assert measured, "no /base_pose_ground_truth"
    start_gantry()

    rows = []
    for config in configs:
        wave, report = multisine.load(str(config))
        rospy.loginfo("verify_multisine: %s drives %s", config.name, ",".join(wave.axes))
        for line in multisine.describe(wave):
            rospy.loginfo("  %s", line)

        first_published, first_measured = len(published), len(measured)
        log = out/("drive-%s.log" % config.stem)
        with log.open("w") as stream:
            subprocess.run(["rosrun", "sim_bringup", "gantry_disturbance.py",
                            "_config:=%s" % config],
                           stdout=stream, stderr=subprocess.STDOUT, check=True,
                           timeout=60 + 4*wave.total)
        rospy.sleep(0.5)
        run_published = published[first_published:]
        run_measured = measured[first_measured:]
        assert len(run_published) > 0.5*wave.rate*wave.total, len(run_published)

        begin = run_published[0][0] + wave.envelope.ramp_up + SETTLE
        fit = wave.duration - SETTLE - TAIL
        assert fit >= MINIMUM_FIT, (
            "%s: only %.1f s of steady state left to fit, and the closest pair of "
            "tones needs %.1f s to separate" % (config.name, fit, MINIMUM_FIT))

        # Every tone of every enabled axis, so that a tone can be looked for on
        # the axes it does not belong to.
        tones = sorted({float(f) for axis in wave.axes
                        for f in wave.waveforms[axis].frequencies})
        omega = 2.0*np.pi*np.asarray(tones)
        displacement, velocity, acceleration, counts = {}, {}, {}, {}
        for index, axis in enumerate(AXES):
            displacement[axis], counts[axis] = phasors(
                [(r[0], r[1+index]) for r in run_measured], begin, fit, omega)
            velocity[axis], _ = phasors(
                [(r[0], r[4+index]) for r in run_measured], begin, fit, omega)
            acceleration[axis], _ = phasors(
                [(r[0], r[1+index]) for r in run_published], begin, fit, omega)

        for axis in wave.axes:
            waveform = wave.waveforms[axis]
            others = [other for other in AXES if other != axis]
            for frequency, commanded in zip(waveform.frequencies, waveform.amplitudes):
                tone = tones.index(float(frequency))
                base_x = displacement[axis][tone]
                base_a = 1j*omega[tone]*velocity[axis][tone]
                published_a = acceleration[axis][tone]
                # Only meaningful if the base moved at this tone at all.
                assert abs(base_x) > 0.2*commanded, (
                    "%s %.2f Hz: commanded %.5f m, base reached %.5f m - is the "
                    "gantry controller running?" % (axis, frequency, commanded, abs(base_x)))
                ratio = published_a/base_a
                leak = max(abs(displacement[other][tone]) for other in others)
                rows.append(dict(
                    config=config.stem, axis=axis, frequency_hz=frequency,
                    commanded_mm=1000*commanded, base_mm=1000*abs(base_x),
                    stroke_ratio=abs(base_x)/commanded,
                    published_m_s2=abs(published_a), base_m_s2=abs(base_a),
                    acceleration_ratio=abs(ratio),
                    acceleration_phase_deg=np.degrees(np.angle(ratio)),
                    cross_axis_mm=1000*leak,
                    separation_pct=100*leak/abs(base_x),
                    samples=counts[axis], fit_s=fit))
                rospy.loginfo("%s %s %5.2f Hz: stroke %.4f/%.4f mm (%.3f), "
                              "accel %.4f/%.4f (%.4f, %+.2f deg), leak %.3f %%",
                              config.stem, axis, frequency, 1000*abs(base_x),
                              1000*commanded, abs(base_x)/commanded, abs(published_a),
                              abs(base_a), abs(ratio), np.degrees(np.angle(ratio)),
                              100*leak/abs(base_x))

    path = out/"multisine-verification.csv"
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    print()
    print("config                     axis     f  commanded     base  stroke   accel    phase   leak%")
    for row in rows:
        print("%-24s  %s  %5.2f  %9.4f %8.4f  %6.3f  %6.4f  %+7.3f  %6.2f"
              % (row["config"], row["axis"], row["frequency_hz"], row["commanded_mm"],
                 row["base_mm"], row["stroke_ratio"], row["acceleration_ratio"],
                 row["acceleration_phase_deg"], row["separation_pct"]))
    print()
    for config in sorted({row["config"] for row in rows}):
        subset = [r for r in rows if r["config"] == config]
        print("%s: stroke ratio %.3f to %.3f, worst |accel ratio - 1| %.4f, "
              "worst |phase| %.3f deg, worst leak %.2f %%"
              % (config,
                 min(r["stroke_ratio"] for r in subset),
                 max(r["stroke_ratio"] for r in subset),
                 max(abs(r["acceleration_ratio"]-1) for r in subset),
                 max(abs(r["acceleration_phase_deg"]) for r in subset),
                 max(r["separation_pct"] for r in subset)))
    print("wrote %s" % path)
    print("ALL DONE")


if __name__ == "__main__":
    main()
