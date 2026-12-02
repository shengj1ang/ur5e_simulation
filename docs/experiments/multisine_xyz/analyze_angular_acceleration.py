#!/usr/bin/env python3
"""Is BaseMotionState's acceleration usable as a feedforward input?

Stage 3 publishes `/gantry/base_motion_state`, whose acceleration field is a
first-order backward difference of consecutive `/base_pose_ground_truth` twist
samples (`base_motion_state.py`). The six-axis verification found a 53.5 rad/s^2
peak in the yaw single-axis steady window, against a commanded peak of
0.609 rad/s^2 - 88 times larger. This asks where that comes from, and whether
the estimator's bandwidth and delay are good enough to feed the stage 4
rotational feedforward.

WHAT IT MEASURES

For every case the six-axis verification wrote a `<case>_state.csv` for, over
the same steady window the verification scored (the record trimmed by the ramp
plus 1.25 s at each end), and for each of three views of the same motion:

  pose        the base_link position, and roll/pitch/yaw taken from the
              reported quaternion. A measurement, and the one with no
              differentiation in it.
  twist       the linear and angular velocity exactly as the p3d plugin
              reports them. Also a measurement, by a different route.
  pose-rate   the twist re-derived here by differentiating `pose`, for
              comparison with what p3d reports.
  accel       `BaseMotionState.acceleration`, i.e. the backward difference of
              `twist`. This is the signal in question.

each one gets its peak, its RMS, and how its power splits across 0.5-3 Hz
(where the shipped six-axis configurations put their tones), 3-10 Hz, and
above 10 Hz. The commanded peaks come from `multisine.py` reading the same
case YAML the run was driven with, so the reference is the configuration
rather than a number retyped here.

A signal whose power sits above 10 Hz while the *pose* has none there is not
measuring motion. That is the test this script exists to apply.

It also tabulates the estimator's own transfer function. A backward difference
`(v[n] - v[n-1])/T` estimates the acceleration at `t - T/2`, so against the
true acceleration it is

    H(jw) = (1 - exp(-jwT)) / (jwT),   |H| = sinc(wT/2),   arg H = -wT/2

a pure T/2 delay at every frequency with a gain that only droops. Those are
the "bandwidth and delay" the signal has to be checked for before it feeds
anything, and they are a property of T alone, so the table is independent of
the run.

Usage: analyze_angular_acceleration.py <stage 3 output dir> [--out DIR]

  <stage 3 output dir>  where verify_six_dof.py wrote <case>_state.csv and
                        <case>.yaml, e.g.
                        ~/ur5e_sim_ws/experiment_results/stage3_six_dof
  --out                 where to write the two result CSVs; defaults to this
                        script's own directory, which is where the committed
                        copies live.
"""
import argparse
import csv
import importlib.util
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
# docs/experiments/multisine_xyz -> the repository root -> sim_bringup.
PACKAGE = HERE.parent.parent.parent/"sim"/"sim_bringup"

CASES = ("translation", "roll", "pitch", "yaw", "rotation", "mixed")
# The bands the split is reported over. 0.5-3 Hz covers every tone in the
# shipped six-axis configurations; 10 Hz is comfortably above them.
TONE_BAND = (0.5, 3.0)
MID_BAND = (3.0, 10.0)
# The ramp the configurations use, plus the margin verify_six_dof.py trims.
TRIM = 2.25
# Frequencies the estimator's transfer function is tabulated at.
BANDWIDTH_POINTS = (1.0, 1.125, 1.625, 2.0, 4.0, 8.0, 12.5, 25.0, 50.0, 99.0)


def load_multisine():
    path = PACKAGE/"scripts"/"multisine.py"
    if not path.is_file():                      # not run from a checkout
        import rospkg
        path = Path(rospkg.RosPack().get_path("sim_bringup"))/"scripts"/"multisine.py"
    spec = importlib.util.spec_from_file_location("multisine", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def yaw_pitch_roll(q):
    """Intrinsic Z-Y-X angles from (x, y, z, w) quaternions, as roll/pitch/yaw.

    The same convention gantry_kinematics.py builds the gantry's rotation
    stack in, so an angle here is the joint angle the generator commanded.
    """
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = np.arcsin(np.clip(2*(w*y - z*x), -1.0, 1.0))
    yaw = np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return np.column_stack((roll, pitch, yaw))


def power_split(values, step):
    """Fraction of the variance in each band, and the peak and RMS."""
    centred = np.asarray(values, dtype=float)
    centred = centred - centred.mean()
    window = np.hanning(len(centred))
    frequency = np.fft.rfftfreq(len(centred), step)
    power = np.abs(np.fft.rfft(centred*window))**2
    total = power.sum()
    if total <= 0.0:
        return dict(peak=0.0, rms=0.0, tone_pct=0.0, mid_pct=0.0, high_pct=0.0)
    inside = (frequency >= TONE_BAND[0]) & (frequency <= TONE_BAND[1])
    middle = (frequency > MID_BAND[0]) & (frequency <= MID_BAND[1])
    above = frequency > MID_BAND[1]
    return dict(peak=float(np.max(np.abs(centred))), rms=float(np.std(centred)),
                tone_pct=100*float(power[inside].sum()/total),
                mid_pct=100*float(power[middle].sum()/total),
                high_pct=100*float(power[above].sum()/total))


def commanded_peaks(multisine, path):
    """Peak |position| and |acceleration| per axis, from the case YAML.

    Returned keyed the way the state record names things: x/y/z in metres and
    roll/pitch/yaw in radians, whichever the case enables.
    """
    import yaml
    config = yaml.safe_load(path.read_text())
    # run_waveforms splits a six-axis configuration into its translation and
    # rotation groups, the same call gantry_disturbance.py drives them with,
    # so these are the peaks the run was actually commanded at.
    peaks = {}
    for wave in multisine.run_waveforms(config):
        if wave is None:
            continue
        for axis in wave.axes:
            peaks[axis] = (wave.report.peaks[axis]["displacement"],
                           wave.report.peaks[axis]["acceleration"])
    return peaks


def read_state(path):
    rows = list(csv.DictReader(path.open()))
    valid = [row for row in rows if row["acceleration_valid"] == "True"]
    if len(valid) < 100:
        raise AssertionError("%s has only %d valid samples" % (path.name, len(valid)))
    time = np.array([float(row["time_s"]) for row in valid])
    keep = (time > time[0] + TRIM) & (time < time[-1] - TRIM)
    if keep.sum() < 100:
        raise AssertionError("%s leaves only %d samples after trimming"
                             % (path.name, keep.sum()))

    def column(*names):
        return np.column_stack([[float(row[name]) for row in valid] for name in names])[keep]

    return dict(
        time=time[keep],
        position=column("x_m", "y_m", "z_m"),
        quaternion=column("qx", "qy", "qz", "qw"),
        linear=column("vx", "vy", "vz"),
        angular=column("wx", "wy", "wz"),
        linear_acceleration=column("ax", "ay", "az"),
        angular_acceleration=column("alpha_x", "alpha_y", "alpha_z"),
        samples=int(keep.sum()), total=len(valid))


def analyse(case, state, commanded):
    """One row per (signal, axis) for this case."""
    time = state["time"]
    step = float(np.median(np.diff(time)))
    angles = yaw_pitch_roll(state["quaternion"])
    # The twist p3d reports, against the twist the pose implies. np.gradient
    # is a central difference, so it has no delay of its own to confuse this.
    pose_rate = np.column_stack([np.gradient(state["position"][:, i], time) for i in range(3)]
                                + [np.gradient(angles[:, i], time) for i in range(3)])

    views = [
        ("pose", ("x", "y", "z"), state["position"], "m"),
        ("pose", ("roll", "pitch", "yaw"), angles, "rad"),
        ("twist", ("x", "y", "z"), state["linear"], "m/s"),
        ("twist", ("roll", "pitch", "yaw"), state["angular"], "rad/s"),
        ("pose-rate", ("x", "y", "z"), pose_rate[:, :3], "m/s"),
        ("pose-rate", ("roll", "pitch", "yaw"), pose_rate[:, 3:], "rad/s"),
        ("accel", ("x", "y", "z"), state["linear_acceleration"], "m/s^2"),
        ("accel", ("roll", "pitch", "yaw"), state["angular_acceleration"], "rad/s^2"),
    ]
    rows = []
    for view, names, data, unit in views:
        for index, axis in enumerate(names):
            split = power_split(data[:, index], step)
            driven = axis in commanded
            reference = None
            if driven:
                reference = commanded[axis][0] if view == "pose" else (
                    commanded[axis][1] if view == "accel" else None)
            rows.append(dict(
                case=case, signal=view, axis=axis, unit=unit, driven=driven,
                samples=state["samples"], rate_hz=round(1.0/step, 2),
                peak=round(split["peak"], 6), rms=round(split["rms"], 6),
                commanded_peak="" if reference is None else round(reference, 6),
                peak_over_commanded="" if not reference else round(split["peak"]/reference, 2),
                tone_band_pct=round(split["tone_pct"], 2),
                mid_band_pct=round(split["mid_pct"], 2),
                above_10hz_pct=round(split["high_pct"], 2)))
    return rows, step


def bandwidth_table(step):
    """The backward difference's gain and delay, from the sample interval."""
    rows = []
    for frequency in BANDWIDTH_POINTS:
        half = math.pi*frequency*step
        gain = np.sinc(half/math.pi)
        rows.append(dict(frequency_hz=frequency,
                         sample_interval_s=round(step, 6),
                         gain=round(float(gain), 6),
                         gain_error_pct=round(100*float(gain - 1.0), 4),
                         phase_deg=round(-math.degrees(half), 4),
                         delay_ms=round(500.0*step, 4)))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("source", type=Path, help="verify_six_dof.py output directory")
    parser.add_argument("--out", type=Path, default=HERE)
    arguments = parser.parse_args()
    arguments.out.mkdir(parents=True, exist_ok=True)
    multisine = load_multisine()

    rows, step = [], None
    for case in CASES:
        state_path = arguments.source/(case + "_state.csv")
        config_path = arguments.source/(case + ".yaml")
        if not state_path.is_file() or not config_path.is_file():
            print("skipping %s, no record" % case)
            continue
        state = read_state(state_path)
        case_rows, step = analyse(case, state, commanded_peaks(multisine, config_path))
        rows.extend(case_rows)
        print("%-12s %4d samples over %.2f s at %.1f Hz"
              % (case, state["samples"], state["time"][-1]-state["time"][0], 1.0/step))
    if not rows:
        sys.exit("no <case>_state.csv found in %s" % arguments.source)

    estimator = arguments.out/"angular-acceleration-estimator.csv"
    with estimator.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    bandwidth = arguments.out/"angular-acceleration-bandwidth.csv"
    table = bandwidth_table(step)
    with bandwidth.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)

    print()
    print("Power above 10 Hz, per signal. The pose has none there, so anything that")
    print("does is not measuring motion.")
    print()
    print("case          signal      axis    peak        x commanded   >10 Hz")
    for row in rows:
        if row["signal"] in ("pose", "twist", "accel") and row["driven"]:
            print("%-12s  %-10s  %-6s  %10.4f  %10s   %6.1f %%"
                  % (row["case"], row["signal"], row["axis"], row["peak"],
                     row["peak_over_commanded"] or "-", row["above_10hz_pct"]))
    print()
    print("Backward difference at T = %.4f s: a pure %.2f ms delay, gain" % (step, 500*step))
    for row in table:
        if row["frequency_hz"] in (1.125, 8.0, 25.0, 99.0):
            print("  %5.1f Hz  %+.2f %%" % (row["frequency_hz"], row["gain_error_pct"]))
    print()
    print("wrote %s" % estimator)
    print("wrote %s" % bandwidth)
    print("ALL DONE")


if __name__ == "__main__":
    main()
