#!/usr/bin/env python3
"""Identify the gantry's velocity loop, one axis at a time.

BaseResponse in gantry_disturbance.py predicts what the base does from what
the gantry was asked for, as a second-order low pass. Its 20.61 Hz and 0.25
were fitted on Y alone, and the first three-axis multisine run showed the
other two axes do not share them: Y overshoots its commanded stroke by 11.8 %
at 8 Hz where X and Z overshoot by 2.8 % and 1.0 %, so Y's model over-corrects
them by up to 15 %. This fits one model per axis.

MEASUREMENT

Drive one axis with one tone, with the correction **off** so that the
published acceleration is the commanded one, and measure

    H_plant(jw) = (j*w * base velocity phasor) / (commanded acceleration phasor)

over 1 to 8 Hz. That is the plant the model has to reproduce. Same excitation
as the archived Y identification: 1.5 m/s^2 of commanded acceleration, capped
at 5 mm of travel.

WHAT CAN BE FITTED, AND WHAT CANNOT

Not two parameters, and not three. The band is 1 to 8 Hz and the resonance is
somewhere above 20 Hz, so the measured response is nearly flat and the
parameters trade against each other. Fitting (frequency, damping, delay) to
synthetic data from a known model recovers it exactly when the data is clean,
and falls apart as soon as it is not: at 1 % gain and 0.3 degrees of phase
noise - better than this rig achieves - the recovered natural frequency of a
31.5 Hz plant scatters by a median 5.8 Hz and its damping by 0.12. Those
numbers would look like an identification and mean nothing. Below resonance a
second-order low pass has

    |H| = 1 + (1 - 2*zeta^2)*(W/w)^2 + O((W/w)^4)

so what low-band magnitude data pins is the single combination
(1 - 2*zeta^2)/w^2, not w and zeta apart.

So this fits **one parameter per axis**: the natural frequency, with the
damping held at the archived 0.25, against the measured **magnitude** only.
That choice is not a compromise, it is the identifiable quantity:

- One parameter is well determined where it matters. Across plants with true
  damping from 0.15 to 0.70, the best-fit fixed-damping model reproduces the
  measured in-band gain to within 0.3 %, against the 15 % error being fixed.
  Where the parameter itself is loosely determined - a nearly flat response -
  it is loose precisely because it barely affects the band: the gain effect of
  its whole spread under 1 % noise stays under 0.8 %.
- Magnitude only sidesteps the clock offset. The two streams carry different
  clocks' stamps - the node's `rospy.Time.now()` on the acceleration, Gazebo's
  physics stamp on the base odometry - and on a host that cannot hold real
  time that offset is about 2 ms here, measured three ways (README sections
  2.3, 4.2, 4.3). It corrupts phase and leaves magnitude alone. The phase is
  still reported, as that offset's diagnostic, and not fitted.

So the result is an **equivalent in-band model**, not the physical resonance,
and the reported natural frequency should be read that way. What is validated
is the correction over 0.5 to 8 Hz, which is the band the whole feedforward
lives in and the only band BaseResponse was ever claimed over.

The fit is validated by Y, which has to come back near the archived 20.61 Hz
from an independent measurement, or the X and Z numbers cannot be trusted
either.

Usage: identify_base_response.py <output dir> [axis ...]
       identify_base_response.py --from-csv <measured.csv> <output dir>
           refit from an earlier run's base-response-measured.csv, no Gazebo
"""
import csv
import importlib.util
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

GANTRY = "gantry_velocity_controller"
AXES = ("x", "y", "z")
FREQUENCIES = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0)
# Same excitation the archived Y identification used.
TARGET_ACCELERATION = 1.5
AMPLITUDE_CAP = 0.005
RAMP = 1.0
DURATION = 8.0
SETTLE = 2.5
FIT = 5.0
RATE = 200.0

# Only one parameter is identifiable from this band *at a given damping*, so
# the damping is not fitted but chosen from a short grid, and the natural
# frequency is fitted at each. The grid spans the shapes a second-order low
# pass can have below resonance: under 1/sqrt(2) it overshoots, at 1/sqrt(2)
# its gain is maximally flat, above it the gain rolls off from the start. Y
# needs the first (it overshoots 12.7 % at 8 Hz), Z needs the second (its gain
# is flat to 0.3 % but it still lags), and nothing here would have found that
# with the damping nailed to Y's value.
DAMPING_GRID = (0.25, 0.4, 0.55, 0.707, 0.9, 1.2)
# The archived Y model, which the Y fit has to come back near.
ARCHIVED = (20.61, 0.25)

# How the three candidates are chosen between, in percentage points of worst
# in-band gain error. Both are policy, stated here rather than buried:
#
# How close two candidate dampings' gain errors have to be before the phase
# score decides between them. A quarter of a point is inside this rig's own
# tone-to-tone scatter, which the flat Z trace puts at about 0.3 %.
IDENTITY_MARGIN_PCT = 0.25
# The archived model wins by this much more because every archived result -
# the whole of docs/inertial_feedforward_report.html and the Stage 1 baseline
# in this directory - was measured with it on Y. Replacing it with a refit
# changes the acceleration the inertial feedforward is fed, so a comparison
# against any of those results stops being like-for-like. Two points of
# residual gain error is a seventh of the 15 % error this identification
# exists to fix, so on an axis where the archived model is already that
# close, comparability is worth more than the refit.
COMPARABILITY_MARGIN_PCT = 2.0


def load_module(package, name):
    import rospkg
    path = Path(rospkg.RosPack().get_path(package))/"scripts"/name
    spec = importlib.util.spec_from_file_location(name[:-3], path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def phasor(times, values, frequency):
    """Least squares offset + drift + one tone, returned as a - jb."""
    t = np.asarray(times, dtype=float)
    t = t - t[0]
    omega = 2.0*np.pi*frequency
    design = np.column_stack((np.ones(len(t)), t, np.cos(omega*t), np.sin(omega*t)))
    c = np.linalg.lstsq(design, np.asarray(values, dtype=float), rcond=None)[0]
    return complex(c[2], -c[3])


def window(samples, begin, duration, column):
    data = np.asarray(samples)
    inside = data[(data[:, 0] >= begin) & (data[:, 0] < begin + duration)]
    if len(inside) < 100*duration:
        raise AssertionError("only %d samples in %.1f s" % (len(inside), duration))
    return inside[:, 0], inside[:, column]


def model_response(base_response_class, frequency, damping, tone, rate=RATE,
                   cycles=30, skip=10):
    """H_BaseResponse(j*2*pi*tone), by running the filter as it is implemented.

    Simulated rather than derived from the continuous transfer function: the
    filter is a trapezoidal discretisation evaluated at the publish rate, and
    that discretisation is part of what the archived fit absorbed - its
    docstring says the fit "folds in the hold on the velocity command, so
    re-identify it if `rate` changes much". Fitting the thing that actually
    runs makes the fitted number directly usable as the node's parameter.
    """
    step = 1.0/rate
    count = int(round(cycles*rate/tone))
    start = int(round(skip*rate/tone))
    times = np.arange(count)*step
    drive = np.sin(2.0*np.pi*tone*times)
    filtered = base_response_class(frequency, damping)
    out = np.empty(count)
    for index, value in enumerate(drive):
        out[index] = filtered(float(value), 0.0 if index == 0 else step)
    return (phasor(times[start:], out[start:], tone)
            / phasor(times[start:], drive[start:], tone))


def fit_at_damping(base_response_class, frequencies, gains, damping):
    """Fit the natural frequency to the measured magnitude at a given damping."""
    target = np.asarray(gains, dtype=float)

    def residual(parameters):
        return np.array([abs(model_response(base_response_class, parameters[0],
                                            damping, tone))
                         for tone in frequencies]) - target

    # Capped at a quarter of the publish rate: above that the trapezoidal
    # discretisation is no longer a faithful second-order response, and in
    # band such a filter is indistinguishable from identity anyway - which is
    # what `no correction` in the comparison below represents, and what an
    # axis with a flat plant should use instead of a filter pushed to a bound.
    solution = least_squares(residual, [ARCHIVED[0]], bounds=([5.0], [0.25*RATE]))
    return float(solution.x[0]), bool(solution.success)


def delay_spread(base_response_class, frequencies, phases_deg, frequency, damping):
    """How consistent a single clock offset would have to be for this model.

    The measured phase carries an unknown but *frequency-independent* clock
    offset (see the module docstring), so its absolute value says nothing
    about the model. What does say something is consistency: convert the
    per-tone phase residual into the delay that would explain it, and a model
    with the right lag shape gives the same delay at every tone. A model with
    the wrong shape gives a frequency-dependent one. The spread is therefore a
    phase score with the offset divided out, and it is what separates two
    candidates whose magnitudes the data cannot tell apart.
    """
    model_phase = np.array([math.degrees(np.angle(model_response(
        base_response_class, frequency, damping, tone))) for tone in frequencies])
    delays = equivalent_delay(frequencies, phases_deg, model_phase)
    return float(delays.max() - delays.min()), float(np.median(delays))


def fit_axis(base_response_class, frequencies, gains, phases_deg):
    """Choose (frequency, damping) over DAMPING_GRID. Magnitude first.

    The damping is chosen, not fitted: at a given damping the frequency is
    well determined by the magnitude, but the two together are not - see the
    module docstring. So fit the frequency at each damping in the grid, score
    by worst magnitude error, and where two candidates' magnitudes are within
    the rig's own scatter, prefer the one whose phase is consistent with a
    single clock offset.
    """
    target = np.asarray(gains, dtype=float)
    candidates = []
    for damping in DAMPING_GRID:
        frequency, converged = fit_at_damping(base_response_class, frequencies,
                                              gains, damping)
        model = np.array([abs(model_response(base_response_class, frequency,
                                             damping, tone))
                          for tone in frequencies])
        error = float(np.max(np.abs(model/target - 1.0)))
        spread, median = delay_spread(base_response_class, frequencies, phases_deg,
                                      frequency, damping)
        candidates.append(dict(frequency=frequency, damping=damping, model=model,
                               error=error, spread=spread, median=median,
                               converged=converged))
    best = min(candidates, key=lambda c: c["error"])
    close = [c for c in candidates
             if c["error"] <= best["error"] + IDENTITY_MARGIN_PCT/100.0]
    return min(close, key=lambda c: c["spread"]), candidates


def equivalent_delay(frequencies, measured_phase_deg, model_phase_deg):
    """The phase residual as a delay, per tone. Diagnostic, never fitted."""
    residual = np.asarray(measured_phase_deg) - np.asarray(model_phase_deg)
    # A lagging measurement is a negative phase residual; report the delay
    # that would produce it, in ms.
    return -residual/360.0/np.asarray(frequencies)*1000.0


def summarise(gantry, measured):
    """measured: {axis: [(frequency, gain, phase_deg), ...]}. Returns rows."""
    summary = []
    for axis in AXES:
        if axis not in measured:
            continue
        rows = sorted(measured[axis])
        frequencies = [row[0] for row in rows]
        gains = np.array([row[1] for row in rows])
        phases = np.array([row[2] for row in rows])

        chosen, candidates = fit_axis(gantry.BaseResponse, frequencies, gains, phases)
        archived_gain = np.array([abs(model_response(
            gantry.BaseResponse, ARCHIVED[0], ARCHIVED[1], tone))
            for tone in frequencies])
        archived_spread, _ = delay_spread(gantry.BaseResponse, frequencies, phases,
                                          ARCHIVED[0], ARCHIVED[1])
        # Three candidate corrections, scored two ways: the worst relative
        # error of the predicted gain against the measured one, and how
        # consistent a single clock offset the phase implies. "none" is
        # publishing the commanded acceleration as asked - a gain of exactly 1
        # and a phase of exactly 0 at every tone - so its delay spread is how
        # far the plant's own lag is from a pure delay.
        none_delays = equivalent_delay(frequencies, phases, np.zeros(len(frequencies)))
        summary.append(dict(
            axis=axis, fitted_frequency_hz=round(chosen["frequency"], 2),
            fitted_damping=chosen["damping"],
            measured_gain_at_8hz=round(float(gains[-1]), 4),
            error_fitted_pct=round(100*chosen["error"], 3),
            error_archived_pct=round(100*np.max(np.abs(archived_gain/gains - 1.0)), 3),
            error_no_correction_pct=round(100*np.max(np.abs(1.0/gains - 1.0)), 3),
            spread_fitted_ms=round(chosen["spread"], 3),
            spread_archived_ms=round(archived_spread, 3),
            spread_none_ms=round(float(none_delays.max()-none_delays.min()), 3),
            # Within a hundredth of a hertz of the cap counts as against it:
            # least_squares stops just short of a bound it is pressed into.
            at_bound=bool(0.25*RATE - chosen["frequency"] < 0.01),
            phase_residual_delay_ms_median=round(chosen["median"], 3),
            converged=chosen["converged"],
            damping_grid_gain_errors_pct=" ".join(
                "%.3f:%.2f" % (c["damping"], 100*c["error"]) for c in candidates)))
    for row in summary:
        candidates = {'fitted': row['error_fitted_pct'],
                      'archived': row['error_archived_pct'],
                      'none': row['error_no_correction_pct']}
        best = min(candidates, key=candidates.get)
        # Identity has to win outright, on both scores, not on a margin. It
        # is only ever competitive on gain - it reproduces a flat plant's
        # magnitude by doing nothing - and an axis whose gain is flat can
        # still lag, which identity then gets wrong by the whole lag. So it
        # takes the axis only when no model beats it on gain *and* none
        # explains the phase better.
        if (best == 'none'
                and row['spread_none_ms'] <= row['spread_fitted_ms']):
            best = 'none'
        elif candidates['archived'] <= candidates[best] + COMPARABILITY_MARGIN_PCT:
            best = 'archived'
        else:
            best = min(('fitted', 'none'), key=lambda name: candidates[name])
        row['recommended'] = best
    return summary


def measure(out, axes):
    """Drive every tone of every axis and return the measured plant response."""
    import rosparam
    import rospkg
    import rospy
    from controller_manager_msgs.srv import LoadController, SwitchController
    from geometry_msgs.msg import Vector3Stamped
    from nav_msgs.msg import Odometry

    rospy.init_node("identify_base_response", anonymous=True)
    published, moved = [], []
    rospy.Subscriber("/gantry/base_linear_acceleration", Vector3Stamped,
                     lambda m: published.append((m.header.stamp.to_sec(),
                                                 m.vector.x, m.vector.y, m.vector.z)),
                     queue_size=400, tcp_nodelay=True)
    rospy.Subscriber("/base_pose_ground_truth", Odometry,
                     lambda m: moved.append((m.header.stamp.to_sec(),
                                             m.twist.twist.linear.x,
                                             m.twist.twist.linear.y,
                                             m.twist.twist.linear.z)),
                     queue_size=400, tcp_nodelay=True)

    deadline = rospy.Time.now() + rospy.Duration(90)
    while not moved and rospy.Time.now() < deadline:
        rospy.sleep(0.2)
    assert moved, "no /base_pose_ground_truth"

    config = Path(rospkg.RosPack().get_path("sim_bringup"))/"config"/("%s.yaml" % GANTRY)
    for content, namespace in rosparam.load_file(str(config)):
        rosparam.upload_params(namespace, content)
    rospy.wait_for_service("/controller_manager/load_controller", timeout=90.0)
    load = rospy.ServiceProxy("/controller_manager/load_controller", LoadController)
    switch = rospy.ServiceProxy("/controller_manager/switch_controller", SwitchController)
    assert load(GANTRY).ok, "could not load the gantry controller"
    assert switch([GANTRY], [], 2, False, 5.0).ok, "could not start the gantry controller"
    rospy.loginfo("gantry velocity controller is running")

    rows, measured = [], {}
    for axis in axes:
        index = AXES.index(axis)
        measured[axis] = []
        for frequency in FREQUENCIES:
            omega = 2.0*np.pi*frequency
            amplitude = min(TARGET_ACCELERATION/omega**2, AMPLITUDE_CAP)
            first = len(published)
            log = out/("drive-%s-%gHz.log" % (axis, frequency))
            with log.open("w") as stream:
                subprocess.run(["rosrun", "sim_bringup", "gantry_disturbance.py",
                                "_axis:=%s" % axis,
                                "_amplitude:=%.6f" % amplitude,
                                "_frequency:=%g" % frequency,
                                "_duration:=%g" % DURATION, "_ramp:=%g" % RAMP,
                                "_rate:=%g" % RATE,
                                # Correction off, so published == commanded and
                                # what is measured is the plant alone.
                                "_base_response_frequency:=0"],
                               stdout=stream, stderr=subprocess.STDOUT,
                               check=True, timeout=180)
            rospy.sleep(0.5)
            assert len(published) - first > 100*DURATION*0.8, len(published) - first
            begin = published[first][0] + SETTLE

            t_cmd, v_cmd = window(published[first:], begin, FIT, 1 + index)
            commanded = phasor(t_cmd, v_cmd, frequency)
            t_base, v_base = window(moved, begin, FIT, 1 + index)
            base_acceleration = 1j*omega*phasor(t_base, v_base, frequency)
            assert abs(base_acceleration) > 0.3*abs(commanded), (
                "%s %.0f Hz: the base barely moved - commanded %.4f, base %.4f"
                % (axis, frequency, abs(commanded), abs(base_acceleration)))
            plant = base_acceleration/commanded
            gain, phase = abs(plant), math.degrees(np.angle(plant))
            measured[axis].append((frequency, gain, phase))
            rows.append(dict(axis=axis, frequency_hz=frequency,
                             amplitude_mm=round(1000*amplitude, 4),
                             commanded_m_s2=round(abs(commanded), 6),
                             base_m_s2=round(abs(base_acceleration), 6),
                             plant_gain=round(gain, 6),
                             plant_phase_deg=round(phase, 4),
                             samples=len(t_cmd)))
            rospy.loginfo("%s %.0f Hz: commanded %.4f, base %.4f, plant %.4f at %+.2f deg",
                          axis, frequency, abs(commanded), abs(base_acceleration),
                          gain, phase)
    return rows, measured


def read_measured(path):
    rows = list(csv.DictReader(open(path)))
    measured = {}
    for row in rows:
        measured.setdefault(row["axis"], []).append(
            (float(row["frequency_hz"]), float(row["plant_gain"]),
             float(row["plant_phase_deg"])))
    return rows, measured


def report(summary):
    print()
    print("Equivalent in-band model per axis: the damping chosen from %s," % (DAMPING_GRID,))
    print("the natural frequency fitted to the measured magnitude at that damping. Neither")
    print("is the physical resonance - what is pinned is the response over the band. See")
    print("this script's docstring.")
    print()
    print("Two scores. GAIN is the worst relative error of a candidate's predicted gain")
    print("against the measured one over 1-8 Hz. SPREAD is how much the per-tone phase")
    print("residual varies when read as a clock offset: the offset itself is unknown but")
    print("the same at every tone, so a small spread means the right lag shape.")
    print()
    print("                             gain error                 phase spread (ms)")
    print("axis  gain@8Hz   model        fitted archived  none     fitted archived  none  pick")
    for row in summary:
        print("%-4s  %8.4f   %5.2f Hz %.3f%s %6.2f%% %7.2f%% %6.2f%%   %6.2f %7.2f %6.2f  %s"
              % (row["axis"], row["measured_gain_at_8hz"], row["fitted_frequency_hz"],
                 row["fitted_damping"], "*" if row["at_bound"] else " ",
                 row["error_fitted_pct"], row["error_archived_pct"],
                 row["error_no_correction_pct"],
                 row["spread_fitted_ms"], row["spread_archived_ms"],
                 row["spread_none_ms"], row["recommended"]))
    if any(row["at_bound"] for row in summary):
        print()
        print("* the fit ran into the %.0f Hz cap, so that axis' gain is flat enough that no"
              % (0.25*RATE))
        print("  second-order model inside the cap is distinguishable from identity on gain.")
    print()
    for row in summary:
        print("  %s gain error by damping: %s"
              % (row["axis"], row["damping_grid_gain_errors_pct"]))
    print()
    print("BASE_RESPONSE_PER_AXIS = (")
    for axis in AXES:
        row = next((r for r in summary if r["axis"] == axis), None)
        if row is None:
            print("    (%.2f, %.2f),   # %s not measured in this run" % (ARCHIVED + (axis,)))
        elif row["recommended"] == "none":
            print("    (0.0, 0.0),      # %s, flat to %.2f %%: no correction"
                  % (axis, row["error_no_correction_pct"]))
        elif row["recommended"] == "archived":
            print("    (%.2f, %.2f),   # %s, the archived model, within %.2f %%"
                  % (ARCHIVED + (axis, row["error_archived_pct"])))
        else:
            print("    (%.2f, %.3f),  # %s, refitted, within %.2f %%"
                  % (row["fitted_frequency_hz"], row["fitted_damping"], axis,
                     row["error_fitted_pct"]))
    print(")")
    print("ALL DONE")


def main():
    arguments = sys.argv[1:]
    if arguments and arguments[0] == "--from-csv":
        source, out = Path(arguments[1]), Path(arguments[2])
        out.mkdir(parents=True, exist_ok=True)
        gantry = load_module("sim_bringup", "gantry_disturbance.py")
        rows, measured = read_measured(source)
    else:
        out = Path(arguments[0])
        out.mkdir(parents=True, exist_ok=True)
        axes = tuple(arguments[1:]) or AXES
        assert all(axis in AXES for axis in axes), axes
        gantry = load_module("sim_bringup", "gantry_disturbance.py")
        rows, measured = measure(out, axes)
        with (out/"base-response-measured.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    summary = summarise(gantry, measured)
    with (out/"base-response-fit.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    report(summary)


if __name__ == "__main__":
    main()
