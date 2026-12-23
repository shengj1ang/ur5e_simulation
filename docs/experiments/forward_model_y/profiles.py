#!/usr/bin/env python3
"""The Y-axis excitation catalogue for the gantry forward-model experiment.

One entry per *complete run*. A run is the unit everything else is built on:
collection drives one run at a time from rest, the train/validation/test split
is made over whole runs, and every paired comparison pairs runs rather than
windows, so overlapping history windows are never counted as independent
repeats.

Every waveform here is a *velocity* command for `y_joint`, in m/s, published on
`/gantry_velocity_controller/command`. The other three axes stay at zero. The
peak command never exceeds `PEAK_VELOCITY` (0.30 m/s, the figure
docs/FORWARD_MODEL.zh-CN.md asks to make reproducible) and the implied peak
command acceleration is capped at `PEAK_ACCELERATION`, which keeps the higher
tones inside the band the existing second-order velocity-loop fit was
identified over (0.04 to 2.65 m/s^2) without shrinking the low tones for no
reason.

Both ends of every run are at zero velocity, so a run can be driven from rest
and left at rest.

Splits, and what each holdout is supposed to answer:

  train       the bulk of every family that is not held out.
  val         separate complete runs of trained families, for choosing the
              history window, the model size and the checkpoint.
  test        six kinds of holdout, scored separately:
                repeat      a condition that *is* in training, driven again.
                            Not a generalisation test: this is how much the
                            score moves between two runs of the same thing,
                            which is the yardstick for calling any other
                            difference real.
                new_seed    same family, same amplitude, unseen random phase
                frequency   2.5 Hz, which no training run contains
                amplitude   0.25 m/s peak, which no training run contains
                waveform    the whole `chirp` family
                rhythm      `segmented`, where the frequency changes mid-run

Frequency, amplitude, seed, family and run id are kept in the manifest for
traceability. They are not model inputs: feeding them in would hand the model
the trajectory's identity instead of making it read the motion.
"""

import numpy as np

# Hz, the rate the velocity command is published at. The analysis grid is
# dataset.RATE and is a separate decision; both are 50 Hz, which is the rate the
# real rig's state comes back at. One consequence worth knowing: an 8 Hz tone
# published at 50 Hz is a visibly stepped sine, 6.25 samples to a period, so
# the highest tones excite the plant with a coarser staircase than they did at
# 200 Hz. The caps below are continuous-time figures and do not see that.
RATE = 50.0
PEAK_VELOCITY = 0.30         # m/s, never exceeded by any command
PEAK_ACCELERATION = 4.0      # m/s^2, cap on the implied command acceleration
# Pulses are deliberately the one wideband, out-of-band family, so they get a
# looser cap than the tones the second-order fit was identified over.
PULSE_ACCELERATION = 8.0
TONES = (0.5, 1.0, 1.5, 2.0, 3.0, 3.5, 4.0, 5.0, 6.0, 8.0)
# Travel to leave unused at either end of y_joint's +-5 m, so a mis-recentred
# run is stopped by the collector rather than by the joint limit.
TRAVEL_GUARD = 3.5


def smoothstep(u):
    """Quintic 0 -> 1 with zero first and second derivatives at both ends."""
    u = np.clip(u, 0.0, 1.0)
    return u**3 * (10.0 - 15.0 * u + 6.0 * u * u)


def envelope(t, duration, ramp):
    """Quintic in over `ramp`, flat, quintic out over the last `ramp`."""
    return smoothstep(np.minimum(t, duration - t) / ramp)


def tone_velocity(frequency, requested):
    """The peak velocity a single tone may use, after both caps."""
    return float(min(requested, PEAK_VELOCITY,
                     PEAK_ACCELERATION / (2.0 * np.pi * frequency)))


# --------------------------------------------------------------------------
# waveforms: each takes the time vector and the run's parameters, and returns
# the commanded y velocity in m/s
# --------------------------------------------------------------------------

def w_still(t, **_):
    return np.zeros_like(t)


def w_step_hold(t, duration, peak, ramp=0.8, **_):
    """Smooth start, constant velocity, smooth stop. The 0.30 m/s cruise case."""
    return peak * envelope(t, duration, ramp)


def w_single(t, duration, frequency, peak, ramp=1.0, **_):
    return (tone_velocity(frequency, peak) * envelope(t, duration, ramp)
            * np.sin(2.0 * np.pi * frequency * t))


def w_reversal(t, duration, half_period, peak, ramp=1.0, **_):
    """Back and forth: a clipped sine, so each reversal has a defined slew.

    The clip corners leave a step in command acceleration at the start and end
    of every plateau. That is deliberate - it is the reversal event the error
    tables are asked to resolve - and the command itself stays continuous. The
    steepness of the crossing is set by how hard the sine is clipped, so the
    clip is reduced where 3x would exceed the acceleration cap.
    """
    clip = min(3.0, PEAK_ACCELERATION * half_period / (peak * np.pi))
    shape = np.clip(clip * np.sin(np.pi * t / half_period), -1.0, 1.0)
    return peak * envelope(t, duration, ramp) * shape


def w_multisine(t, duration, peak, seed, tones=TONES, ramp=1.0, **_):
    """Random-phase multisine, scaled so the peak command is exactly `peak`."""
    phases = np.random.RandomState(seed).uniform(0.0, 2.0 * np.pi, len(tones))
    # 1/f weighting keeps the command acceleration of the high tones in check.
    weights = np.array([1.0 / f for f in tones])
    signal = sum(weight * np.sin(2.0 * np.pi * f * t + phase)
                 for f, phase, weight in zip(tones, phases, weights))
    signal = signal / np.max(np.abs(signal))
    return peak * envelope(t, duration, ramp) * signal


def w_chirp(t, duration, first, last, peak, ramp=1.0, **_):
    """Logarithmic sweep, at the largest velocity each frequency is allowed.

    Capping the whole sweep at the top frequency's allowance would drag the low
    end down to a few centimetres per second and make every requested peak
    identical, so the cap follows the instantaneous frequency instead. The
    amplitude is then a slow function of time, and `peak` still sets how much
    of the allowance a run uses.
    """
    ratio = last / first
    frequency = first * ratio**(t / duration)
    phase = 2.0 * np.pi * first * duration / np.log(ratio) * (ratio**(t / duration) - 1.0)
    amplitude = np.minimum(peak, PEAK_ACCELERATION / (2.0 * np.pi * frequency))
    return amplitude * envelope(t, duration, ramp) * np.sin(phase)


def w_segmented(t, segments, peak, ramp=0.5, **_):
    """Several single tones end to end, each a whole number of cycles.

    Every segment therefore starts and ends at zero velocity, so the command
    is continuous across a frequency change while the *rhythm* changes
    abruptly. This is the run the history-only models are asked to catch up on.
    """
    out = np.zeros_like(t)
    begin = 0.0
    for frequency, requested_length in segments:
        cycles = max(1, int(round(requested_length * frequency)))
        length = cycles / frequency
        inside = (t >= begin) & (t < begin + length)
        local = t[inside] - begin
        amplitude = tone_velocity(frequency, peak)
        out[inside] = (amplitude * envelope(local, length, min(ramp, length / 3.0))
                       * np.sin(2.0 * np.pi * frequency * local))
        begin += length
    return out


def pulse_velocity(width, requested):
    """A bump of this width may only be this tall, by the pulse accel cap.

    A quintic bump of height v and half-width w/2 has peak slope 1.875*v/(w/2).
    """
    return float(min(requested, PEAK_VELOCITY, PULSE_ACCELERATION * width / 3.75))


def w_pulse(t, duration, width, peak, gap=1.2, **_):
    """Alternating short velocity bumps separated by rest."""
    out = np.zeros_like(t)
    height = pulse_velocity(width, peak)
    sign, begin = 1.0, 0.5
    while begin + width <= duration - 0.3:
        inside = (t >= begin) & (t < begin + width)
        local = (t[inside] - begin) / width
        out[inside] = sign * height * smoothstep(np.minimum(local, 1.0 - local) * 2.0)
        sign = -sign
        begin += width + gap
    return out


WAVEFORMS = dict(still=w_still, step_hold=w_step_hold, single=w_single,
                 reversal=w_reversal, multisine=w_multisine, chirp=w_chirp,
                 segmented=w_segmented, pulse=w_pulse)


def segmented_duration(segments):
    """A segmented run is as long as its whole-cycle segments make it."""
    return sum(max(1, int(round(length * f))) / f for f, length in segments)


# --------------------------------------------------------------------------
# the catalogue
# --------------------------------------------------------------------------

def catalogue():
    """Every run, in the order collection drives them."""
    runs = []

    def add(family, split, holdout="", duration=None, **params):
        if family == "segmented":
            duration = segmented_duration(params["segments"])
        runs.append(dict(family=family, split=split, holdout=holdout,
                         duration=float(duration), **params))

    # Rest: the noise floor of the measurement, and the trivial case every
    # model has to get right.
    add("still", "train", duration=6.0)
    add("still", "val", duration=6.0)

    # Smooth start, cruise, smooth stop. Both signs, so the net travel over the
    # session roughly cancels on top of the recentring between runs.
    for peak in (0.05, 0.10, 0.15, 0.20, 0.30):
        for sign in (+1.0, -1.0):
            split = "val" if peak == 0.10 and sign < 0 else "train"
            add("step_hold", split, duration=8.0, peak=sign * peak)
    # The amplitude holdout: 0.25 m/s appears nowhere in training.
    for sign in (+1.0, -1.0):
        add("step_hold", "test", "amplitude", duration=8.0, peak=sign * 0.25)

    # Single tones at two amplitude levels, so frequency and amplitude are not
    # confounded. The levels are a third of what the caps allow at that
    # frequency and all of it: a fixed pair of absolute velocities would
    # collapse to one run above 2.6 Hz, where the acceleration cap binds
    # first. 3.5 Hz validates; 2.5 Hz is held out.
    for frequency in TONES:
        allowance = tone_velocity(frequency, PEAK_VELOCITY)
        for fraction in (1.0 / 3.0, 1.0):
            split = "val" if frequency == 3.5 else "train"
            add("single", split, duration=8.0, frequency=frequency,
                peak=round(fraction * allowance, 4))
    for fraction in (1.0 / 3.0, 1.0):
        allowance = tone_velocity(2.5, PEAK_VELOCITY)
        add("single", "test", "frequency", duration=8.0, frequency=2.5,
            peak=round(fraction * allowance, 4))
    add("single", "test", "amplitude", duration=8.0, frequency=1.0, peak=0.25)

    # Reversals.
    for half_period in (0.5, 1.0, 2.0):
        for peak in (0.15, 0.30):
            split = "val" if half_period == 1.0 and peak == 0.15 else "train"
            add("reversal", split, duration=10.0, half_period=half_period, peak=peak)

    # Random-phase multisine. Seeds 1-4 train, 5 validates, 6-7 are the
    # same-distribution new-seed holdout.
    for seed in range(1, 8):
        split = {5: "val", 6: "test", 7: "test"}.get(seed, "train")
        holdout = "new_seed" if split == "test" else ""
        add("multisine", split, holdout, duration=12.0,
            peak=0.30 if seed % 2 else 0.15, seed=seed)

    # The whole sweep family is held out, in both directions and at two
    # amplitudes: no training run sweeps.
    for first, last in ((0.5, 8.0), (8.0, 0.5)):
        for peak in (0.10, 0.30):
            add("chirp", "test", "waveform", duration=14.0,
                first=first, last=last, peak=peak)

    # Mid-run rhythm changes. One in training so the family is not alien, the
    # step up and the step down held out.
    add("segmented", "train", duration=None, peak=0.25,
        segments=((1.0, 4.0), (2.0, 4.0), (1.0, 4.0)))
    add("segmented", "test", "rhythm", duration=None, peak=0.25,
        segments=((1.0, 5.0), (4.0, 5.0), (1.0, 5.0)))
    add("segmented", "test", "rhythm", duration=None, peak=0.25,
        segments=((6.0, 5.0), (0.5, 5.0), (6.0, 5.0)))

    # Short pulses: wideband, and the only family with long rests inside a run.
    for width in (0.15, 0.30, 0.60):
        for peak in (0.15, 0.30):
            split = "val" if width == 0.30 and peak == 0.30 else "train"
            add("pulse", split, duration=10.0, width=width, peak=peak)

    # Repeats of conditions that are in training, driven again at the end of
    # the session. These say how much a score moves between two runs of the
    # same thing, which is what decides whether any other difference matters.
    add("still", "test", "repeat", duration=6.0)
    add("single", "test", "repeat", duration=8.0, frequency=1.0,
        peak=round(tone_velocity(1.0, PEAK_VELOCITY), 4))
    add("single", "test", "repeat", duration=8.0, frequency=5.0,
        peak=round(tone_velocity(5.0, PEAK_VELOCITY), 4))
    add("reversal", "test", "repeat", duration=10.0, half_period=2.0, peak=0.30)
    add("step_hold", "test", "repeat", duration=8.0, peak=0.30)

    for index, run in enumerate(runs):
        run["run"] = "%03d_%s_%s" % (index, run["family"], run["split"])
    return runs


def command(run, rate=RATE):
    """(t, v) for one run: the time grid and the commanded y velocity."""
    t = np.arange(0.0, run["duration"] + 0.5 / rate, 1.0 / rate)
    parameters = {k: v for k, v in run.items()
                  if k not in ("family", "split", "holdout", "run", "pose")}
    return t, WAVEFORMS[run["family"]](t, **parameters)


# --------------------------------------------------------------------------
# The arm-pose catalogue.
#
# Everything above holds the arm at one pose and asks what the base does, so
# the arm's configuration is a constant folded into every fit. This catalogue
# drives the same Y axis at several arm poses, which is what makes the
# configuration something a model can be *given* rather than something it has
# no way to know.
#
# The poses are the manipulator group states already in sim.srdf, so the
# collector keeps reading its pose targets from the robot description rather
# than carrying a second definition of the same thing. Reach below is the
# horizontal distance from the arm base to the flange at that pose, from the
# UR5e DH parameters: an ordering of the poses, not a calibration. What the
# models are fed is measured and written per pose into arm_poses.csv.
#
# Which pose to hold out is the whole design. `1st_reco_start` has the same
# reach as `2nd_reco_start` (both shoulder lift -1, elbow 1) and the same
# shoulder pan as `init` and `home1` (zero), so each of its coordinates is
# inside the training set and only the combination is new. That is the pose
# equivalent of the 2.5 Hz frequency holdout. Holding out the one side-facing
# pose instead would ask for a direction that never appeared at all, which is
# the `waveform` kind of question and would not separate "cannot interpolate
# between poses" from "never saw a side-facing arm".
POSES = (
    ("back",           "train"),    # 0.31 m, most folded
    ("init",           "train"),    # 0.51 m, the pose the single-pose dataset used
    ("2nd_reco_start", "train"),    # 0.73 m, side facing: shoulder pan 1.57
    ("home1",          "train"),    # 0.85 m, horizontal full reach
    ("1st_reco_start", "test"),     # 0.73 m, forward at the same reach
)
MAIN_POSE = "init"

# The conditions driven at every pose, selected from the catalogue above by
# family and a few parameters. They are a strict subset of what the main pose
# already drives, which is what keeps the comparison across poses honest: the
# same command, the same guard, the same recentring, only the arm differs.
#
# Nothing held out at the main pose may appear here. Driving a chirp at
# another pose would put the `waveform` family into training and quietly
# destroy that holdout; the same goes for 2.5 Hz, 0.25 m/s and `segmented`.
# The selector enforces this by only ever matching train and val entries, and
# the self-check at the bottom of this file fails if that ever stops holding.
POSE_SUBSET = (
    ("still", {}),
    ("step_hold", dict(peak=+0.05)),
    ("step_hold", dict(peak=+0.15)),
    ("step_hold", dict(peak=+0.30)),
    ("step_hold", dict(peak=-0.10)),
    ("single", dict(frequency=0.5)),
    ("single", dict(frequency=1.0)),
    ("single", dict(frequency=3.0)),
    ("single", dict(frequency=3.5)),
    ("single", dict(frequency=5.0)),
    ("single", dict(frequency=8.0)),
    ("reversal", dict(half_period=0.5, peak=0.30)),
    ("reversal", dict(half_period=1.0, peak=0.15)),
    ("reversal", dict(half_period=2.0, peak=0.30)),
    ("multisine", dict(seed=1)),
    ("multisine", dict(seed=2)),
    ("multisine", dict(seed=5)),
    ("pulse", dict(width=0.15, peak=0.30)),
    ("pulse", dict(width=0.30, peak=0.30)),
    ("pulse", dict(width=0.60, peak=0.15)),
)


def pose_subset(base=None):
    """The POSE_SUBSET entries resolved against the main catalogue.

    Where a family and parameter set matches more than one entry - the tones
    are driven at two amplitudes - the largest peak is taken, so that one line
    of POSE_SUBSET is one run.
    """
    base = catalogue() if base is None else base
    chosen = []
    for family, wanted in POSE_SUBSET:
        matches = [run for run in base
                   if run["family"] == family
                   and run["split"] in ("train", "val")
                   and all(key in run and run[key] == value
                           for key, value in wanted.items())]
        assert matches, "no train or val run matches %s %s" % (family, wanted)
        chosen.append(max(matches, key=lambda run: abs(run.get("peak", 0.0))))
    return chosen


def pose_catalogue():
    """Every run of the multi-pose collection, grouped by pose.

    The main pose drives the whole catalogue, so its runs are comparable with
    the single-pose results run for run. Every other training pose drives the
    subset, keeping each condition's own train or val role, so that validation
    covers poses too and the history window is not chosen on one pose alone.

    The held-out pose drives only the conditions that *train* at the main pose.
    Its runs are the only ones labelled `pose`, and because every one of their
    commands is in the training set at another pose, the pose is the only thing
    about them that is new.
    """
    base = catalogue()
    subset = pose_subset(base)
    runs = []
    for pose, role in POSES:
        if pose == MAIN_POSE:
            entries = base
        elif role == "test":
            entries = [run for run in subset if run["split"] == "train"]
        else:
            entries = subset
        for index, entry in enumerate(entries):
            run = dict(entry)
            run["pose"] = pose
            if role == "test":
                run["split"] = "test"
                run["holdout"] = "pose"
            run["run"] = "%s_%03d_%s_%s" % (pose, index, run["family"], run["split"])
            runs.append(run)
    return runs


def augmentation_catalogue():
    """Two additions to the original training split, each with 12 new runs."""
    spectra_by_batch = (
        ((0.5, 1.0, 1.5, 2.0, 3.0), (0.75, 1.75, 3.5, 5.5, 7.5),
         (3.0, 4.0, 5.0, 6.0, 8.0), (0.5, 1.25, 3.0, 4.5, 6.0, 8.0)),
        ((0.625, 1.125, 1.875, 2.25, 3.25), (1.0, 2.0, 3.75, 5.25, 7.0),
         (3.5, 4.25, 5.75, 7.25, 8.0), (0.75, 1.5, 3.25, 4.75, 6.0, 7.75)),
    )
    pulses_by_batch = (
        ((0.18, 0.07, 0.9), (0.18, 0.22, 1.25), (0.42, 0.12, 1.1), (0.42, 0.26, 1.35)),
        ((0.24, 0.09, 1.0), (0.24, 0.24, 1.35), (0.54, 0.14, 0.95), (0.54, 0.28, 1.45)),
    )
    runs = []
    for batch, (spectra, pulses) in enumerate(zip(spectra_by_batch, pulses_by_batch), start=1):
        for index, tones in enumerate(spectra):
            for level, peak in enumerate((0.085, 0.18)):
                run = dict(run=f"aug{batch}_multisine_{index + 1}_{level + 1}",
                           family="multisine", split="train", holdout="", duration=12.0,
                           tones=tones, seed=100*batch + 2*index + level + 1, peak=peak)
                t, v = command(run)
                max_accel = float(np.max(np.abs(np.diff(v) / np.diff(t))))
                run["peak"] *= min(1.0, 0.99 * PEAK_ACCELERATION / max_accel)
                runs.append(run)
        for index, (width, peak, gap) in enumerate(pulses, start=1):
            runs.append(dict(run=f"aug{batch}_pulse_{index}", family="pulse", split="train",
                             holdout="", duration=10.0, width=width, peak=peak, gap=gap))
    return runs


def add_seed_study_multisine(runs, split, spectra, first_seed, peaks):
    for spectrum in spectra:
        for requested in peaks:
            index = len(runs) + 1
            run = dict(run=f"seedstudy_{index:02d}_multisine_{split}", family="multisine",
                       split=split, holdout="fresh_spectrum" if split == "test" else "",
                       duration=10.0, tones=spectrum, seed=first_seed, peak=requested)
            t, v = command(run)
            acceleration = np.max(np.abs(np.diff(v) / np.diff(t)))
            run["peak"] *= min(1.0, 0.99 * PEAK_ACCELERATION / acceleration)
            runs.append(run)
            first_seed += 1


def seed_study_catalogue():
    """New training runs, validation profiles and independent test profiles."""
    runs = []
    add_seed_study_multisine(runs, "train", (
        (0.50, 0.75, 1.25, 1.75, 2.25), (0.75, 1.50, 2.25, 3.00, 3.75),
        (1.25, 2.75, 4.25, 5.75, 7.25), (3.25, 4.50, 5.25, 6.50, 7.75),
        (0.50, 2.25, 3.75, 5.50, 8.00), (1.00, 1.75, 3.25, 4.75, 7.00),
        (0.625, 1.875, 3.125, 5.625, 7.875), (0.875, 2.125, 3.375, 5.125, 6.875),
    ), 4101, (0.09, 0.18, 0.27))
    add_seed_study_multisine(runs, "val", (
        (0.70, 1.40, 2.80, 4.20, 5.60), (1.10, 2.20, 3.30, 5.40, 7.70),
    ), 5101, (0.13, 0.23))
    add_seed_study_multisine(runs, "test", (
        (0.60, 1.20, 1.80, 2.65, 3.40), (0.90, 2.35, 3.65, 5.65, 7.35),
        (3.15, 4.45, 5.50, 6.70, 7.85),
    ), 6101, (0.15, 0.26))

    singles = {
        "train": ((0.65, .17), (0.90, .26), (1.35, .21), (2.20, .27),
                  (3.20, .24), (4.30, .20), (5.75, .18), (7.60, .18)),
        "val": ((1.60, .21), (5.15, .24)),
        "test": ((1.85, .21), (4.85, .24), (7.05, .24)),
    }
    pulses = {
        "train": ((.14, .10, .65), (.20, .24, 1.40), (.26, .14, .75), (.34, .25, 1.05),
                  (.39, .18, .82), (.47, .29, 1.11), (.58, .23, .93), (.63, .29, 1.32)),
        "val": ((.27, .21, .86), (.52, .25, .93)),
        "test": ((.17, .23, .83), (.36, .24, 1.00), (.61, .25, 1.15)),
    }
    for split in ("train", "val", "test"):
        for frequency, peak in singles[split]:
            runs.append(dict(run=f"seedstudy_{len(runs)+1:02d}_single_{split}", family="single",
                             split=split, holdout="fresh_frequency" if split == "test" else "",
                             duration=8.0, frequency=frequency, peak=tone_velocity(frequency, peak)))
        for width, peak, gap in pulses[split]:
            runs.append(dict(run=f"seedstudy_{len(runs)+1:02d}_pulse_{split}", family="pulse",
                             split=split, holdout="fresh_pulse" if split == "test" else "",
                             duration=8.0, width=width, peak=peak, gap=gap))
    # Interleave splits and profiles so they do not inherit different session phases.
    order = np.random.default_rng(421).permutation(len(runs))
    return [runs[index] for index in order]


# --------------------------------------------------------------------------
# The narrow-band catalogue. 2 to 5 Hz, and nothing else.
#
# The broadband catalogue above spends most of its runs where the closed-loop
# comparison cannot use them. Below about 1 Hz the arm's position feedback
# absorbs the disturbance on its own, so the inertial feedforward has almost
# nothing left to contribute; above about 5 Hz the joint servos are past their
# own corner (2.2 to 3.6 Hz) and into their resonance (4.5 to 7 Hz), so a
# correct feedforward torque does not reach the tool either. A residual fitted
# over 0.5 to 8 Hz therefore spends most of its capacity on frequencies that
# cannot show up in the tool error. This catalogue keeps only the band the
# closed-loop comparison is driven in, so the fit and the test agree on where
# the signal is.
#
# The amplitudes are chosen as peak command accelerations rather than peak
# velocities: in this band the 4 m/s^2 cap binds at 0.24 m/s, so three
# requested velocities would otherwise collapse onto one capped command.
BAND_LIMITS = (2.0, 5.0)


def add_band_multisine(runs, split, spectra, first_seed, peaks, prefix="band"):
    """Multisine runs inside BAND_LIMITS, one per spectrum and requested peak."""
    for spectrum in spectra:
        if not all(BAND_LIMITS[0] <= tone <= BAND_LIMITS[1] for tone in spectrum):
            raise ValueError("spectrum leaves the band: %s" % (spectrum,))
        for requested in peaks:
            index = len(runs) + 1
            run = dict(run=f"{prefix}_{index:02d}_multisine_{split}", family="multisine",
                       split=split, holdout="fresh_spectrum" if split == "test" else "",
                       duration=10.0, tones=spectrum, seed=first_seed, peak=requested)
            t, v = command(run)
            acceleration = np.max(np.abs(np.diff(v) / np.diff(t)))
            run["peak"] *= min(1.0, 0.99 * PEAK_ACCELERATION / acceleration)
            runs.append(run)
            first_seed += 1


# The two spectra the closed-loop comparison is driven with. They are the test
# split here, so the residual never sees them during the fit; the closed loop
# draws its own phases from its own seeds on top of that.
BAND_CLOSED_LOOP_SPECTRA = ((2.25, 2.85, 3.25, 4.05, 4.70),
                            (2.55, 3.10, 3.90, 4.45, 4.95))


def band_study_catalogue():
    """Training, validation and test runs confined to the 2 to 5 Hz band."""
    runs = []
    add_band_multisine(runs, "train", (
        (2.00, 2.40, 2.90, 3.50, 4.20), (2.20, 2.70, 3.30, 4.00, 4.80),
        (2.10, 2.60, 3.60, 4.30, 4.90), (2.50, 3.00, 3.50, 4.00, 4.50),
        (2.00, 2.80, 3.70, 4.40, 5.00), (2.35, 3.05, 3.75, 4.25, 4.95),
        (2.05, 2.45, 3.15, 3.85, 4.65), (2.30, 2.90, 3.40, 4.10, 4.60),
    ), 7101, (0.08, 0.14, 0.20))
    add_band_multisine(runs, "val", (
        (2.15, 2.75, 3.45, 4.15, 4.85), (2.45, 2.95, 3.55, 4.35, 4.75),
    ), 7301, (0.11, 0.17))
    add_band_multisine(runs, "test", BAND_CLOSED_LOOP_SPECTRA, 7501, (0.12, 0.20))
    singles = {"train": (2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0),
               "val": (2.8, 4.2), "test": (3.25, 3.90)}
    for split in ("train", "val", "test"):
        for frequency in singles[split]:
            runs.append(dict(run=f"band_{len(runs) + 1:02d}_single_{split}", family="single",
                             split=split, holdout="fresh_frequency" if split == "test" else "",
                             duration=8.0, frequency=frequency,
                             peak=tone_velocity(frequency, PEAK_VELOCITY)))
    # Interleave splits and families so they do not inherit different session phases.
    order = np.random.default_rng(761).permutation(len(runs))
    return [runs[index] for index in order]


# --------------------------------------------------------------------------
# The fixed-signature catalogue. A named machine, not a random draw.
#
# Everything above draws its phases, and in places its tone set, from a
# per-run seed. A real base disturbance does not work that way. Machine
# vibration sits at frequencies that are set by the plant - a drive shaft rate
# and its harmonics, a pump, a press in the next bay - and those frequencies
# do not move between one run and the next. Redrawing them makes the
# difficulty of a run an emergent property of the draw instead of something
# the experiment chose, and it is why the amplitude cap below binds unevenly
# across the band catalogue's spectra: at the catalogue peak of 0.20 m/s the
# 4 m/s^2 command-acceleration limit clips each spectrum by a different
# amount, so the cases being compared are not even driven at the same
# amplitude.
#
# Here the tone sets and the phases are constants. Difficulty is one explicit
# knob, the requested peak velocity, and it is the only thing that changes
# between amplitude levels.
#
# What this profile is optimised for
# ----------------------------------
# Not cleanliness. Cleanliness is a constraint; the objective is the *linear
# ceiling*, the share of tool error any linear time-invariant feedforward
# could remove at all. That ceiling was measured on four grids already in the
# archive, with no new simulation, by splitting the feedback-only error of a
# repeated case into the part the command determines (the coherent average
# over repeats, which bounds any feedforward, nonlinear included) and the
# scatter about it (which bounds nothing away). Of the determined part, the
# share sitting in the bins the disturbance occupies bounds any LTI law:
#
#     grid        drive            peak   RMS      locked   linear
#     ff_band     0.58 to 7.63 Hz  0.20   15.190   76.8 %   51.0 %
#     ff_easy     2 to 5 Hz        0.20   11.605   57.8 %   33.3 %
#     ff_window   2 to 5 Hz        0.20   11.335   66.9 %   37.1 %
#     ff_soft     2 to 5 Hz        0.10    9.082   38.4 %   13.5 %
#
# The measured feedforward took 35, 35 and 46 per cent of what was available
# in the three distinct conditions, so the law works at a roughly constant
# efficiency and what collapsed on the narrow grids was the ceiling, not the
# law: in ff_soft the best possible linear law could have removed 7.0 per cent
# of RMS and the real one removed 3.2. A profile with a low ceiling cannot
# show a win however reproducible it is, which is why the band here spans
# about 1 to 7 Hz rather than the 1 to 5 Hz this catalogue started at.
#
# Where the tones may sit:
#
#   above ~1 Hz   below that the arm's own position feedback absorbs the base
#                 motion unaided, so a feedforward has nothing to add.
#   below ~7 Hz   the top of the widened band. This is a deliberate change of
#                 mind, and it costs something: the joint servos corner at
#                 2.2 to 3.6 Hz and resonate at 4.5 to 7 Hz, so a correct
#                 compensating torque does not reach the tool much above 5 Hz,
#                 and the lines each signature puts above that (5.6 and
#                 7.0 Hz on `drive`, 6.0 Hz on `hall`) are not expected to be
#                 compensable. They are there because the widest grid measured
#                 the highest ceiling by a wide margin, and because a tone the
#                 arm cannot follow still raises the locked share. Whether
#                 they earn their place is a per-tone question, which is what
#                 the single-tone family in this catalogue is for.
#   not 1.8 to 2.1 Hz, unless the mode line is switched on
#                 the plant holds a lightly damped ~1.94 Hz mode, carried by
#                 shoulder_pan_joint, which latches into a sustained
#                 oscillation. See the flag below: this is no longer a
#                 constant but the default state of one.
#
# Outside the excluded band the exclusion is applied to every pairwise sum and
# difference of the tones as well, not only to the tones themselves, so a
# quadratic nonlinearity anywhere in the carriage or the servo cannot fold
# energy onto the mode. That constraint is what makes the feasible tone sets
# scarce: of the 53 grid points in 1 to 7 Hz that clear the mode, only 648
# five-tone subsets satisfy it together with band coverage and inharmonicity,
# and only a handful of those also keep the acceleration cap out of reach.
#
# The excluded band alone is narrower than the mode is wide, which is why
# every tone here is additionally kept at least MACHINE_TONE_MARGIN clear of
# the mode's centre. The mode is the shoulder_pan servo's own natural
# frequency: with the six-DOF override p = 600 against that joint's KDL
# inertia J = 3.98 kg m^2 it sits at sqrt(p/J) = 12.28 rad/s = 1.954 Hz, and
# the shipped d = 18 against a critical 2 J sqrt(p/J) = 97.7 leaves
# zeta = 0.18. A resonance that lightly damped has a half-power width of
# 2 zeta f = 0.70 Hz, so it reaches +-0.35 Hz either side of its centre, well
# past the +-0.15 Hz the excluded band covers. The realised margins are
# 0.55 Hz for `drive` (its 1.4 Hz fundamental) and 0.75 Hz for `hall` (its
# 2.7 Hz tone), both outside that skirt.
#
# Two consequences for anyone changing this. Damping the mode does not move
# it - restoring d only raises zeta, and the frequency stays at 1.954 Hz - so
# what a damping fix buys is permission to narrow the band towards the centre,
# not to ignore it. Changing p does move it, to sqrt(p/J)/2pi, and then the
# band, the margin and the phase tables all have to be recomputed.
#
# Every tone is a whole multiple of 0.1 Hz, so a MACHINE_WINDOW-second run
# holds a whole number of cycles of every tone and each tone lands exactly on
# a bin of the run's own spectrum. That is what makes "no energy in 1.8 to
# 2.1 Hz" an exact statement rather than an approximate one: the only thing
# that puts energy off the tones is the ramp envelope.
import os

MACHINE_BAND = (1.0, 7.0)
MACHINE_WINDOW = 10.0        # s, and the period of every signature here
MACHINE_TONE_GRID = 0.1      # Hz, so every tone is a bin of the run's spectrum

# The mode, the band kept clear of it, and the margin every tone keeps from
# its centre.
MACHINE_MODE_HZ = 1.954
MACHINE_EXCLUDED_BAND = (1.8, 2.1)
MACHINE_TONE_MARGIN = 0.44

# The flag. The exclusion above is a hypothesis about what makes a grid
# readable, not a law, and it cuts both ways. Keeping the mode unexcited
# lowers RMS, which flatters every arm equally; but an unexcited mode still
# rings, self-excited, and its ring is then scatter rather than signal - it
# lands in the part of the error no feedforward can touch and it drags the
# ceiling down with it. The four grids above are consistent with that reading:
# the one grid whose drive spanned the mode (ff_band, 0.58 to 7.63 Hz) is also
# the one with a 51 per cent linear ceiling, and within the narrow grids the
# split between cases is brutal - 92.4 per cent locked where the oscillation
# stayed quiet against 13.6 per cent where it latched.
#
# If that reading is right the exclusion lowers the ceiling on purpose, and
# the way to find out is to drive the *same* signature with and without a line
# on the mode and change nothing else. So the on-mode variant of each
# signature is the clear one plus a single MACHINE_MODE_TONE line - not a
# different tone set, not a retuned amplitude. Because the velocity weighting
# is 1/f, every line carries the same acceleration amplitude, so adding one
# changes the spectrum in exactly one place and rescales the rest by a common
# factor that machine_report prints. The phases are re-optimised for the
# six-line set, which is unavoidable: they are what keeps the acceleration cap
# out of reach, and they are a nuisance parameter either way.
#
# MACHINE_MODE_TONE is 2.0 Hz, the grid point nearest the mode, 0.046 Hz above
# its centre and so well inside the +-0.35 Hz skirt. It is on the 0.1 Hz grid,
# so it stays an exact bin of the window like every other tone.
#
# The flag is read from the environment so a grid can select the variant
# without touching compare_combinations.py's --machine interface:
#
#     UR5E_MACHINE_ON_MODE=1 ./drive_machine.sh ...
#
# Both variants are recorded: each run's name carries the suffix and
# session.json stores the tones and phases that were actually driven, so a
# session cannot be mistaken for the other variant after the fact.
MACHINE_MODE_TONE = 2.0
MACHINE_MODE_TONE_VALUES = {"0": False, "": False, "off": False, "no": False,
                            "false": False, "1": True, "on": True, "yes": True,
                            "true": True}
_requested = os.environ.get("UR5E_MACHINE_ON_MODE", "0").strip().lower()
if _requested not in MACHINE_MODE_TONE_VALUES:
    # Loudly, not silently: a typo in the one variable that decides which
    # experiment is running would otherwise quietly run the other one.
    raise ValueError("UR5E_MACHINE_ON_MODE=%r is not one of %s"
                     % (_requested, sorted(MACHINE_MODE_TONE_VALUES)))
MACHINE_ON_MODE = MACHINE_MODE_TONE_VALUES[_requested]

# The ramp envelope, in seconds at each end of a run. It is the one thing that
# puts command energy anywhere other than exactly on the tones: the taper
# widens each line into a skirt, and the skirts of the tones either side of
# the excluded band reach into it. 1.0 s is kept, for three reasons. It is
# what every multisine family above uses, so a machine run is comparable with
# the archived grids; it is quieter at the mode than the grid in service, the
# band catalogue's first closed-loop spectrum, whose lowest tone is 2.25 Hz,
# putting 2.0e-02 of its energy in 1.8 to 2.1 Hz with its largest line only
# 10.4 dB down; and the phases below were optimised for it.
#
# A longer ramp is a real option if the mode turns out to need it, but it is
# not a free parameter. At 1.5 s and 2.0 s the narrow predecessor of `hall` no
# longer realised the peak it was asked for, because its largest excursion
# moved into the taper. Changing MACHINE_RAMP means re-running
# search_machine_phases and replacing the tables; machine_check fails loudly
# if that is forgotten.
MACHINE_RAMP = 1.0

# The difficulty knob: the requested peak command velocity, in m/s. Nothing
# else distinguishes one amplitude level from another.
#
# MACHINE_PEAK is the nominal setting, chosen to match the peak every closed
# loop grid so far has been driven at, so a machine run is comparable with the
# archived broadband and band grids and with the ceiling table above.
# MACHINE_PEAK_CEILING is how far the knob can be turned up: it is
# PEAK_VELOCITY, the absolute command limit, because every signature below was
# phased so that the 4 m/s^2 command-acceleration cap binds *above* that
# limit and therefore never binds at all.
#
# Widening the band to 7 Hz cost about 15 per cent of that headroom and no
# more: a tone's acceleration amplitude is 2 pi f times its velocity
# amplitude, so the top line moving from 4.8 to 7.0 Hz is the expensive part,
# but with 1/f weighting a fifth line also *adds* velocity amplitude, and the
# two nearly cancel. `drive` bound at 0.4216 m/s over 1.2 to 4.8 Hz and binds
# at 0.3592 m/s over 1.4 to 7.0 Hz; the tightest of the four closed-loop
# variants is `hall` with the mode line out, at 0.3195 m/s. All four stay
# above PEAK_VELOCITY, so 0.30 m/s is still reachable, and 0.20 m/s - the peak
# the archived grids used, and the one comparability with them depends on - is
# realised exactly with well over half the cap unused.
MACHINE_PEAK = 0.20
MACHINE_PEAK_CEILING = PEAK_VELOCITY

# The two signatures the closed-loop comparison is driven with: the two linear
# variants of the paired grid. They are the test split of this catalogue, so a
# residual fitted on the runs below has never seen either one.
#
# They differ in *structure*, not only in numbers, and that is the point of
# having two:
#
#   drive  a pure harmonic stack, a single rotating source at 1.4 Hz with its
#          2nd, 3rd, 4th and 5th harmonics. It is periodic at 1.4 Hz, so a
#          10 s run is fourteen repeats of one 0.714 s pattern and a learnt
#          residual can in principle memorise it.
#   hall   five unrelated plant tones, no pair within 8% of an integer ratio
#          and no two gaps equal, so there is no comb structure to latch onto
#          either. Its composite period is the whole 10 s window, so nothing
#          repeats inside a run and there is nothing to memorise.
#
# If a learnt residual helps on `drive` and not on `hall`, it learnt the
# period rather than the response. The two share no tone, so a difference
# between them cannot be read as a difference at one frequency.
#
# 1.4 Hz is not a free choice. A harmonic stack needs its fundamental above
# 1 Hz and its difference frequencies - which for a stack are the fundamental
# and its own multiples - clear of the mode, and on the 0.1 Hz grid only 1.2,
# 1.3, 1.4 and 1.5 Hz qualify. Of those, 1.4 is the one whose harmonics reach
# the top of the band exactly (1.4, 2.8, 4.2, 5.6, 7.0); 1.5 runs out of
# harmonics at 6.0 with only four lines, and 1.2 and 1.3 stop at 6.0 and 6.5.
# `hall` is a five-tone inharmonic set, disjoint from `drive`, with one line in
# the bottom quarter of the band and one in the top, chosen among those whose
# acceleration cap stays out of reach in *both* flag states. Exactly three
# candidates clear 0.30 m/s in both, and `hall` is the third of them by
# headroom: 1.1 2.7 3.8 4.9 6.0 (0.3436 m/s) was rejected because its three
# equal 1.1 Hz gaps give it a repeating envelope, which is the one thing
# `hall` is supposed not to have, and 1.5 2.5 2.7 4.0 6.5 (0.3216 m/s) because
# its 2.5 and 2.7 Hz lines are 0.2 Hz apart, which wastes a line, leaves a
# 2.5 Hz hole below the top one, and is six times louder at the mode. What
# `hall` gives up for that is 0.5 Hz of reach at the top of the band, which is
# `drive`'s job here anyway.
#
# The phases are not arbitrary and are not drawn. For a fixed tone set the
# peak command acceleration at a given peak command velocity depends only on
# the phases, so the phases were chosen once, offline, by minimising exactly
# that ratio over 40 restarts of a coordinate descent from seed 20261211.
# That is what buys the headroom. search_machine_phases() below is the same
# search, so every row can be regenerated and audited.
#
# Each entry is (name, structure, tones in Hz, phases in rad).
MACHINE_CLOSED_LOOP = (
    ("drive", "harmonic", (1.4, 2.8, 4.2, 5.6, 7.0),
     (4.281758, 1.190661, 4.468198, 4.799640, 3.829962)),
    # peak |a| / peak |v| = 11.137 /s; the 4 m/s^2 cap binds at 0.3592 m/s
    ("hall", "inharmonic", (1.1, 2.7, 3.6, 4.9, 6.0),
     (1.277658, 0.692482, 3.966558, 5.550260, 6.234104)),
    # peak |a| / peak |v| = 12.518 /s; the 4 m/s^2 cap binds at 0.3195 m/s
)

# The same two signatures with a line on the mode. Tone for tone identical to
# the pair above apart from the added MACHINE_MODE_TONE; the phases are the
# same search over the six-line set.
MACHINE_CLOSED_LOOP_ON_MODE = (
    ("drive", "harmonic", (1.4, 2.0, 2.8, 4.2, 5.6, 7.0),
     (4.988339, 2.414112, 5.328693, 5.759054, 1.983039, 5.861485)),
    # peak |a| / peak |v| = 11.438 /s; the 4 m/s^2 cap binds at 0.3497 m/s
    ("hall", "inharmonic", (1.1, 2.0, 2.7, 3.6, 4.9, 6.0),
     (4.895246, 0.088286, 1.433794, 0.728425, 1.897834, 2.286103)),
    # peak |a| / peak |v| = 11.313 /s; the 4 m/s^2 cap binds at 0.3536 m/s
)

# The signatures the residual is fitted and validated on. Same construction,
# same constraints, same phase search; none of them is within two tones of
# either closed-loop signature, which is what makes the closed-loop pair a
# fresh-signature holdout rather than a rerun of the fit.
#
# Two are harmonic stacks, because `drive` is one and a structure the fit has
# never seen is not a fair holdout; of the four stacks the widened band and
# the difference-frequency rule allow, `drive` is one and the 1.5 Hz one is
# too loud at the mode, so both survivors are here. Four carry six lines
# rather than five, which is the only other structural axis the band leaves
# free.
#
# Every entry satisfies, as well as the constraints above: a binding peak past
# the top fit level in *both* flag states; at most 4.5e-03 of its command
# energy inside 1.8 to 2.1 Hz, so no training run is louder at the mode than
# `drive` is; and no more than two lines shared with either closed-loop
# signature. The pool was then chosen greedily to spread the line count, the
# lowest line (1.1 to 1.3 Hz) and the top line (5.0 to 6.6 Hz), because the
# two test signatures live at the band edges and a pool that all looked alike
# there would make the holdout an extrapolation rather than a generalisation.
#
# It is a short list because the constraints leave one. Of the 648 five-line
# subsets of the 1 to 7 Hz grid that clear the mode and keep every pairwise
# sum and difference out of the excluded band, only about seventeen five- and
# six-line sets also cover the band, stay quiet at the mode and keep the
# acceleration cap out of reach, and `fit09` and `fit10` differ from `fit07`
# and `fit08` only in their top line. That is the whole feasible space, not a
# shortcut: anything more varied means giving up one of the constraints, and
# the one to give up first is the mode exclusion, which is now a flag.
MACHINE_FIT_SIGNATURES = (
    ("fit01", "inharmonic", (1.1, 2.8, 3.6, 3.9, 5.0),
     (4.301713, 3.687192, 1.500070, 1.896879, 2.854590)),   # binds at 0.3427 m/s, 9.9e-04 at the mode
    ("fit02", "inharmonic", (1.1, 2.8, 3.6, 4.0, 5.0),
     (0.773074, 5.988809, 3.476731, 0.613781, 4.152184)),   # binds at 0.3246 m/s, 9.3e-04 at the mode
    ("fit03", "inharmonic", (1.2, 2.9, 3.9, 4.3, 5.3),
     (4.006321, 4.282032, 2.092168, 1.892911, 2.734295)),   # binds at 0.3243 m/s, 2.1e-03 at the mode
    ("fit04", "harmonic", (1.2, 2.4, 3.6, 4.8, 6.0),
     (3.908716, 5.761728, 1.247057, 5.963351, 5.699994)),   # binds at 0.4185 m/s, 4.0e-03 at the mode
    ("fit05", "inharmonic", (1.3, 3.5, 4.3, 4.7, 5.9),
     (5.349008, 4.112532, 2.794269, 5.813403, 4.325302)),   # binds at 0.2745 m/s, 4.3e-03 at the mode
    ("fit06", "harmonic", (1.3, 2.6, 3.9, 5.2, 6.5),
     (3.910034, 5.761143, 1.246617, 5.965109, 5.702631)),   # binds at 0.3865 m/s, 4.3e-03 at the mode
    ("fit07", "inharmonic", (1.2, 2.6, 2.9, 3.9, 4.3, 6.5),
     (1.873112, 3.881682, 3.676788, 1.661404, 1.465137, 4.119787)),   # binds at 0.3227 m/s, 2.3e-03 at the mode
    ("fit08", "inharmonic", (1.2, 2.9, 3.9, 4.3, 5.2, 6.5),
     (1.120083, 5.899648, 3.284483, 1.492878, 2.372304, 4.987512)),   # binds at 0.2963 m/s, 1.9e-03 at the mode
    ("fit09", "inharmonic", (1.2, 2.6, 2.9, 3.9, 4.3, 6.6),
     (5.254286, 0.143748, 6.093350, 4.594630, 5.603330, 6.030807)),   # binds at 0.3098 m/s, 3.4e-03 at the mode
    ("fit10", "inharmonic", (1.2, 2.9, 3.9, 4.3, 5.2, 6.6),
     (6.198371, 0.444536, 6.254480, 0.098982, 0.236262, 2.848603)),   # binds at 0.2896 m/s, 2.0e-03 at the mode
)

# The fit pool with the mode line in, entry for entry.
MACHINE_FIT_SIGNATURES_ON_MODE = (
    ("fit01", "inharmonic", (1.1, 2.0, 2.8, 3.6, 3.9, 5.0),
     (5.842279, 2.523261, 2.005036, 6.119690, 0.977862, 3.894811)),   # binds at 0.3664 m/s
    ("fit02", "inharmonic", (1.1, 2.0, 2.8, 3.6, 4.0, 5.0),
     (5.757746, 1.166411, 0.055669, 1.333259, 1.295637, 2.370478)),   # binds at 0.3601 m/s
    ("fit03", "inharmonic", (1.2, 2.0, 2.9, 3.9, 4.3, 5.3),
     (5.918289, 4.327441, 5.983917, 2.047192, 2.955066, 2.032952)),   # binds at 0.3599 m/s
    ("fit04", "harmonic", (1.2, 2.0, 2.4, 3.6, 4.8, 6.0),
     (2.497547, 2.650547, 6.134848, 3.165122, 3.364284, 4.759272)),   # binds at 0.4262 m/s
    ("fit05", "inharmonic", (1.3, 2.0, 3.5, 4.3, 4.7, 5.9),
     (0.932437, 4.367294, 4.160770, 0.288666, 0.192693, 5.676079)),   # binds at 0.3090 m/s
    ("fit06", "harmonic", (1.3, 2.0, 2.6, 3.9, 5.2, 6.5),
     (2.138983, 5.990240, 5.303086, 2.287472, 2.095250, 3.156556)),   # binds at 0.3730 m/s
    ("fit07", "inharmonic", (1.2, 2.0, 2.6, 2.9, 3.9, 4.3, 6.5),
     (6.106252, 0.694020, 4.337827, 5.816198, 4.732200, 0.087034, 3.673740)),   # binds at 0.3559 m/s
    ("fit08", "inharmonic", (1.2, 2.0, 2.9, 3.9, 4.3, 5.2, 6.5),
     (2.669963, 3.392425, 0.821107, 1.933494, 3.292398, 4.695415, 4.635063)),   # binds at 0.3388 m/s
    ("fit09", "inharmonic", (1.2, 2.0, 2.6, 2.9, 3.9, 4.3, 6.6),
     (3.292210, 0.050289, 5.274883, 4.532757, 1.187442, 2.332872, 1.985059)),   # binds at 0.3650 m/s
    ("fit10", "inharmonic", (1.2, 2.0, 2.9, 3.9, 4.3, 5.2, 6.6),
     (1.920024, 0.680337, 0.661089, 0.172013, 4.580068, 1.161911, 2.089139)),   # binds at 0.3384 m/s
)
MACHINE_VALIDATION = ("fit05", "fit10")

# Amplitude levels, in m/s of requested peak command velocity. The top
# training level stays under every fit signature's binding peak in both flag
# states (the tightest is 0.2745 m/s, fit05 with the mode line out) so no
# training run is clipped either; the second closed-loop level is above every
# training level, which makes it the amplitude holdout.
MACHINE_FIT_PEAKS = (0.09, 0.17, 0.25)
MACHINE_VALIDATION_PEAKS = (0.13, 0.21)
MACHINE_CLOSED_LOOP_PEAKS = (MACHINE_PEAK, 0.28)

# Single tones, for the per-tone behaviour the multisines cannot separate, and
# in the widened band that is no longer a luxury: two lines of each
# closed-loop signature sit at or above the servo resonance, where a correct
# feedforward torque is not expected to reach the tool, and the only way to
# see what each line actually contributes is to drive it alone. None of these
# is a tone of either closed-loop signature in either flag state, so the test
# spectra's own frequencies never appear in the fit even one at a time. There
# is deliberately no fresh-frequency holdout here: a fixed signature is the
# whole premise, so the thing held out is the signature and the amplitude.
# There is also no tone at the mode - a single tone on a lightly damped
# resonance is the run most likely to latch, and the mode-line question is
# answered by the flag above, inside a multisine where the rest of the band
# keeps the arm honest.
#
# `tone_velocity` sits a single tone exactly on the acceleration cap, as it
# does in every catalogue above, so these are the loudest runs here and the
# two nearest the mode are worth a number: 2.4 Hz puts 6.5e-03 of its energy
# in 1.8 to 2.1 Hz, 23.9 dB below its own line, which is a smaller share than
# `drive` and a larger absolute amplitude at the mode because the tone itself
# is four times as big. 2.6 Hz, at 1.2e-03, is the quietest line available in
# that corner of the band and is why validation uses it rather than 2.5.
MACHINE_FIT_TONES = (1.2, 2.4, 3.1, 3.9, 4.5, 5.2, 6.3, 6.8)
MACHINE_VALIDATION_TONES = (2.6, 5.9)


def machine_on_mode(on_mode=None):
    """Whether the mode line is in. `None` means take the module's flag."""
    return MACHINE_ON_MODE if on_mode is None else bool(on_mode)


def machine_excluded_band(on_mode=None):
    """The band no command energy may land in, or None when the line is in.

    This is the flag the whole on-mode experiment turns on: with the line in
    there is no excluded band, so the tone check and the sum-and-difference
    check have nothing to enforce and machine_check skips them. Everything
    else it checks - the band, the 0.1 Hz grid, the realised peak, the
    acceleration cap - still applies.
    """
    return None if machine_on_mode(on_mode) else MACHINE_EXCLUDED_BAND


def machine_signatures(on_mode=None):
    """The closed-loop pair in whichever flag state is asked for."""
    return (MACHINE_CLOSED_LOOP_ON_MODE if machine_on_mode(on_mode)
            else MACHINE_CLOSED_LOOP)


def machine_fit_signatures(on_mode=None):
    """The fit pool in whichever flag state is asked for.

    The fit pool follows the flag, deliberately. A residual fitted without the
    mode line and tested with it would be answering two questions at once.
    """
    return (MACHINE_FIT_SIGNATURES_ON_MODE if machine_on_mode(on_mode)
            else MACHINE_FIT_SIGNATURES)


def machine_suffix(on_mode=None):
    """What a run's name carries, so the two flag states cannot be confused."""
    return "_on_mode" if machine_on_mode(on_mode) else ""


def w_machine(t, duration, peak, tones, phases, ramp=1.0, **_):
    """A fixed-phase multisine: the same command every time it is driven.

    The weighting and the normalisation are w_multisine's, so a machine run
    and a seeded multisine run of the same peak are directly comparable. 1/f
    velocity weighting means every tone carries the same *acceleration*
    amplitude, which is the quantity the inertial feedforward acts on, so the
    useful content is spread evenly over the band rather than piled at the
    bottom of it. It is also what makes the on-mode variant a one-line change:
    adding a tone leaves every other line's acceleration amplitude where it
    was, up to the common factor peak normalisation applies.
    """
    weights = np.array([1.0 / f for f in tones])
    signal = sum(weight * np.sin(2.0 * np.pi * f * t + phase)
                 for f, phase, weight in zip(tones, phases, weights))
    signal = signal / np.max(np.abs(signal))
    return peak * envelope(t, duration, ramp) * signal


WAVEFORMS["machine"] = w_machine


def machine_run(name, tones, phases, peak, split, holdout="", index=None):
    """One fixed-signature run. No seed: the command is a function of nothing
    but the table above and the requested peak."""
    label = name if index is None else "machine_%02d_%s" % (index, name)
    return dict(run="%s_%s" % (label, split), family="machine", split=split,
                holdout=holdout, duration=MACHINE_WINDOW, ramp=MACHINE_RAMP,
                tones=tuple(tones), phases=tuple(phases), peak=float(peak))


def machine_acceleration(run):
    """Peak command acceleration of a run, the way the closed loop derives it."""
    t, v = command(run)
    return float(np.max(np.abs(np.gradient(v, t))))


def machine_binding_peak(tones, phases):
    """The requested peak velocity at which PEAK_ACCELERATION starts to bind.

    Both the peak command velocity and the peak command acceleration are
    linear in the requested peak, so their ratio is a property of the tones
    and phases alone and this is exact rather than a search.
    """
    probe = machine_run("probe", tones, phases, 1.0, "train")
    t, v = command(probe)
    realised = float(np.max(np.abs(v)))
    return PEAK_ACCELERATION * realised / machine_acceleration(probe)


def machine_check(tones, phases, peak, excluded=None, on_mode=None):
    """Every constraint the design rests on, failed on rather than assumed.

    `excluded` is the band to keep clear, and None means "take it from the
    flag" - which is itself None when the mode line is in. Pass
    MACHINE_EXCLUDED_BAND explicitly to check a clear signature whatever the
    flag says.
    """
    if excluded is None:
        excluded = machine_excluded_band(on_mode)
    low, high = MACHINE_BAND
    if excluded is None:
        clear = lambda f: True
    else:
        stop, start = excluded
        clear = lambda f: not (stop - 1e-9 <= f <= start + 1e-9)
    for tone in tones:
        assert low - 1e-9 <= tone <= high + 1e-9, "tone %s leaves the band" % tone
        assert clear(tone), "tone %s sits on the 1.94 Hz mode" % tone
        assert excluded is None or \
            abs(tone - MACHINE_MODE_HZ) >= MACHINE_TONE_MARGIN - 1e-9, \
            "tone %s is inside the mode's half-power skirt" % tone
        cycles = tone * MACHINE_WINDOW
        assert abs(cycles - round(cycles)) < 1e-6, \
            "tone %s is not a whole number of cycles in the window" % tone
    for i, a in enumerate(tones):
        for b in tones[i:]:
            assert clear(abs(a - b)) and clear(a + b), \
                "a product of %s and %s folds onto the 1.94 Hz mode" % (a, b)
    assert len(phases) == len(tones), "one phase per tone"
    # The requested peak has to be the realised peak. It only is if the
    # largest excursion falls where the ramp envelope is already at one, which
    # is a property of the phases and worth checking rather than hoping for.
    run = machine_run("probe", tones, phases, peak, "train")
    t, v = command(run)
    realised = float(np.max(np.abs(v)))
    assert abs(realised - peak) < 1e-9 * max(1.0, peak), \
        "requested %.6f m/s but realised %.6f m/s" % (peak, realised)
    binding = machine_binding_peak(tones, phases)
    assert peak <= binding, \
        "%.4f m/s clips: the acceleration cap binds at %.4f m/s" % (peak, binding)
    assert peak <= PEAK_VELOCITY + 1e-12, "%.4f m/s is past the command limit" % peak
    return binding


def machine_closed_loop(index, peak=MACHINE_PEAK, on_mode=None):
    """One of the two linear variants the closed-loop grid is driven with.

    The flag picks the tone table; the signature of this function does not
    change with it, so compare_combinations.py's --machine path is untouched.
    """
    name, _, tones, phases = machine_signatures(on_mode)[index]
    machine_check(tones, phases, peak, on_mode=on_mode)
    return dict(run="machine_%s%s" % (name, machine_suffix(on_mode)),
                family="machine", split="test",
                holdout="fresh_signature", duration=MACHINE_WINDOW,
                ramp=MACHINE_RAMP, tones=tuple(tones), phases=tuple(phases),
                peak=float(peak))


def machine_catalogue(on_mode=None):
    """Fit, validation and holdout runs, all on fixed signatures.

    The only random thing left is the order the runs are driven in, which is
    shuffled from a fixed seed so the splits do not inherit different phases
    of the session - the same reason the two catalogues above shuffle.
    """
    runs = []
    closed = machine_signatures(on_mode)
    suffix = machine_suffix(on_mode)
    for name, _, tones, phases in machine_fit_signatures(on_mode):
        validation = name in MACHINE_VALIDATION
        split = "val" if validation else "train"
        peaks = MACHINE_VALIDATION_PEAKS if validation else MACHINE_FIT_PEAKS
        for peak in peaks:
            machine_check(tones, phases, peak, on_mode=on_mode)
            runs.append(machine_run(name + suffix, tones, phases, peak, split,
                                    index=len(runs) + 1))
    for split, tones in (("train", MACHINE_FIT_TONES),
                         ("val", MACHINE_VALIDATION_TONES)):
        for frequency in tones:
            assert not any(frequency in signature[2] for signature in closed), \
                "single tone %s is a closed-loop tone" % frequency
            runs.append(dict(run="machine_%02d_single_%s" % (len(runs) + 1, split),
                             family="single", split=split, holdout="",
                             duration=8.0, frequency=frequency,
                             peak=tone_velocity(frequency, PEAK_VELOCITY)))
    # The holdout: both closed-loop signatures, at the nominal peak and at one
    # above every level the fit was given.
    for index, (name, _, tones, phases) in enumerate(closed):
        for peak in MACHINE_CLOSED_LOOP_PEAKS:
            machine_check(tones, phases, peak, on_mode=on_mode)
            holdout = ("fresh_signature" if peak == MACHINE_PEAK
                       else "fresh_amplitude")
            runs.append(machine_run(name + suffix, tones, phases, peak, "test",
                                    holdout, index=len(runs) + 1))
    # No fit signature may come within two tones of a closed-loop one, or the
    # holdout is not a holdout. The mode line, which every signature shares
    # when the flag is on, does not count towards that overlap.
    mode = {MACHINE_MODE_TONE} if machine_on_mode(on_mode) else set()
    for _, _, tones, _ in machine_fit_signatures(on_mode):
        for name, _, closed_tones, _ in closed:
            shared = (set(tones) & set(closed_tones)) - mode
            assert len(shared) <= 2 and len(set(tones) - mode - shared) >= 2, \
                "fit signature %s is too close to %s" % (tones, name)
    order = np.random.default_rng(1201).permutation(len(runs))
    return [runs[index] for index in order]


def search_machine_phases(tones, restarts=40, seed=20261211):
    """Regenerate one signature's phases: the search the tables came from.

    Coordinate descent on the phases, minimising peak command acceleration at
    a fixed peak command velocity, from `restarts` random starts. Only
    alignments whose largest excursion lands inside the flat part of the ramp
    envelope are accepted, so the realised peak always equals the requested
    one. The result is a constant that goes into the tables above; nothing at
    run time calls this. Both flag states' tables came from this function with
    these defaults, the on-mode ones from the same tone set with
    MACHINE_MODE_TONE inserted in order.
    """
    def ratio(phases):
        run = machine_run("probe", tones, phases, 1.0, "train")
        t, v = command(run)
        realised = float(np.max(np.abs(v)))
        # Reject any alignment that does not realise the peak it was asked
        # for. w_machine normalises the *unenveloped* sum to one and then
        # applies the taper, so an alignment whose largest excursion falls in
        # the taper comes out short - and asking only that the enveloped peak
        # land in the flat part does not catch it, because the taper has
        # already shrunk the real maximum below the flat one. This is the
        # check machine_check makes, applied inside the search instead of
        # after it.
        if realised < 1.0 - 1e-12:
            return np.inf
        return machine_acceleration(run) / realised

    generator = np.random.RandomState(seed)
    best, best_value = None, np.inf
    for _ in range(restarts):
        phases = generator.uniform(0.0, 2.0 * np.pi, len(tones))
        value, step = ratio(phases), 0.6
        while step > 1e-4:
            moved = False
            for index in range(len(phases)):
                for delta in (step, -step):
                    trial = phases.copy()
                    trial[index] = (trial[index] + delta) % (2.0 * np.pi)
                    candidate = ratio(trial)
                    if candidate < value - 1e-9:
                        phases, value, moved = trial, candidate, True
            if not moved:
                step *= 0.5
        if value < best_value:
            best, best_value = phases, value
    return tuple(round(float(phase), 6) for phase in best), best_value


def machine_line_amplitudes(tones, phases, peak=MACHINE_PEAK):
    """Each line's commanded velocity amplitude, in m/s, exactly.

    Read off the normalisation rather than measured from a transform: the
    waveform is `peak` times the unenveloped sum divided by that sum's own
    largest excursion, so every line's amplitude is peak * (1/f) / D with the
    same D. A transform of the finished command gives the same numbers to
    within a few per cent, the difference being the ramp skirt leaking between
    neighbouring bins, which is why the comparison between the two flag states
    uses this instead.
    """
    t = np.arange(0.0, MACHINE_WINDOW + 0.5 / RATE, 1.0 / RATE)
    total = sum(np.sin(2.0 * np.pi * f * t + phase) / f
                for f, phase in zip(tones, phases))
    return peak / float(np.max(np.abs(total))) * np.array([1.0 / f for f in tones])


def machine_spectrum(run, band=MACHINE_EXCLUDED_BAND):
    """What fraction of a run's command energy lands inside `band`."""
    t, v = command(run)
    spectrum = np.abs(np.fft.rfft(v[:-1]))**2
    frequency = np.fft.rfftfreq(len(v) - 1, t[1] - t[0])
    inside = (frequency >= band[0]) & (frequency <= band[1])
    return float(spectrum[inside].sum() / spectrum.sum())


def machine_mode_rejection(run, band=MACHINE_EXCLUDED_BAND):
    """How far the largest line inside `band` falls below the strongest tone.

    In dB. This is the figure that matters for the 1.94 Hz mode: not how much
    energy is in the band in total, but how big the biggest thing in it is
    next to the tones the run is actually driving. With the mode line in it is
    the figure that says the line is really there, and it comes out near 0 dB.
    """
    t, v = command(run)
    samples = len(v) - 1
    amplitude = np.abs(np.fft.rfft(v[:samples])) * 2.0 / samples
    frequency = np.fft.rfftfreq(samples, t[1] - t[0])
    inside = (frequency >= band[0]) & (frequency <= band[1])
    return float(20.0 * np.log10(amplitude[inside].max() / amplitude.max()))


def machine_report(on_mode=None):
    """The offline check on the fixed-signature profile.

    No simulation: this reads the tables, builds every command and prints what
    each one actually does, in both flag states unless one is asked for. Run
    it with

        python3 -c "import profiles; profiles.machine_report()"
    """
    states = (False, True) if on_mode is None else (bool(on_mode),)
    print("difficulty knob: requested peak command velocity, %.2f m/s nominal, "
          "usable to %.2f m/s" % (MACHINE_PEAK, MACHINE_PEAK_CEILING))
    print("band %.1f to %.1f Hz; mode %.3f Hz; excluded %.1f to %.1f Hz unless "
          "the mode line is in"
          % (MACHINE_BAND + (MACHINE_MODE_HZ,) + MACHINE_EXCLUDED_BAND))
    print("command caps %.2f m/s and %.1f m/s^2; travel guard %.1f m"
          % (PEAK_VELOCITY, PEAK_ACCELERATION, TRAVEL_GUARD))
    for state in states:
        print("\n=== mode line %s   (UR5E_MACHINE_ON_MODE=%d)"
              % ("IN at %.1f Hz" % MACHINE_MODE_TONE if state else "OUT",
                 int(state)))
        print("%-20s %-26s %6s %7s %7s %7s %8s %8s %7s %9s %8s"
              % ("case", "tones (Hz)", "req", "peak v", "peak a", "binds",
                 "net", "max |y|", "path", "1.8-2.1", "mode dB"))
        for index, (name, kind, tones, phases) in enumerate(machine_signatures(state)):
            binding = machine_binding_peak(tones, phases)
            for peak in sorted(set(MACHINE_CLOSED_LOOP_PEAKS)
                               | {MACHINE_PEAK_CEILING}):
                run = machine_closed_loop(index, peak, state)
                t, v = command(run)
                travel = np.cumsum(v) / RATE
                print("%-20s %-26s %6.3f %7.4f %7.3f %7.4f %+8.4f %8.4f %7.3f %9.1e %+8.1f"
                      % ("%s (%s)" % (name, kind),
                         " ".join("%.1f" % f for f in tones), peak,
                         float(np.max(np.abs(v))), machine_acceleration(run),
                         binding, float(travel[-1]), float(np.max(np.abs(travel))),
                         float(np.sum(np.abs(v)) / RATE),
                         machine_spectrum(run), machine_mode_rejection(run)))
        runs = machine_catalogue(state)
        counts = {}
        for run in runs:
            counts[run["split"]] = counts.get(run["split"], 0) + 1
        print("catalogue: %d runs, %.0f s of commanded motion, splits %s"
              % (len(runs), sum(run["duration"] for run in runs), counts))
        worst = max((machine_acceleration(run), run["run"]) for run in runs
                    if run["family"] == "machine")
        print("worst peak command acceleration over the catalogue: %.3f m/s^2 (%s)"
              % worst)
        guard = max(float(np.max(np.abs(np.cumsum(command(run)[1]) / RATE)))
                    for run in runs)
        print("largest carriage excursion anywhere in the catalogue: %.4f m, "
              "%.1f%% of the guard" % (guard, 100.0 * guard / TRAVEL_GUARD))
        # A run is only reproducible if driving it twice gives the same samples.
        for run in runs[:4]:
            assert np.array_equal(command(run)[1], command(run)[1])
        first = machine_closed_loop(0, MACHINE_PEAK, state)
        assert np.array_equal(command(first)[1],
                              command(machine_closed_loop(0, MACHINE_PEAK, state))[1])
        print("commands are reproducible sample for sample")
    # What adding the mode line costs the lines that were already there. Peak
    # normalisation applies one common factor to all of them, so this is a
    # single number per signature and not a reshaping of the spectrum.
    print("\nwhat the mode line costs the lines that were already there, at %.2f m/s:"
          % MACHINE_PEAK)
    for index, (name, _, tones, phases) in enumerate(MACHINE_CLOSED_LOOP):
        wide = MACHINE_CLOSED_LOOP_ON_MODE[index]
        clear = machine_line_amplitudes(tones, phases)
        on = machine_line_amplitudes(wide[2], wide[3])
        shared = [on[list(wide[2]).index(f)] / a for f, a in zip(tones, clear)]
        print("  %-6s every shared line x%.4f (spread %.1e); the mode line is "
              "%.5f m/s, %+.1f dB on the strongest tone"
              % (name, float(np.mean(shared)), float(np.ptp(shared)),
                 on[list(wide[2]).index(MACHINE_MODE_TONE)],
                 20.0 * np.log10(on[list(wide[2]).index(MACHINE_MODE_TONE)]
                                 / on.max())))
        print("         acceleration amplitude per line %.4f m/s^2 clear, "
              "%.4f m/s^2 with the line in (equal across lines by construction)"
              % (2.0 * np.pi * tones[0] * clear[0],
                 2.0 * np.pi * wide[2][0] * on[0]))


def describe(run):
    keys = [k for k in ("peak", "frequency", "half_period", "width", "seed",
                        "first", "last", "segments") if k in run]
    return "%s  %s  %s  %s" % (
        run["run"], run["split"], run["holdout"] or "-",
        " ".join("%s=%s" % (k, run[k]) for k in keys))


if __name__ == "__main__":
    runs = catalogue()
    total = 0.0
    for run in runs:
        t, v = command(run)
        acceleration = np.max(np.abs(np.gradient(v, t))) if len(t) > 2 else 0.0
        travel = np.trapz(v, t)
        total += run["duration"]
        print("%-70s T=%5.1f  |v|=%.3f  |a|=%5.2f  net=%+.3f m"
              % (describe(run), run["duration"], np.max(np.abs(v)),
                 acceleration, travel))
    counts = {}
    for run in runs:
        counts[run["split"]] = counts.get(run["split"], 0) + 1
    print("\n%d runs, %.0f s of commanded motion, splits %s"
          % (len(runs), total, counts))
    holdouts = {}
    for run in runs:
        if run["holdout"]:
            holdouts[run["holdout"]] = holdouts.get(run["holdout"], 0) + 1
    print("test holdouts %s" % holdouts)

    # A repeat is only a repeat if it drives exactly the same command as a
    # training run, and a holdout is only a holdout if nothing in training
    # drives the same command. Both are worth failing on rather than reading
    # off a table later.
    signature = lambda run: (run["family"], command(run)[1].tobytes())
    trained = {signature(r) for r in runs if r["split"] == "train"}
    for run in runs:
        if run["holdout"] == "repeat":
            assert signature(run) in trained, "%s repeats nothing" % run["run"]
        elif run["holdout"] in ("frequency", "amplitude", "waveform", "new_seed"):
            assert signature(run) not in trained, "%s is in training" % run["run"]
    print("repeats match a training run; frequency, amplitude, waveform and "
          "new_seed holdouts do not")

    # The pose catalogue, and the one mistake that would silently invalidate
    # it: a condition driven at another pose that the main pose holds out.
    poses = pose_catalogue()
    counts, seconds = {}, {}
    for run in poses:
        counts[run["pose"]] = counts.get(run["pose"], 0) + 1
        seconds[run["pose"]] = seconds.get(run["pose"], 0.0) + run["duration"]
    print("\n%d runs over %d arm poses:" % (len(poses), len(counts)))
    for pose, role in POSES:
        splits = {}
        for run in poses:
            if run["pose"] == pose:
                splits[run["split"]] = splits.get(run["split"], 0) + 1
        print("   %-16s %-5s %3d runs, %4.0f s commanded, %s"
              % (pose, role, counts[pose], seconds[pose], splits))
    assert len({run["run"] for run in poses}) == len(poses), "duplicate run id"

    # A repeat at the main pose drives a training command on purpose, so the
    # genuine holdouts are the test signatures that training does not contain.
    held = {signature(r) for r in runs if r["split"] == "test"} - trained
    for run in poses:
        if run["pose"] == MAIN_POSE:
            continue
        assert signature(run) not in held, (
            "%s drives a command the main pose holds out" % run["run"])
        if run["holdout"] == "pose":
            assert signature(run) in trained, (
                "%s is new in more than its pose" % run["run"])
    print("no run at another pose drives a command the main pose holds out, and "
          "every\n`pose` holdout run drives a command that trains at another pose")
