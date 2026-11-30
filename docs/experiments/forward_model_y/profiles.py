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

RATE = 200.0                 # Hz, command publish rate and the analysis grid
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
                  if k not in ("family", "split", "holdout", "run")}
    return t, WAVEFORMS[run["family"]](t, **parameters)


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
