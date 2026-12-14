#!/usr/bin/env python3
"""What an output low-pass costs in band and buys out of band, per cutoff.

The closed-loop comparison says the standalone feedforwards are 1 to 2 % worse
than the physics estimate while being three to five times more accurate by
their own offline metric. `acceleration_model.py` records the mechanism that
would explain it: the unfiltered learned output publishes 0.13 m/s^2 between
20 and 50 Hz where physics publishes 0.005, the joint servos resonate at 4.5
to 7 Hz, and in band the learned output is the better of the two. If that is
the mechanism, band-limiting the output should recover the difference.

It is not free. `residual_low_pass_hz` is a one-pole, so it also attenuates and
phase-shifts what is in band, and a feedforward lives or dies on phase: at a
10 Hz corner a 5 Hz component comes out 0.894 of its size and 26.6 deg late.
This measures both halves of that trade before any of it is simulated.

Doing it offline is exact rather than approximate, for standalone models only.
The filter in `AccelerationModel.step` is applied to the model's output after
the prediction, the features never see the filtered value, and a standalone
checkpoint carries no `output_delay_s` or `output_gain` stage behind it. So
one-pole over the output series here is the same arithmetic in the same order
as the online path, and the sweep costs one model evaluation per run instead
of one closed-loop session per cutoff.

Bands. 0.5 to 8 Hz is the disturbance families the comparison drives, and the
only band anything can reach the tool in. 20 to 50 Hz is the published-junk
band the comment measured. 8 to 20 Hz is reported because it is what a cutoff
in the teens actually trades against, and nothing yet has measured what is
there.

Usage:
    sweep_low_pass.py <collection> --models <dir> [--cutoffs 10,15,20.61,30]
"""

import argparse
import json
from pathlib import Path

import numpy as np

import dataset
from acceleration_model import RATE, one_pole
from inference import LinearModel, Network
from train_acceleration import objective_data
from train_standalone import blind

IN_BAND = (0.5, 8.0)
MID_BAND = (8.0, 20.0)
OUT_BAND = (20.0, 50.0)
DEFAULT_CUTOFFS = (8.0, 10.0, 15.0, 20.61, 30.0, 50.0)


def filtered(series, cutoff_hz):
    """`AccelerationModel`'s output filter, run over a whole series at once."""
    alpha = one_pole(cutoff_hz)
    if not alpha:
        return np.asarray(series, dtype=float)
    out = np.empty(len(series), dtype=float)
    state = 0.0
    for i, value in enumerate(series):
        state += alpha * (value - state)
        out[i] = state
    return out


def band_rms(series, band, rate=RATE):
    """RMS of the part of `series` inside `band`, by Parseval on the real FFT.

    Normalised so that a signal entirely inside the band returns its own RMS,
    which makes the three bands of one series add in quadrature to its total.
    """
    series = np.asarray(series, dtype=float)
    spectrum = np.fft.rfft(series)
    freqs = np.fft.rfftfreq(len(series), 1.0 / rate)
    keep = (freqs >= band[0]) & (freqs < band[1])
    power = np.sum(np.abs(spectrum[keep]) ** 2)
    # rfft drops the negative frequencies; DC and Nyquist are not duplicated.
    doubled = keep & (freqs > 0) & (freqs < rate / 2)
    power += np.sum(np.abs(spectrum[doubled]) ** 2)
    return float(np.sqrt(power) / len(series))


def load(path):
    """A standalone checkpoint, as a callable over feature rows."""
    with Path(path).open(encoding="utf-8") as stream:
        checkpoint = json.load(stream)
    if not checkpoint.get("standalone"):
        raise ValueError("%s is not a standalone checkpoint" % path)
    state = checkpoint["residual"]
    return LinearModel(state) if "weights" in state else Network(state)


def predict(model, x):
    """One row at a time, because `LinearModel` appends its own bias element.

    It is also what `AccelerationModel.step` does, so this is the deployed
    arithmetic rather than a batched approximation of it.
    """
    return np.array([float(np.ravel(model(row))[0]) for row in x])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("collection", type=Path)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--cutoffs", default=",".join(str(c) for c in DEFAULT_CUTOFFS))
    parser.add_argument("--split", default="test")
    args = parser.parse_args()
    cutoffs = [float(c) for c in args.cutoffs.split(",")]

    runs = [r for r in dataset.read_manifest(args.collection) if r["split"] == args.split]
    if not runs:
        raise SystemExit("no %s runs in the collection" % args.split)
    examples = [objective_data(args.collection, run) for run in runs]
    print("%d %s runs" % (len(examples), args.split), flush=True)

    models = {p.stem.replace("model_", ""): load(p)
              for p in sorted(args.models.glob("model_standalone_*.json"))}
    if not models:
        raise SystemExit("no standalone checkpoints in %s" % args.models)

    header = ("%-22s %9s %9s %9s %9s %9s"
              % ("model / cutoff", "wide", "0.5-8Hz", "8-20Hz", "20-50Hz", "pub>20"))

    # The reference every row is read against: what the physics estimate, the
    # thing actually running, scores on the same runs in the same bands.
    def score(series_per_run):
        wide, inb, mid, out, pub = [], [], [], [], []
        for guess, example in zip(series_per_run, examples):
            error = guess - example["target"]
            wide.append(float(np.sqrt(np.mean(error ** 2))))
            inb.append(band_rms(error, IN_BAND))
            mid.append(band_rms(error, MID_BAND))
            out.append(band_rms(error, OUT_BAND))
            pub.append(band_rms(guess, OUT_BAND))
        mean = lambda v: sum(v) / len(v)
        return mean(wide), mean(inb), mean(mid), mean(out), mean(pub)

    print(header, flush=True)
    print("-" * len(header), flush=True)
    base = score([e["base"] for e in examples])
    print("%-22s %9.5f %9.5f %9.5f %9.5f %9.5f" % (("deployed (physics)",) + base), flush=True)
    truth = [band_rms(e["target"], OUT_BAND) for e in examples]
    print("%-22s %9s %9s %9s %9s %9.5f"
          % ("measured truth", "", "", "", "", sum(truth) / len(truth)), flush=True)
    print("-" * len(header), flush=True)

    for name, model in models.items():
        raw = [predict(model, blind(e["x"])) for e in examples]
        for cutoff in [0.0] + cutoffs:
            series = [filtered(r, cutoff) for r in raw]
            label = "%s @ %s" % (name.replace("standalone_", ""),
                                 "off" if not cutoff else "%g Hz" % cutoff)
            print("%-22s %9.5f %9.5f %9.5f %9.5f %9.5f"
                  % ((label,) + score(series)), flush=True)
        print("-" * len(header), flush=True)
    print("ALL DONE", flush=True)


if __name__ == "__main__":
    main()
