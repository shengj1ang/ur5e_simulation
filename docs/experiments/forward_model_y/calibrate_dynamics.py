#!/usr/bin/env python3
"""Calibrate the explicit model's output timing on archived trials.

The offline tables compare an estimate with the measured acceleration on a
shared grid. The closed loop compares the value the controller *published* at
a given instant with what the base was doing at that instant, and those two are
not the same question: between them sit the publish time, the controller's next
update, and the low pass on the measured signal. The first paired session
measured the gap as 7.5 degrees of lead at 5 Hz, on a model whose offline phase
was right to a third of a degree.

So the output timing is calibrated the way the learned route's was, on the same
archived session and with the same procedure: a lag and a gain fitted on eight
trials of the deployed group and checked on the two held back, then frozen
before any new trial runs. The archive is an earlier session, so nothing in the
paired comparison this calibration is used for has been seen by it.

Nothing about the plant changes here. For a linear chain a lag on the output is
a lag on the input, so the fitted lag is folded into the command shift the
online loop already applies, and `DynamicsResponse.calibrated` is the whole of
it.

Usage:  calibrate_dynamics.py ARCHIVE model_dynamics.json model_dynamics_timed.json
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from acceleration_model import RATE
from calibrate_acceleration import align, compare
from dynamics_feedforward import DynamicsResponse


def replay(root, row, session, model):
    """What this model would have published on an archived trial, and the truth."""
    piece = align(root, row, session)
    times, settled = piece["times"], piece["settled"]
    grid, planned = piece["grid"], piece["planned"]
    # The model is linear and reads only the planned waveform, so its whole
    # output can be simulated on the grid and sampled at the publish instants.
    estimate = model.simulate(np.gradient(planned, 1.0 / RATE), 1.0 / RATE)
    predicted = np.interp(piece["relative"] + piece["offset"], grid, estimate)
    target = np.interp(times[settled], piece["measured"][:, 0], piece["measured"][:, 2])
    return times, predicted, target, settled


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("archive", type=Path)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--group", default="deployed",
                        help="the archived group whose trials carry the measurement")
    args = parser.parse_args()

    model = DynamicsResponse.load(args.checkpoint)
    session = json.loads((args.archive / "session.json").read_text(encoding="utf-8"))
    with (args.archive / "trials.csv").open(newline="", encoding="utf-8") as stream:
        rows = [row for row in csv.DictReader(stream) if row["group"] == args.group]
    assert rows, "no %s trials in %s" % (args.group, args.archive)
    train = [replay(args.archive, row, session, model) for row in rows
             if int(row["repeat"]) < 4]
    holdout = [replay(args.archive, row, session, model) for row in rows
               if int(row["repeat"]) >= 4]
    assert train and holdout, "the archive needs both fitting and held-back repeats"

    target = np.concatenate([example[2] for example in train])
    candidates = []
    for delay in np.linspace(0, 0.015, 61):
        prediction = np.concatenate([np.interp(t[mask] - delay, t, values)
                                     for t, values, _, mask in train])
        gain = float(prediction @ target / (prediction @ prediction))
        candidates.append((float(np.mean((gain * prediction - target) ** 2)),
                           float(delay), gain))
    _, delay, gain = min(candidates)
    tuned = model.calibrated(gain=gain, delay_seconds=delay)
    report = dict(train_runs=len(train), validation_runs=len(holdout),
                  validation_original_rmse=compare(holdout, 0, 1),
                  validation_calibrated_rmse=compare(holdout, delay, gain))
    state = dict(tuned.state(), calibration=dict(report, archive=str(args.archive),
                                                 output_delay_s=delay,
                                                 fitted_gain=gain))
    args.output.write_text(json.dumps(state, indent=1), encoding="utf-8")
    print(json.dumps(dict(delay_ms=1000 * delay, gain=gain,
                          delay_samples_total=tuned.delay, **report), indent=2))


if __name__ == "__main__":
    main()
