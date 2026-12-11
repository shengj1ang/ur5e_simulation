#!/usr/bin/env python3
"""Fit the acceleration residual on the 2 to 5 Hz band collection.

The residuals the closed-loop comparison has been running were fitted over
0.5 to 8 Hz, which is most of a decade wider than the band any of it can be
measured in: below about 1 Hz the arm's position feedback absorbs the base
motion by itself, and above about 5 Hz the joint servos are past their corner
(2.2 to 3.6 Hz) and into their resonance (4.5 to 7 Hz). A least-squares fit
spends its capacity where the data is, so most of that capacity went to
frequencies that cannot reach the tool. This refits the same architectures on
a collection confined to the band, and nothing else about them changes.

One output directory per estimator, named the way compare_combinations.py
expects to read them:

  second_order/   residuals over the 20.61 Hz, damping 0.25 velocity-loop fit
  explicit/       residuals over the rigid-body model, whose checkpoint is
                  copied in beside them so --models can point at one tree

Every fit is deterministic: the ridge penalty is chosen on the validation
split, each MLP width is fitted from each of TRAINING_SEEDS, and the
checkpoint published per width is the one with the lowest validation RMSE.
Nothing looks at the test split before that choice is written.

Usage:  train_band_residuals.py <collection> <output> --dynamics model_dynamics.json
"""

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil

import numpy as np

import dataset
import models
import profiles
from acceleration_model import RATE as MODEL_RATE, TAPS
from dynamics_feedforward import DynamicsResponse
from train_acceleration import LOW_PASS_HZ, fit_data, objective_data, write_csv


TRAINING_SEEDS = (11, 29, 47)
WIDTHS = (128, 256)
RIDGE_PENALTIES = (1e-5, 3e-4, 1e-2, 0.10)
# The carriage's own resonance. Band limiting the published residual at it was
# measured to help in band and to stop the network publishing content the joint
# servos cannot act on; see acceleration_model.AccelerationModel.
RESIDUAL_LOW_PASS_HZ = 20.61
# How the history window grows past the default 80 ms. The default taps are
# already roughly geometric past the fourth, so extending them at a fixed
# ratio keeps the short lags as dense as they were and spends the new taps
# where a longer window is supposed to buy something. The point of a long
# window is the 1.94 Hz mode the arm holds, whose period is 515 ms: 80 ms
# cannot represent a sixth of a cycle of it, and 500 ms to 1 s can.
TAP_GROWTH = 1.4


def window_taps(window_ms):
    """The default taps, extended geometrically to span `window_ms` of history."""
    span = int(round(window_ms * MODEL_RATE / 1000.0))
    taps = [int(tap) for tap in TAPS if tap <= span]
    if len(taps) < 2:
        raise ValueError("window is shorter than the two shortest default taps")
    while taps[-1] < span:
        step = int(round(max(taps[-1] - taps[-2], 1) * TAP_GROWTH))
        taps.append(min(span, taps[-1] + max(step, 1)))
    return np.asarray(taps, dtype=int)


def validate(runs):
    """The collection has to be exactly the band catalogue, driven cleanly."""
    catalogue = {run["run"]: run for run in profiles.band_study_catalogue()}
    if len(runs) != len(catalogue) or {run["run"] for run in runs} != catalogue.keys():
        raise ValueError("collection does not match profiles.band_study_catalogue()")
    for run in runs:
        profile = catalogue[run["run"]]
        fields = ("run", "family", "split", "holdout", "duration")
        parameters = {key: value for key, value in profile.items() if key not in fields}
        if (any(run[key] != profile[key] for key in fields)
                or run["parameters"] != json.loads(json.dumps(parameters))):
            raise ValueError(f"collected profile changed: {run['run']}")
        if run["aborted"] or run["recentre_settled"] != "True" or not 190 <= run["base_rate_hz"] <= 210:
            raise ValueError(f"collection failed or base rate out of range: {run['run']}")


def run_errors(candidate, examples, fields):
    rows = []
    for example in examples:
        run = example["run"]
        error = example["base"] + candidate.apply(example["x"])[:, 0] - example["target"]
        nominal = example["base"] - example["target"]
        rows.append(dict(**fields, run=run["run"], split=run["split"], family=run["family"],
                         holdout=run["holdout"], samples=len(error),
                         nominal_rmse_mps2=float(np.sqrt(np.mean(nominal ** 2))),
                         rmse_mps2=float(np.sqrt(np.mean(error ** 2)))))
    return rows


def pooled(rows, split):
    members = [row for row in rows if row["split"] == split]
    weights = [row["samples"] for row in members]
    return (float(np.sqrt(np.average([row["rmse_mps2"] ** 2 for row in members], weights=weights))),
            float(np.sqrt(np.average([row["nominal_rmse_mps2"] ** 2 for row in members], weights=weights))))


def fit_one(training, validation, examples, estimator, width, seed, epochs):
    label = f"mlp{width}" if width else "ridge"
    name = f"{estimator}_{label}" + (f"_seed{seed}" if width else "")
    print(f"Start {name} on {len(training[0])} windows", flush=True)

    def validation_error(candidate):
        return float(np.sqrt(np.mean((candidate.apply(validation[0]) - validation[1]) ** 2)))

    if width:
        candidate = models.MLP(hidden=(width, width), seed=seed).fit(
            *training, validation=validation, epochs=epochs, batch=512,
            weight_decay=0.001, patience=12, verbose=False)
        count, checkpoint, penalty = candidate.parameters(), candidate.checkpoint, ""
        history = candidate.history
    else:
        candidate = min((models.Linear(penalty=p).fit(*training) for p in RIDGE_PENALTIES),
                        key=validation_error)
        count, checkpoint, penalty = candidate.weights.size, "", candidate.penalty
        history = []
    error = validation_error(candidate)
    fields = dict(estimator=estimator, model=label, seed=seed if width else "")
    rows = run_errors(candidate, examples, fields)
    test_rmse, test_nominal = pooled(rows, "test")
    summary = dict(**fields, parameters=count, penalty=penalty, checkpoint=checkpoint,
                   training_windows=len(training[0]), validation_windows=len(validation[0]),
                   validation_rmse_mps2=error, test_rmse_mps2=test_rmse,
                   test_nominal_rmse_mps2=test_nominal)
    print(f"Done {name}: validation {error:.5f}, held out {test_rmse:.5f} "
          f"against the estimator's own {test_nominal:.5f} m/s^2", flush=True)
    return summary, rows, candidate


def write_model(path, candidate, validation_rmse, taps):
    path.write_text(json.dumps(dict(
        rate_hz=MODEL_RATE, feature_taps=[int(tap) for tap in taps], target_low_pass_hz=LOW_PASS_HZ,
        residual_low_pass_hz=RESIDUAL_LOW_PASS_HZ, validation_rmse_mps2=validation_rmse,
        residual=candidate.state())), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("collection", type=Path, help="a --band-study collect.py output")
    parser.add_argument("output", type=Path)
    parser.add_argument("--dynamics", type=Path, required=True,
                        help="the frozen explicit model, model_dynamics.json")
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--widths", type=int, nargs="*", default=list(WIDTHS),
                        help="MLP widths to fit beside the ridge; pass it empty for ridge only")
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--window-ms", type=float, default=1000.0 * int(TAPS[-1]) / MODEL_RATE,
                        help="history the features span, in ms; the default is the deployed 80 ms")
    args = parser.parse_args()

    taps = window_taps(args.window_ms)
    print("feature taps %s, spanning %.0f ms of history, %d features"
          % (taps.tolist(), 1000.0 * taps[-1] / MODEL_RATE, 4 * len(taps)), flush=True)
    runs = dataset.read_manifest(args.collection)
    validate(runs)
    dynamics = DynamicsResponse.load(args.dynamics)
    responses = dict(second_order=None, explicit=dynamics.simulate)
    args.output.mkdir(parents=True)
    summaries, errors, selected = [], [], {}
    for estimator, response in responses.items():
        examples = [objective_data(args.collection, run, match_collection_command=True,
                                   base_response=response, taps=taps) for run in runs]
        counts = {split: sum(item["run"]["split"] == split for item in examples)
                  for split in ("train", "val", "test")}
        print(f"{estimator}: {counts}", flush=True)
        training = fit_data(examples, "train", 4)
        validation = fit_data(examples, "val", 4)
        holdouts = [item for item in examples if item["run"]["split"] != "train"]
        setups = [(0, "")] + [(w, s) for w in args.widths for s in TRAINING_SEEDS]
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            jobs = [pool.submit(fit_one, training, validation, holdouts, estimator,
                                width, seed, args.epochs) for width, seed in setups]
            fits = [job.result() for job in jobs]
        summaries += [summary for summary, _, _ in fits]
        errors += [row for _, rows, _ in fits for row in rows]
        directory = args.output / estimator
        directory.mkdir()
        for label in ("ridge", *(f"mlp{width}" for width in args.widths)):
            best = min((item for item in fits if item[0]["model"] == label),
                       key=lambda item: item[0]["validation_rmse_mps2"])
            write_model(directory / f"model_{label}.json", best[2],
                        best[0]["validation_rmse_mps2"], taps)
            selected[f"{estimator}/{label}"] = best[0]
        if estimator == "explicit":
            shutil.copy(args.dynamics, directory / "model_dynamics.json")
    write_csv(args.output / "models.csv", summaries)
    write_csv(args.output / "run-errors.csv", errors)
    (args.output / "selected.json").write_text(json.dumps(selected, indent=2), encoding="utf-8")
    print("ALL DONE", flush=True)


if __name__ == "__main__":
    main()
