#!/usr/bin/env python3
"""The learned model AS the feedforward, with no physics estimate underneath.

`train_acceleration.py` fits a correction: the target is `target - base`, and
the nominal estimate is handed to the model as the first nine features. That
model cannot be read as "what the network knows", because most of the answer
arrives for free in its input. This script removes the nominal from both ends -
the target becomes the whole acceleration and the nominal feature block is
zeroed - so what comes out is a feedforward in its own right, fitted on exactly
the same runs, taps, splits and filtering as the residual it is compared with.

Nothing else changes, deliberately. Same collection, same `objective_data`,
same 35 Hz label filter, same ridge penalties, same MLP shape, width, seed,
batch, weight decay and patience. The only difference between the two numbers
this prints is whether the physics estimate was available, which is the
question.

The feature vector keeps all 36 columns with the first nine set to zero rather
than dropping to 27. That keeps one feature layout in the checkpoint format and
one code path online: `AccelerationModel` pushes a zero nominal into its
history when `standalone` is set, so the block is zero there for the same
reason it was zero here.

Usage:
    train_standalone.py <collection> <output> [--epochs N]
"""

import argparse
import json
from pathlib import Path

import numpy as np

import dataset
import models
from acceleration_model import TAPS
from train_acceleration import LOW_PASS_HZ, RATE, objective_data, write_csv

# The nominal estimate occupies the first len(TAPS) columns of `features`.
NOMINAL_COLUMNS = len(TAPS)
RIDGE_PENALTIES = (1e-5, 3e-4, 1e-2, 0.10)


def blind(x):
    """The same features with the physics estimate removed."""
    out = np.array(x, dtype=float, copy=True)
    out[..., :NOMINAL_COLUMNS] = 0.0
    return out


def fit_data(examples, split, stride):
    """Like train_acceleration.fit_data, but the target is the whole thing."""
    rows = [row for row in examples if row["run"]["split"] == split]
    if not rows:
        raise ValueError("no %s runs in the collection" % split)
    x = np.concatenate([blind(row["x"])[::stride] for row in rows])
    y = np.concatenate([row["target"][::stride] for row in rows])
    # A column, as models.MLP expects and train_acceleration.fit_data returns.
    return x, y[:, None]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("collection", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--epochs", type=int, default=60)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    runs = dataset.read_manifest(args.collection)
    examples = [objective_data(args.collection, run) for run in runs]
    train = fit_data(examples, "train", 4)
    validation = fit_data(examples, "val", 4)
    print("train samples=%d, validation samples=%d" % (len(train[0]), len(validation[0])),
          flush=True)

    ridge = min((models.Linear(penalty=p).fit(*train) for p in RIDGE_PENALTIES),
                key=lambda m: float(np.sqrt(np.mean(
                    (m.apply(validation[0]) - validation[1]) ** 2))))
    mlp = models.MLP(hidden=(128, 128), seed=9).fit(
        *train, validation=validation, epochs=args.epochs, batch=512,
        weight_decay=0.001, patience=10, verbose=True)
    candidates = {"standalone_ridge": ridge, "standalone_mlp": mlp}

    def rmse(model, data):
        return float(np.sqrt(np.mean((model.apply(data[0]) - data[1]) ** 2)))

    # What the target itself measures, so a model that predicts zero has a
    # score on the same axis as the rest.
    print("validation RMSE of predicting nothing: %.4f m/s^2"
          % float(np.sqrt(np.mean(validation[1] ** 2))), flush=True)
    for name, model in candidates.items():
        path = args.output / ("model_%s.json" % name)
        path.write_text(json.dumps(dict(
            rate_hz=RATE, feature_taps=TAPS.tolist(), target_low_pass_hz=LOW_PASS_HZ,
            standalone=True, validation_rmse_mps2=rmse(model, validation),
            residual=model.state())), encoding="utf-8")
        print("%s: validation %.4f m/s^2" % (name, rmse(model, validation)), flush=True)
    write_csv(args.output / "standalone-loss.csv", mlp.history)

    # Per-run errors on everything the models never trained on, beside the
    # physics estimate they are being asked to replace.
    rows = []
    for example in examples:
        run = example["run"]
        if run["split"] == "train":
            continue
        guesses = {"deployed": example["base"]}
        for name, model in candidates.items():
            guesses[name] = model.apply(blind(example["x"]))[:, 0]
        for name, guess in guesses.items():
            error = guess - example["target"]
            rows.append(dict(run=run["run"], split=run["split"], family=run["family"],
                             holdout=run["holdout"], model=name, samples=len(error),
                             rmse=float(np.sqrt(np.mean(error ** 2))),
                             p95=float(np.percentile(np.abs(error), 95))))
    write_csv(args.output / "standalone-errors.csv", rows)

    print("\nheld-out acceleration RMSE, mean over runs:", flush=True)
    for name in ("deployed",) + tuple(candidates):
        for split in ("val", "test"):
            scores = [r["rmse"] for r in rows if r["model"] == name and r["split"] == split]
            if scores:
                print("  %-18s %-5s %.5f m/s^2  (%d runs)"
                      % (name, split, sum(scores) / len(scores), len(scores)), flush=True)
    print("ALL DONE", flush=True)


if __name__ == "__main__":
    main()
