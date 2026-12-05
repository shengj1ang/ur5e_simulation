#!/usr/bin/env python3
"""Compare the original Y-axis training split with two additions of 12 runs."""

import argparse
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np

import profiles
from train_acceleration import write_csv


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def make_collection(root, sources):
    runs = root / "runs"
    runs.mkdir(parents=True)
    rows = []
    for source, manifest in sources:
        for row in manifest:
            name = row["run"]
            raw = source / "runs" / name
            for signal in ("base.csv", "command.csv", "joints.csv"):
                if not (raw / signal).is_file():
                    raise ValueError(f"{raw} is missing {signal}")
            (runs / name).symlink_to(raw, target_is_directory=True)
            rows.append(row)
    write_csv(root / "runs.csv", rows)


def score(fit, training_runs):
    errors = read_csv(fit / "acceleration-errors.csv")
    rows = []
    for model in ("deployed", "accel_ridge", "accel_mlp"):
        validation = [row for row in errors if row["model"] == model and row["split"] == "val"]
        test = [row for row in errors if row["model"] == model and row["split"] == "test"]
        holdouts = sorted({row["holdout"] for row in test})
        groups = {"validation": validation, "test_all": test,
                  "test_without_repeats": [row for row in test if row["holdout"] != "repeat"]}
        for holdout in holdouts:
            groups[holdout] = [row for row in test if row["holdout"] == holdout]
        for group, selected in groups.items():
            weights = [int(row["samples"]) for row in selected]
            rmse = np.sqrt(np.average([float(row["rmse"]) ** 2 for row in selected],
                                      weights=weights))
            rows.append(dict(training_runs=training_runs, model=model, evaluation=group,
                             runs=len(selected), samples=sum(weights), rmse_mps2=float(rmse)))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    parser.add_argument("added", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--legacy", type=Path, required=True)
    args = parser.parse_args()

    original, added = args.original.resolve(), args.added.resolve()
    old_rows = read_csv(original / "runs.csv")
    new_rows = read_csv(added / "runs.csv")
    expected = {run["run"]: run["family"] for run in profiles.augmentation_catalogue()}
    if len(new_rows) != len(expected) or {row["run"]: row["family"] for row in new_rows} != expected:
        raise ValueError("added manifest does not match the augmentation catalogue")
    if any(row["run"] in expected for row in old_rows):
        raise ValueError("original and added run IDs overlap")
    for row in new_rows:
        if (row["split"] != "train" or row["holdout"] or row["aborted"]
                or row["recentre_settled"] != "True"):
            raise ValueError(f"added run {row['run']} is outside the training split or failed collection")

    trainer = Path(__file__).with_name("train_acceleration.py")
    old_training_count = sum(row["split"] == "train" for row in old_rows)
    results = []
    for prefixes in ((), ("aug1_",), ("aug1_", "aug2_")):
        included = [row for row in new_rows if row["run"].startswith(prefixes)]
        count = old_training_count + len(included)
        collection = original
        if included:
            collection = args.output / f"collection_{count}"
            make_collection(collection, [(original, old_rows), (added, included)])
        fit = args.output / f"fit_{count}"
        fit.mkdir(parents=True)
        print(f"Training with {count} runs (see {fit / 'train.log'})", flush=True)
        with (fit / "train.log").open("w", encoding="utf-8") as log:
            subprocess.run([sys.executable, str(trainer), str(collection), str(fit),
                            "--legacy", str(args.legacy)], stdout=log,
                           stderr=subprocess.STDOUT, check=True)
        results.extend(score(fit, count))
    write_csv(args.output / "evaluation.csv", results)


if __name__ == "__main__":
    main()
