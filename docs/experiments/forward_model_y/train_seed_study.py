#!/usr/bin/env python3
"""Compare training coverage, MLP width and training seeds on fixed Y-axis holdouts."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import numpy as np

import dataset
import models
import profiles
from train_acceleration import LOW_PASS_HZ, RATE, TAPS, fit_data, objective_data, write_csv


TRAINING_SEEDS = (11, 29, 47)
WIDTHS = (128, 256)
RIDGE_PENALTIES = (1e-5, 3e-4, 1e-2, 0.10)


def validate_fresh(runs):
    catalogue = {run["run"]: run for run in profiles.seed_study_catalogue()}
    if len(runs) != len(catalogue) or {run["run"] for run in runs} != catalogue.keys():
        raise ValueError("fresh manifest does not match the seed-study catalogue")
    for run in runs:
        profile = catalogue[run["run"]]
        fields = ("run", "family", "split", "holdout", "duration")
        parameters = {key: value for key, value in profile.items() if key not in fields}
        if (any(run[key] != profile[key] for key in fields)
                or run["parameters"] != json.loads(json.dumps(parameters))):
            raise ValueError(f"collected profile changed: {run['run']}")
        if run["aborted"] or run["recentre_settled"] != "True" or not 190 <= run["base_rate_hz"] <= 210:
            raise ValueError(f"collection failed or base sampling rate is out of range: {run['run']}")


def predict_errors(candidate, examples, fields):
    rows = []
    for example in examples:
        run = example["run"]
        error = example["base"] + candidate.apply(example["x"])[:, 0] - example["target"]
        rows.append(dict(**fields, dataset=example["dataset"], run=run["run"], split=run["split"],
                         family=run["family"], holdout=run["holdout"], samples=len(error),
                         rmse_mps2=float(np.sqrt(np.mean(error ** 2)))))
    return rows


def summarize_errors(rows, fields):
    results = []
    for name in ("archive", "fresh"):
        for split in ("val", "test"):
            selected = [row for row in rows if row["dataset"] == name and row["split"] == split]
            families = sorted({row["family"] for row in selected})
            for family in ("all", *families):
                members = selected if family == "all" else [row for row in selected if row["family"] == family]
                weights = [row["samples"] for row in members]
                rmse = np.sqrt(np.average([row["rmse_mps2"] ** 2 for row in members], weights=weights))
                results.append(dict(**fields, dataset=name, split=split, family=family,
                                    runs=len(members), samples=sum(weights), rmse_mps2=float(rmse)))
    return results


def fit_candidate(training, validation, examples, out, training_runs, width, seed, epochs):
    label = f"mlp{width}" if width else "ridge"
    name = f"{label}_{training_runs}"
    if width:
        name += f"_seed{seed}"
    print(f"Start {name} with {len(training[0])} windows", flush=True)

    def validation_error(candidate):
        return float(np.sqrt(np.mean((candidate.apply(validation[0]) - validation[1]) ** 2)))

    if width:
        candidate = models.MLP(hidden=(width, width), seed=seed).fit(
            *training, validation=validation, epochs=epochs, batch=512,
            weight_decay=0.001, patience=12, verbose=False)
        write_csv(out / f"{name}_loss.csv", candidate.history)
        count, checkpoint = candidate.parameters(), candidate.checkpoint
        penalty = ""
    else:
        candidates = [models.Linear(penalty=p).fit(*training) for p in RIDGE_PENALTIES]
        candidate = min(candidates, key=validation_error)
        count, checkpoint = candidate.weights.size, ""
        penalty = candidate.penalty

    validation_rmse = validation_error(candidate)
    path = out / f"model_{name}.json"
    payload = dict(rate_hz=RATE, feature_taps=TAPS.tolist(), target_low_pass_hz=LOW_PASS_HZ,
                   validation_rmse_mps2=validation_rmse, residual=candidate.state())
    path.write_text(json.dumps(payload), encoding="utf-8")
    fields = dict(model=label, training_runs=training_runs, seed=seed, parameters=count)
    weights = dict(**fields, training_windows=len(training[0]), validation_windows=len(validation[0]),
                   validation_rmse_mps2=validation_rmse, checkpoint=checkpoint, penalty=penalty,
                   filename=path.name)
    errors = predict_errors(candidate, examples, fields)
    print(f"Done {name}: validation RMSE {validation_rmse:.5f} m/s^2", flush=True)
    return weights, errors, summarize_errors(errors, fields)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="previous collection with 67 training runs")
    parser.add_argument("fresh", type=Path, help="the complete --seed-study collection")
    parser.add_argument("output", type=Path)
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--jobs", type=int, default=1)
    args = parser.parse_args()

    archive = dataset.read_manifest(args.archive)
    fresh = dataset.read_manifest(args.fresh)
    validate_fresh(fresh)
    if {row["run"] for row in archive} & {row["run"] for row in fresh}:
        raise ValueError("archive and fresh run IDs overlap")
    tagged = [dict(objective_data(root, row, match_collection_command=True), dataset=name)
              for root, name, runs in ((args.archive, "archive", archive), (args.fresh, "fresh", fresh))
              for row in runs]
    training = [item for item in tagged if item["run"]["split"] == "train"]
    archive_training = [item for item in training if item["dataset"] == "archive"]
    if len(archive_training) != 67:
        raise ValueError(f"expected 67 archived training runs, found {len(archive_training)}")
    validation = fit_data(tagged, "val", 4)
    testable = [item for item in tagged if item["run"]["split"] != "train"]
    args.output.mkdir(parents=True)
    architectures = [(0, "")] + [(width, seed) for width in WIDTHS for seed in TRAINING_SEEDS]
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        jobs = []
        for group in (archive_training, training):
            data = fit_data(group, "train", 4)
            for width, seed in architectures:
                jobs.append(pool.submit(fit_candidate, data, validation, testable, args.output,
                                        len(group), width, seed, args.epochs))
        results = [job.result() for job in jobs]
    weights = [model for model, _, _ in results]
    write_csv(args.output / "models.csv", weights)
    write_csv(args.output / "run-errors.csv", [row for _, runs, _ in results for row in runs])
    write_csv(args.output / "evaluation.csv", [row for _, _, scores in results for row in scores])

    # Freeze one checkpoint per architecture by validation before choosing any closed-loop result.
    frozen = {}
    for label, group in (("ridge", "accel_ridge"), ("mlp128", "accel_mlp"), ("mlp256", "accel_mlp_wide")):
        choices = [entry for entry in weights if entry["training_runs"] == len(training) and entry["model"] == label]
        frozen[group] = min(choices, key=lambda entry: entry["validation_rmse_mps2"])
    (args.output / "selected.json").write_text(json.dumps(frozen, indent=2), encoding="utf-8")
    print("ALL DONE", flush=True)


if __name__ == "__main__":
    main()
