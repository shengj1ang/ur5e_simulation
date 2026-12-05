#!/usr/bin/env python3
"""Fit the seed-study residuals against the frozen explicit Y-axis model."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import dataset
from dynamics_feedforward import DynamicsResponse
from train_acceleration import fit_data, objective_data, write_csv
from train_seed_study import TRAINING_SEEDS, WIDTHS, fit_candidate, validate_fresh


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("fresh", type=Path)
    parser.add_argument("dynamics", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--jobs", type=int, default=1)
    args = parser.parse_args()

    archived, fresh = dataset.read_manifest(args.archive), dataset.read_manifest(args.fresh)
    validate_fresh(fresh)
    if {run["run"] for run in archived} & {run["run"] for run in fresh}:
        raise ValueError("archived and fresh run IDs overlap")
    dynamics = DynamicsResponse.load(args.dynamics)
    examples = [dict(objective_data(root, run, match_collection_command=True,
                                    base_response=dynamics.simulate), dataset=name)
                for root, name, manifest in ((args.archive, "archive", archived),
                                             (args.fresh, "fresh", fresh))
                for run in manifest]
    training = fit_data(examples, "train", 4)
    validation = fit_data(examples, "val", 4)
    holdouts = [item for item in examples if item["run"]["split"] != "train"]
    counts = sum(item["run"]["split"] == "train" for item in examples)
    if counts != 107:
        raise ValueError(f"expected 107 training runs, found {counts}")
    args.output.mkdir(parents=True)
    setups = [(0, "")] + [(width, seed) for width in WIDTHS for seed in TRAINING_SEEDS]
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        jobs = [pool.submit(fit_candidate, training, validation, holdouts,
                            args.output, counts, width, seed, 80)
                for width, seed in setups]
        fits = [job.result() for job in jobs]
    models = [model for model, _, _ in fits]
    write_csv(args.output / "models.csv", models)
    write_csv(args.output / "run-errors.csv", [row for _, rows, _ in fits for row in rows])
    write_csv(args.output / "evaluation.csv", [row for _, _, rows in fits for row in rows])
    frozen = {name: min((entry for entry in models if entry["model"] == name),
                        key=lambda entry: entry["validation_rmse_mps2"])
              for name in ("ridge", "mlp128", "mlp256")}
    (args.output / "selected.json").write_text(json.dumps(frozen, indent=2), encoding="utf-8")
    print("ALL DONE", flush=True)


if __name__ == "__main__":
    main()
