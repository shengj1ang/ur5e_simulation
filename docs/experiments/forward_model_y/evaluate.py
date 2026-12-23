#!/usr/bin/env python3
"""Score every fitted model on the held-out runs and write the error tables.

The two prediction tasks are scored separately and never mixed, because a model
that is told the future command is answering an easier question than one that
only has the base's past motion. Within a task every model sees the same
observations, the same command visibility and the same runs.

What comes out:

  per-run-errors.csv     one row per model, run and horizon. The raw material.
  errors-by-horizon.csv  pooled over the test runs, per model and horizon.
  errors-by-holdout.csv  the same, split by which kind of holdout the run is.
  errors-by-family.csv   the same, split by waveform family.
  errors-by-pose.csv     the same, split by the arm pose the run was driven at,
                         when the collection has more than one.
  paired-vs-baseline.csv run-by-run differences against each task's baseline.
  worst-cases.csv        the runs where each model does worst.
  summary.json           the headline numbers, and the repeat spread that says
                         how large a difference has to be before it counts.

The repeat runs are what make the rest readable. They drive a condition that is
in the training set a second time, so whatever their error is, it is not a
generalisation gap - it is how much the number moves between two runs of the
same thing. A model that beats another by less than that has not been shown to
be better.

Usage:  evaluate.py <collection dir> <training dir> [--out DIR]
"""

import argparse
import csv
import json
from pathlib import Path
import pickle
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dataset      # noqa: E402
import profiles     # noqa: E402
import scoring      # noqa: E402

# Models whose parameters owe nothing to this collection. For these, the gap
# between a training run and its identical twin in the test set is pure
# repeatability - the simulator and the command timing differing between two
# runs of the same command - with no in-sample advantage mixed in. For the
# fitted models the same gap also contains whatever they memorised, so the two
# groups have to be read differently.
PARAMETER_FREE = ("stationary", "const_velocity", "second_order_deployed",
                  "second_order_deployed_anchored")


def twins(poses=False):
    """Each `repeat` test run paired with the training run it re-drives.

    With several poses the pose is part of the signature: the same command at a
    different pose is a different condition, and pairing across poses would
    quietly turn the repeatability floor into a pose effect.
    """
    catalogue = profiles.pose_catalogue() if poses else profiles.catalogue()
    signature = lambda run: (run.get("pose", ""), run["family"],
                             profiles.command(run)[1].tobytes())
    trained = {}
    for run in catalogue:
        if run["split"] == "train":
            trained.setdefault(signature(run), run["run"])
    pairs = {}
    for run in catalogue:
        if run["holdout"] == "repeat":
            match = trained.get(signature(run))
            if match:
                pairs[run["run"]] = match
    return pairs

BASELINE = dict(history="const_velocity", command="second_order_deployed")

# A model that does not read the command may still be scored on the
# known-command task: it is answering the harder question and declining the
# extra information, which is a fair thing to do and gives that table a simple
# baseline to sit against. The reverse is not allowed - a model that reads the
# future command has no business in the history-only table.
ELIGIBLE = dict(history=("history",), command=("history", "command"))


def write_rows(path, rows):
    if not rows:
        return
    fields = []
    for row in rows:
        fields.extend(key for key in row if key not in fields)
    with Path(path).open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, restval="")
        writer.writeheader()
        writer.writerows(rows)


def table(rows, horizons_ms, title, field="dy_rmse_mm", unit="mm"):
    """Print one model-by-horizon block, which is what gets read first."""
    names = sorted({row["model"] for row in rows})
    lookup = {(row["model"], row["horizon_ms"]): row for row in rows}
    print("\n  %s  (%s)" % (title, unit))
    print("    %-32s %s" % ("model", "".join("%10s" % ("%g ms" % h)
                                             for h in horizons_ms)))
    for name in names:
        cells = []
        for h in horizons_ms:
            row = lookup.get((name, h))
            cells.append("%10.3f" % row[field] if row else "%10s" % "-")
        print("    %-32s %s" % (name, "".join(cells)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("collection")
    parser.add_argument("training")
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    out = Path(args.out or args.training)
    out.mkdir(parents=True, exist_ok=True)
    runs = dataset.load(args.collection)
    with (Path(args.training) / "models.pickle").open("rb") as stream:
        bundle = pickle.load(stream)
    fitted = bundle["models"]
    horizons_ms = [1000 * h / dataset.RATE for h in dataset.HORIZONS]

    # Training runs are scored too. Nothing in the headline tables uses them -
    # those are test only - but the repeatability check needs each repeat run's
    # training twin, and an in-sample number beside an out-of-sample one on an
    # identical command is worth having on the record.
    print("scoring %d models on %d runs" % (len(fitted), len(runs)))
    every = []
    for model in fitted:
        every.extend(scoring.score(model, runs))
    write_rows(out / "per-run-errors.csv", every)

    test = [row for row in every if row["split"] == "test"]
    poses = sorted({run["pose"] for run in runs})
    multipose = len(poses) > 1
    summary = dict(models=[m.name for m in fitted],
                   chosen_window=bundle["chosen_window"],
                   poses=poses, horizons_ms=horizons_ms)
    if multipose:
        print("%d arm poses: %s" % (len(poses), ", ".join(poses)))

    # The repeat runs first: they set the scale for reading everything else.
    repeats = [row for row in test if row["holdout"] == "repeat"]
    repeat_rows = scoring.pool(repeats)
    write_rows(out / "errors-repeat.csv", repeat_rows)

    for task, baseline in BASELINE.items():
        rows = [row for row in test if row["task"] in ELIGIBLE[task]]
        if not rows:
            continue
        label = "history only" if task == "history" else "known command"
        print("\n%s ==" % ("=" * 60))
        print("== %s: %d models, %d test runs"
              % (label, len({r["model"] for r in rows}),
                 len({r["run"] for r in rows})))

        pooled = scoring.pool(rows)
        write_rows(out / ("errors-by-horizon-%s.csv" % task), pooled)
        table(pooled, horizons_ms, "position RMSE over all test runs")
        table(pooled, horizons_ms, "velocity RMSE over all test runs",
              field="vy_rmse", unit="m/s")
        table(pooled, horizons_ms, "position error P95, worst test run",
              field="dy_p95_mm")

        by_holdout = scoring.pool(rows, keys=("model", "holdout", "horizon_ms"))
        write_rows(out / ("errors-by-holdout-%s.csv" % task), by_holdout)
        for holdout in sorted({r["holdout"] for r in rows}):
            subset = [r for r in by_holdout if r["holdout"] == holdout]
            table(subset, horizons_ms,
                  "position RMSE, %s holdout (%d runs)"
                  % (holdout, len({r["run"] for r in rows
                                   if r["holdout"] == holdout})))

        by_family = scoring.pool(rows, keys=("model", "family", "horizon_ms"))
        write_rows(out / ("errors-by-family-%s.csv" % task), by_family)

        # By pose. This is the table the pose study is for: a model that was
        # never told the configuration has one number per pose and no way to
        # have earned it, and the explicit second-order models were identified
        # at one pose only, so their row is where that shows up.
        by_pose = []
        if multipose:
            by_pose = scoring.pool(rows, keys=("model", "pose", "horizon_ms"))
            write_rows(out / ("errors-by-pose-%s.csv" % task), by_pose)
            for pose in sorted({r["pose"] for r in rows}):
                subset = [r for r in by_pose if r["pose"] == pose]
                table(subset, horizons_ms,
                      "position RMSE at the %s pose (%d test runs)"
                      % (pose, len({r["run"] for r in rows if r["pose"] == pose})))

        pairs = scoring.paired(rows, baseline)
        pair_summary = scoring.paired_summary(pairs)
        write_rows(out / ("paired-vs-baseline-%s.csv" % task), pairs)
        write_rows(out / ("paired-summary-%s.csv" % task), pair_summary)
        print("\n  paired against %s, run by run" % baseline)
        print("    %-32s %8s %8s %8s %10s %10s"
              % ("model", "horizon", "better", "worse", "median x", "worst x"))
        for entry in pair_summary:
            print("    %-32s %8.0f %8d %8d %10.3f %10.3f"
                  % (entry["model"], entry["horizon_ms"], entry["better"],
                     entry["worse"], entry["median_ratio"], entry["worst_ratio"]))

        worst = []
        for name in sorted({r["model"] for r in rows}):
            for h in horizons_ms:
                candidates = [r for r in rows if r["model"] == name
                              and r["horizon_ms"] == h]
                if candidates:
                    worst.append(max(candidates, key=lambda r: r["dy_rmse_mm"]))
        write_rows(out / ("worst-cases-%s.csv" % task), worst)

        longest = max(horizons_ms)
        summary[task] = dict(
            baseline=baseline,
            longest_horizon_ms=longest,
            pooled_dy_rmse_mm={r["model"]: round(r["dy_rmse_mm"], 4)
                               for r in pooled if r["horizon_ms"] == longest},
            pooled_vy_rmse={r["model"]: round(r["vy_rmse"], 6)
                            for r in pooled if r["horizon_ms"] == longest},
            by_holdout={
                "%s | %s" % (r["model"], r["holdout"]): round(r["dy_rmse_mm"], 4)
                for r in by_holdout if r["horizon_ms"] == longest},
            by_pose={
                "%s | %s" % (r["model"], r["pose"]): round(r["dy_rmse_mm"], 4)
                for r in by_pose if r["horizon_ms"] == longest},
            worst_run={r["model"]: [r["run"], round(r["dy_rmse_mm"], 4)]
                       for r in worst if r["horizon_ms"] == longest})

    # The parameter-free models at every pose, over every run.
    #
    # The per-task tables above are test-only, and only two poses have test
    # runs: the main pose's six holdouts and the held-out pose itself. So the
    # thing the pose study most wants to show - that the shipped second-order
    # model, identified at one pose, degrades away from it - cannot be read
    # there at all, because the other training poses contribute no test rows.
    #
    # For a model whose parameters owe nothing to this collection, there is no
    # such thing as an in-sample run: a training run scores it exactly as
    # honestly as a test run. So these models, and only these, are pooled over
    # every run of every pose. A fitted model must never appear here.
    if multipose:
        free = [row for row in every if row["model"] in PARAMETER_FREE]
        by_pose_free = scoring.pool(free, keys=("model", "pose", "horizon_ms"))
        write_rows(out / "errors-by-pose-parameter-free.csv", by_pose_free)
        print("\n%s ==" % ("=" * 60))
        print("== the parameter-free models at every pose, over every run.")
        print("   These owe nothing to the collection, so a training run scores "
              "them as\n   honestly as a test run and every pose can be compared. "
              "The deployed\n   second-order model was identified at %s."
              % profiles.MAIN_POSE)
        for pose in poses:
            subset = [r for r in by_pose_free if r["pose"] == pose]
            table(subset, horizons_ms,
                  "position RMSE at the %s pose (%d runs, all splits)"
                  % (pose, len({r["run"] for r in free if r["pose"] == pose})))
        summary["parameter_free_by_pose"] = {
            "%s | %s" % (r["model"], r["pose"]): round(r["dy_rmse_mm"], 4)
            for r in by_pose_free if r["horizon_ms"] == max(horizons_ms)}

    # How much does a score move between two runs of the *same* command? Each
    # repeat test run re-drives one training run exactly, so pairing the two
    # gives the run-to-run floor directly. Below that floor, a difference
    # between two models is not evidence of anything.
    longest = max(horizons_ms)
    pairs = twins(multipose)
    lookup = {(row["model"], row["run"], row["horizon_ms"]): row for row in every}
    repeatability = []
    for test_run, train_run in sorted(pairs.items()):
        for name in sorted({row["model"] for row in every}):
            for h in horizons_ms:
                here = lookup.get((name, test_run, h))
                there = lookup.get((name, train_run, h))
                if not here or not there:
                    continue
                repeatability.append(dict(
                    model=name, parameter_free=name in PARAMETER_FREE,
                    test_run=test_run, train_run=train_run, horizon_ms=h,
                    test_dy_rmse_mm=here["dy_rmse_mm"],
                    train_dy_rmse_mm=there["dy_rmse_mm"],
                    difference_mm=here["dy_rmse_mm"] - there["dy_rmse_mm"],
                    scale_mm=here["dy_scale_mm"]))
    write_rows(out / "repeatability.csv", repeatability)

    print("\n%s ==" % ("=" * 60))
    print("== repeatability: each repeat run against the training run it "
          "re-drives,\n   at %g ms. For the parameter-free models this gap is "
          "the plant and the\n   command timing alone, and is the floor below "
          "which no comparison counts." % longest)
    print("    %-32s %6s %10s %10s %10s"
          % ("model", "free", "on train", "on repeat", "worst gap"))
    floor = {}
    for name in sorted({row["model"] for row in repeatability}):
        members = [r for r in repeatability
                   if r["model"] == name and r["horizon_ms"] == longest]
        if not members:
            continue
        gaps = np.array([abs(r["difference_mm"]) for r in members])
        floor[name] = float(gaps.max())
        print("    %-32s %6s %10.4f %10.4f %10.4f"
              % (name, "yes" if name in PARAMETER_FREE else "no",
                 float(np.sqrt(np.mean([r["train_dy_rmse_mm"] ** 2 for r in members]))),
                 float(np.sqrt(np.mean([r["test_dy_rmse_mm"] ** 2 for r in members]))),
                 gaps.max()))
    bound = max((value for name, value in floor.items()
                 if name in PARAMETER_FREE), default=float("nan"))
    print("\n    run-to-run floor from the parameter-free models: %.4f mm at %g ms"
          % (bound, longest))
    summary["repeatability_worst_gap_mm"] = {name: round(value, 5)
                                             for name, value in floor.items()}
    summary["run_to_run_floor_mm"] = round(bound, 5)

    with (out / "summary.json").open("w") as stream:
        json.dump(summary, stream, indent=2, sort_keys=True)
    print("\ntables written to %s" % out)
    print("ALL DONE")


if __name__ == "__main__":
    main()
