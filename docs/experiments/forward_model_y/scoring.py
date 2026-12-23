#!/usr/bin/env python3
"""One scoring path, used by model selection and by the final tables alike.

Every model is asked for its prediction at the same grid indices of the same
runs, and scored against the same ground truth, so a number from the window
sweep and a number from the holdout table mean the same thing.

Units follow docs/FORWARD_MODEL.zh-CN.md: position in millimetres, velocity in
metres per second. Both RMSE and the 95th percentile of the absolute error are
reported, because a model can win on RMSE while being worse exactly where it
matters.

Aggregation is over whole runs. A run contributes one row; a summary over
several runs is the root mean square of their per-sample errors pooled, and the
spread quoted with it is across runs, not across samples. Windows inside one
run overlap heavily and are nowhere near independent, so quoting a confidence
interval over samples would claim a precision the data does not have.
"""

import numpy as np

import dataset


def errors(prediction, truth):
    """Per-horizon error columns, as (position in mm, velocity in m/s)."""
    assert prediction.shape == truth.shape, (prediction.shape, truth.shape)
    difference = prediction - truth
    return difference[:, 0::2] * 1000.0, difference[:, 1::2]


def score_run(model, aligned, horizons=dataset.HORIZONS):
    """One row per horizon for one run."""
    index = dataset.scored_index(aligned, horizons)
    if index is None:
        return []
    truth, _ = dataset.targets(aligned, index, horizons)
    prediction = model.predict(aligned, index)
    position, velocity = errors(prediction, truth)
    rows = []
    for slot, h in enumerate(horizons):
        rows.append(dict(
            model=model.name, task=model.task, run=aligned["run"],
            family=aligned["family"], split=aligned["split"],
            pose=aligned.get("pose", ""), arm=getattr(model, "arm", "none"),
            holdout=aligned["holdout"], horizon_ms=1000 * h / dataset.RATE,
            samples=len(index),
            dy_rmse_mm=float(np.sqrt(np.mean(position[:, slot] ** 2))),
            dy_p95_mm=float(np.percentile(np.abs(position[:, slot]), 95)),
            dy_max_mm=float(np.max(np.abs(position[:, slot]))),
            vy_rmse=float(np.sqrt(np.mean(velocity[:, slot] ** 2))),
            vy_p95=float(np.percentile(np.abs(velocity[:, slot]), 95)),
            vy_max=float(np.max(np.abs(velocity[:, slot]))),
            # What there is to get right, so a tiny error on a tiny motion is
            # not mistaken for skill.
            dy_scale_mm=float(np.sqrt(np.mean(
                (truth[:, 2 * slot] * 1000.0) ** 2))),
            vy_scale=float(np.sqrt(np.mean(truth[:, 2 * slot + 1] ** 2)))))
    return rows


def score(model, runs, splits=None, horizons=dataset.HORIZONS):
    rows = []
    for aligned in runs:
        if splits and aligned["split"] not in splits:
            continue
        rows.extend(score_run(model, aligned, horizons))
    return rows


def pool(rows, keys=("model", "horizon_ms")):
    """Pool per-run rows into one row per key, weighting runs by their length.

    The pooled RMSE is over all samples of all runs in the group; the spread is
    the range of the individual runs' RMSEs, which is the honest statement of
    how much the number moves from run to run.
    """
    groups = {}
    for row in rows:
        groups.setdefault(tuple(row[key] for key in keys), []).append(row)
    out = []
    for key, members in sorted(groups.items(), key=lambda item: str(item[0])):
        weight = np.array([m["samples"] for m in members], dtype=float)
        summary = dict(zip(keys, key))
        summary.update(runs=len(members), samples=int(weight.sum()))
        for field in ("dy_rmse_mm", "vy_rmse"):
            values = np.array([m[field] for m in members])
            summary[field] = float(np.sqrt(np.sum(weight * values ** 2) / weight.sum()))
            summary[field + "_worst_run"] = float(values.max())
            summary[field + "_best_run"] = float(values.min())
        for field in ("dy_p95_mm", "vy_p95", "dy_max_mm", "vy_max"):
            summary[field] = float(np.max([m[field] for m in members]))
        for field in ("dy_scale_mm", "vy_scale"):
            values = np.array([m[field] for m in members])
            summary[field] = float(np.sqrt(np.sum(weight * values ** 2) / weight.sum()))
        out.append(summary)
    return out


def paired(rows, reference, field="dy_rmse_mm"):
    """Per-run differences against one reference model, run by run.

    Pairing is by run and horizon: the same trajectory scored by two models.
    Returns the per-pair differences and a summary that says how many runs each
    model wins, which is what decides whether a mean improvement is carried by
    everything or by one outlier.
    """
    table = {}
    for row in rows:
        table.setdefault((row["run"], row["horizon_ms"]), {})[row["model"]] = row
    pairs = []
    for (run, horizon), models in sorted(table.items()):
        if reference not in models:
            continue
        base = models[reference][field]
        for name, row in models.items():
            if name == reference:
                continue
            pairs.append(dict(model=name, reference=reference, run=run,
                              horizon_ms=horizon, holdout=row["holdout"],
                              family=row["family"], value=row[field],
                              reference_value=base, difference=row[field] - base,
                              ratio=row[field] / base if base > 0 else float("nan")))
    return pairs


def paired_summary(pairs):
    groups = {}
    for pair in pairs:
        groups.setdefault((pair["model"], pair["horizon_ms"]), []).append(pair)
    out = []
    for (model, horizon), members in sorted(groups.items()):
        differences = np.array([m["difference"] for m in members])
        ratios = np.array([m["ratio"] for m in members])
        out.append(dict(model=model, reference=members[0]["reference"],
                        horizon_ms=horizon, runs=len(members),
                        better=int(np.sum(differences < 0)),
                        worse=int(np.sum(differences > 0)),
                        median_ratio=float(np.median(ratios)),
                        worst_ratio=float(np.max(ratios)),
                        best_ratio=float(np.min(ratios)),
                        mean_difference=float(differences.mean()),
                        worst_difference=float(differences.max())))
    return out
