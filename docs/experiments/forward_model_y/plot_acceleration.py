"""Plot the direct acceleration benchmarks and paired end-effector trials."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import t as student_t


LABELS = {
    "deployed": "Deployed second order",
    "filtered_second_order": "Filtered + calibrated second order",
    "learned_legacy": "Previous velocity network",
    "learned_centred": "Previous network, centred",
    "accel_ridge": "Direct acceleration, ridge",
    "accel_mlp": "Direct acceleration, MLP",
    "accel_timed": "Direct acceleration, timing calibrated",
    "dynamics": "Rigid-body model",
    "dynamics_plant": "Rigid-body model, no output stage",
    "dynamics_calibrated": "Rigid-body model, calibrated output",
    "dynamics_timed": "Rigid-body model, timing calibrated",
    "dynamics_ridge": "Rigid-body model + ridge residual",
}
COLOURS = {
    "deployed": "#b8323e", "filtered_second_order": "#d9822b", "learned_legacy": "#8291a4",
    "learned_centred": "#5578a3", "accel_ridge": "#007c71", "accel_mlp": "#7c58a6",
    "accel_timed": "#008482",
    "dynamics": "#2f6f9f", "dynamics_plant": "#8aa9c0",
    "dynamics_calibrated": "#4f9ac8", "dynamics_timed": "#1b4f72",
    "dynamics_ridge": "#6f4f9f",
}


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def save(figure, path):
    for suffix in (".png", ".svg"):
        figure.savefig(path.with_suffix(suffix), dpi=170, bbox_inches="tight")
    plt.close(figure)


def paired_summary(rows, conditions, groups):
    for condition in conditions:
        matching = [row for row in rows if row["condition"] == condition]
        deployed = {row["repeat"]: float(row["position_rms_mm"]) for row in matching
                    if row["group"] == "deployed"}
        for name in groups:
            if name == "deployed":
                continue
            candidate = {row["repeat"]: float(row["position_rms_mm"]) for row in matching
                         if row["group"] == name}
            keys = sorted(deployed.keys() & candidate.keys())
            if not keys:
                continue
            reference = np.array([deployed[key] for key in keys])
            observed = np.array([candidate[key] for key in keys])
            difference = observed - reference
            count = len(keys)
            half = (student_t.ppf(0.975, count - 1) * difference.std(ddof=1) / np.sqrt(count)
                    if count > 1 else np.nan)
            mean = difference.mean()
            yield dict(condition=condition, model=name, pairs=count,
                       baseline_rms_mm=reference.mean(), model_rms_mm=observed.mean(),
                       difference_mm=mean, ci95_low_mm=mean-half, ci95_high_mm=mean+half,
                       lower_rms_pairs=int(np.sum(difference < 0)))


def input_traces(root, row, session):
    folder = root / "trials" / row["trial"]
    published = np.loadtxt(folder / "published.csv", delimiter=",", skiprows=1)
    measured = np.loadtxt(folder / "measured.csv", delimiter=",", skiprows=1)
    duration = session["conditions"][row["condition"]]["duration"]
    # Older trial summaries omitted this time. Their publishing ended within
    # one tick of the end of the fixed post-roll.
    inferred = published[-1, 0] - duration - session["post_roll_s"]
    begin = float(row.get("disturbance_begin") or inferred)
    return published, measured, begin, duration


def acceleration_scores(root, rows, session):
    for row in rows:
        published, measured, begin, duration = input_traces(root, row, session)
        times = published[:, 0]
        window = (times >= begin + 1) & (times <= begin + duration - 1)
        truth = np.interp(times[window], measured[:, 0], measured[:, 2])
        error = published[window, 1] - truth
        yield dict(trial=row["trial"], condition=row["condition"], group=row["group"],
                   samples=len(error), rmse_mps2=np.sqrt(np.mean(error**2)),
                   p95_mps2=np.percentile(np.abs(error), 95),
                   gain=row["input_gain"], phase_deg=row["input_phase_deg"])


def write_rows(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def offline(fit, output):
    loss = read_csv(fit / "acceleration-loss.csv")
    epoch = np.array([int(row["epoch"]) for row in loss])
    validation = np.array([float(row["val_loss"]) for row in loss])
    best = np.argmin(validation)
    figure, ax = plt.subplots(figsize=(7.2, 3.8))
    ax.semilogy(epoch, [float(row["train_loss"]) for row in loss], label="Train")
    ax.semilogy(epoch, validation, label="Validation")
    ax.scatter(epoch[best], validation[best], color="black", zorder=3,
               label=f"Selected checkpoint: epoch {epoch[best]}")
    ax.set(xlabel="Epoch", ylabel="Standardised residual MSE", title="Direct acceleration MLP")
    ax.grid(alpha=0.2)
    ax.legend(frameon=False)
    save(figure, output / "training-loss")

    scores = [r for r in read_csv(fit / "acceleration-errors.csv") if r["split"] == "test"]
    holdouts = list(dict.fromkeys(row["holdout"] for row in scores))
    groups = [name for name in LABELS if any(row["model"] == name for row in scores)]
    figure, (overall, held) = plt.subplots(1, 2, figsize=(13, 4.4),
                                          gridspec_kw={"width_ratios": [0.9, 1.5]})

    def weighted_rmse(rows):
        return np.sqrt(np.average([float(row["rmse"])**2 for row in rows],
                                  weights=[int(row["samples"]) for row in rows]))

    for index, name in enumerate(groups):
        members = [row for row in scores if row["model"] == name]
        colour = COLOURS[name]
        total = weighted_rmse(members)
        overall.barh(index, total, color=colour)
        overall.text(total + 0.012, index, f"{total:.3f}", va="center", fontsize=8)
        held.scatter(range(len(holdouts)),
                     [weighted_rmse([r for r in members if r["holdout"] == key]) for key in holdouts],
                     color=colour, label=LABELS[name], s=31)
    overall.set_yticks(list(range(len(groups))))
    overall.set_yticklabels([LABELS[name] for name in groups], fontsize=9)
    overall.invert_yaxis()
    overall.set(xlabel="Acceleration RMSE (m/s²)", title="All held-out runs",
                xlim=(0, max(overall.get_xlim()[1], 0.77)))
    held.set_xticks(list(range(len(holdouts))))
    held.set_xticklabels([name.replace("_", " ") for name in holdouts], rotation=24, ha="right")
    held.set(ylabel="Acceleration RMSE (m/s²)", yscale="log", title="By held-out condition")
    for ax in (overall, held):
        ax.grid(axis="y", alpha=0.2)
    held.legend(frameon=False, fontsize=8, loc="best")
    save(figure, output / "held-out-acceleration")


def timeseries(root, output, candidate):
    rows = read_csv(root / "trials.csv")
    with (root / "session.json").open(encoding="utf-8") as stream:
        session = json.load(stream)
    target = np.array(session["world_target"][:3])
    conditions = list(session["conditions"])
    groups = [name for name in ("deployed", "learned_centred", candidate)
              if any(row["group"] == name for row in rows)]
    if "deployed" not in groups or candidate not in groups:
        raise ValueError("closed-loop results must include the deployed controller and candidate")
    write_rows(output / "paired-intervals.csv", list(paired_summary(rows, conditions, groups)))
    input_rows = [row for row in rows if row["group"] in groups]
    write_rows(output / "closed-loop-acceleration.csv", list(acceleration_scores(root, input_rows, session)))
    figure, axes = plt.subplots(2, len(conditions), squeeze=False,
                                figsize=(6.3*len(conditions), 5.8))
    for column, condition in enumerate(conditions):
        members = {}
        for row in rows:
            if row["condition"] == condition:
                members.setdefault(row["repeat"], {})[row["group"]] = row
        complete = [pair for pair in members.values() if all(name in pair for name in groups)]
        differences = np.array([float(pair[candidate]["position_rms_mm"])
                                - float(pair["deployed"]["position_rms_mm"]) for pair in complete])
        pair = complete[np.argmin(abs(differences - np.median(differences)))]
        upper, lower = axes[:, column]
        for name in groups:
            trial = pair[name]
            folder = root / "trials" / trial["trial"]
            published, measured, begin, duration = input_traces(root, trial, session)
            tool = np.loadtxt(folder / "ee.csv", delimiter=",", skiprows=1)
            if name == candidate:
                upper.plot(measured[:, 0] - begin, measured[:, 2], color="black", linewidth=0.8,
                           alpha=0.65, label="Measured base acceleration")
            upper.plot(published[:, 0] - begin, published[:, 1], color=COLOURS[name],
                       linewidth=0.95, label=LABELS[name])
            lower.plot(tool[:, 0] - begin, np.linalg.norm(tool[:, 1:4] - target, axis=1)*1000,
                       color=COLOURS[name], linewidth=0.85, label=LABELS[name])
        interval = (1, 2.2) if "tone" in condition else (0.3*duration, 0.75*duration)
        for axis in (upper, lower):
            axis.set_xlim(interval)
            axis.grid(alpha=0.2)
        upper.set(title=f"{condition} | representative pair {pair[candidate]['repeat']}",
                  ylabel="Base acceleration (m/s²)")
        lower.set(xlabel="Seconds after disturbance starts", ylabel="World-frame tool error (mm)")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    figure.legend(handles, labels, frameon=False, fontsize=9, loc="upper center", ncol=len(labels))
    figure.tight_layout(rect=(0, 0, 1, 0.93))
    save(figure, output / "paired-acceleration-and-tool")


def history_accuracy(root, output):
    rows = [row for row in read_csv(root / "history-errors.csv") if row["split"] == "test"]
    figure, axes = plt.subplots(1, 2, figsize=(10.4, 3.7))
    names = {"previous": "Previous MLP", "wide_mlp": "Multi-rate MLP",
             "adaptive_harmonic": "Adaptive oscillator", "hybrid": "Hybrid"}
    horizons = sorted({int(row["horizon_ms"]) for row in rows})
    for axis, subset in zip(axes, (rows, [row for row in rows if row["holdout"] == "frequency"])):
        for model, label in names.items():
            rmse = []
            for horizon in horizons:
                members = [row for row in subset if row["model"] == model and int(row["horizon_ms"]) == horizon]
                rmse.append(np.sqrt(np.average([float(row["rmse_mm"])**2 for row in members],
                                               weights=[int(row["samples"]) for row in members])))
            axis.plot(horizons, rmse, marker="o", label=label)
        axis.set(xlabel="Forecast horizon (ms)", ylabel="Position RMSE (mm)")
        axis.grid(alpha=0.2)
    axes[0].set_title("All held-out trajectories")
    axes[1].set_title("Held-out frequency: 2.5 Hz")
    axes[0].legend(fontsize=8, frameon=False)
    figure.tight_layout()
    save(figure, output / "history-forecast")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fit", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--closed-loop", type=Path)
    parser.add_argument("--history", type=Path)
    parser.add_argument("--candidate",
                        choices=("accel_ridge", "accel_mlp", "accel_timed",
                                 "dynamics", "dynamics_calibrated",
                                 "dynamics_timed", "dynamics_ridge"),
                        default="accel_ridge")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    offline(args.fit, args.output)
    if args.closed_loop:
        timeseries(args.closed_loop, args.output, args.candidate)
    if args.history:
        history_accuracy(args.history, args.output)


if __name__ == "__main__":
    main()
