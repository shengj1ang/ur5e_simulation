#!/usr/bin/env python3
"""The offline-prediction deliverables, as PNG and as editable SVG.

docs/FORWARD_MODEL.zh-CN.md asks for four things from this stage, and each one
answers a different question:

  acceptance.*          command against measurement on one run, which says the
                        two records are lined up and the axis did what it was
                        told.
  frequency-response.*  gain and phase per tone against the deployed
                        second-order model and against the archived
                        measurement, which says whether the existing
                        identification reproduces.
  loss.*                training and validation loss per epoch, with the
                        checkpoint that was kept, which says whether the
                        networks converged and where they started overfitting.
  overlay-*.*           measured against every model on one holdout run, each
                        prediction drawn at the instant it is about, which says
                        whether a prediction is any good to look at.
  horizon.*             RMSE against prediction horizon per model and task,
                        which says how far ahead each approach is worth using.

Every figure is written twice, .png to look at and .svg to edit, and every
figure's numbers come from a CSV written beside it by train.py or evaluate.py.

Usage:  plots.py <collection dir> <training dir> [--out DIR]
"""

import argparse
import csv
import json
from pathlib import Path
import pickle
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np                # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dataset      # noqa: E402
import scoring      # noqa: E402

# The measurement is always black. A history-only model and its command-using
# counterpart must never share a style: they both appear in the known-command
# panel, where telling them apart is the whole point, so the history-only ones
# are the lighter shade and dashed.
STYLE = {
    "measured": dict(color="black", linewidth=1.8, zorder=10),
    "stationary": dict(color="#b0b0b0", linewidth=0.9, linestyle=":"),
    "const_velocity": dict(color="#9467bd", linewidth=1.0, linestyle=":"),
    "linear_ar": dict(color="#74c476", linewidth=1.1, linestyle="--"),
    "linear_arx": dict(color="#176d3a", linewidth=1.3),
    "mlp_nar": dict(color="#6baed6", linewidth=1.3, linestyle="--"),
    "mlp_narx": dict(color="#08519c", linewidth=1.5),
    "second_order_deployed": dict(color="#d62728", linewidth=1.3),
    "second_order_deployed_aligned": dict(color="#ff7f0e", linewidth=1.2),
    "second_order_deployed_anchored": dict(color="#e377c2", linewidth=1.1,
                                           linestyle="-."),
    "second_order_refit": dict(color="#8c564b", linewidth=1.2, linestyle="-."),
    "second_order_refit_anchored": dict(color="#bcbd22", linewidth=1.1,
                                        linestyle=(0, (3, 1, 1, 1, 1, 1))),
}


# The overlay figure is for reading, not for completeness: the plan asks it to
# carry the measurement, a simple baseline, the explicit model and the small
# network. Every model is still in the error tables.
OVERLAY = dict(
    history=("const_velocity", "linear_ar", "mlp_nar"),
    command=("const_velocity", "second_order_deployed",
             "second_order_deployed_aligned", "linear_arx", "mlp_narx"))


def style(name):
    return dict(STYLE.get(name, dict(linewidth=1.0)))


def save(figure, out, stem):
    # No tight_layout here: every caller has already run it with the `rect` it
    # needs to reserve room for a suptitle or a figure legend, and running it
    # again without that rect silently throws the reservation away.
    for suffix in ("png", "svg"):
        figure.savefig(Path(out) / ("%s.%s" % (stem, suffix)), dpi=150)
    plt.close(figure)
    print("  %s.png / .svg" % stem)


def read_rows(path):
    path = Path(path)
    if not path.exists():
        return []
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for key, value in row.items():
            try:
                row[key] = float(value)
            except (TypeError, ValueError):
                pass
    return rows


def find(runs, name):
    for run in runs:
        if run["run"] == name:
            return run
    return None


def plot_acceptance(runs, out):
    """Command against measurement, and the alignment that underlies it all."""
    picks = [name for name in ("017_single_train", "010_step_hold_train",
                               "040_reversal_train")
             if find(runs, name) is not None]
    picks = picks or [runs[1]["run"]]
    figure, axes = plt.subplots(len(picks), 2, figsize=(11, 2.6 * len(picks)),
                               squeeze=False)
    for row, name in enumerate(picks):
        run = find(runs, name)
        left, right = axes[row]
        left.plot(run["t"], run["u"], color="#1f77b4", linewidth=1.0,
                  label="commanded $v_y$")
        left.plot(run["t"], run["vy"], color="black", linewidth=1.0,
                  label="measured $v_y$")
        left.set_ylabel("%s\nvelocity  m/s" % name, fontsize=8)
        left.axvline(0.0, color="#cccccc", linewidth=0.8)
        left.grid(alpha=0.25)
        if row == 0:
            left.legend(fontsize=7, loc="upper right")
            left.set_title("command and measured base velocity", fontsize=9)
        residual = run["vy"] - run["u"]
        right.plot(run["t"], 1000 * residual, color="#d62728", linewidth=0.8)
        right.set_ylabel("measured - commanded\nmm/s", fontsize=8)
        right.grid(alpha=0.25)
        if row == 0:
            right.set_title("what a pure command-equals-velocity model misses",
                            fontsize=9)
        if row == len(picks) - 1:
            left.set_xlabel("time since the first commanded sample  s", fontsize=8)
            right.set_xlabel("time since the first commanded sample  s", fontsize=8)
    figure.suptitle("Acceptance: the two records line up and the axis followed",
                    fontsize=10)
    figure.tight_layout(rect=(0, 0, 1, 0.96))
    save(figure, out, "acceptance")


def plot_frequency_response(training, out):
    rows = read_rows(Path(training) / "frequency-response.csv")
    if not rows:
        return
    figure, axes = plt.subplots(1, 2, figsize=(10, 3.6))
    for axis, (field, model_field, archive_field, label) in zip(axes, (
            ("measured_gain", "deployed_gain", "archive_gain",
             "gain  measured $v_y$ / commanded $v_y$"),
            ("measured_phase_deg", "deployed_phase_deg", "archive_phase_deg",
             "phase  deg (negative = base lags)"))):
        for peak, marker in (("high", "o"), ("low", "s")):
            chosen = [r for r in rows
                      if (r["command_peak"] > 0.12) == (peak == "high")]
            if chosen:
                axis.plot([r["frequency_hz"] for r in chosen],
                          [r[field] for r in chosen], marker, color="black",
                          markersize=5, fillstyle="full" if peak == "high" else "none",
                          label="measured, %s amplitude" % peak)
        ordered = sorted(rows, key=lambda r: r["frequency_hz"])
        axis.plot([r["frequency_hz"] for r in ordered],
                  [r[model_field] for r in ordered], "-", color="#d62728",
                  linewidth=1.3, label="deployed 20.61 Hz / 0.25")
        # Tones the archive does not cover carry an empty cell, not a missing
        # key: the CSV has one header for every row. Letting "" through turns
        # the whole axis categorical and silently ruins the plot.
        archived = [r for r in ordered
                    if isinstance(r.get(archive_field), float)]
        if archived:
            axis.plot([r["frequency_hz"] for r in archived],
                      [r[archive_field] for r in archived], "x", color="#1f77b4",
                      markersize=6, label="archived measurement")
        axis.set_xlabel("frequency  Hz", fontsize=8)
        axis.set_ylabel(label, fontsize=8)
        axis.grid(alpha=0.25)
        axis.legend(fontsize=7)
    figure.suptitle("Reproducing the existing Y-axis velocity-loop "
                    "identification", fontsize=10)
    figure.tight_layout(rect=(0, 0, 1, 0.94))
    save(figure, out, "frequency-response")


def plot_loss(training, out):
    rows = read_rows(Path(training) / "loss-history.csv")
    if not rows:
        return
    names = sorted({row["model"] for row in rows})
    figure, axes = plt.subplots(1, len(names), figsize=(5.2 * len(names), 3.8),
                               squeeze=False)
    with (Path(training) / "training.json").open() as stream:
        meta = json.load(stream)
    for axis, name in zip(axes[0], names):
        seeds = sorted({row["seed"] for row in rows if row["model"] == name})
        for seed in seeds:
            history = [r for r in rows if r["model"] == name and r["seed"] == seed]
            history.sort(key=lambda r: r["epoch"])
            epochs = [r["epoch"] for r in history]
            alpha = 0.45 if len(seeds) > 1 else 1.0
            axis.plot(epochs, [r["train_loss"] for r in history],
                      color="#1f77b4", alpha=alpha, linewidth=1.0,
                      label="training" if seed == seeds[0] else None)
            if "val_loss" in history[0]:
                validation = [r["val_loss"] for r in history]
                axis.plot(epochs, validation, color="#d62728", alpha=alpha,
                          linewidth=1.0,
                          label="validation" if seed == seeds[0] else None)
                best = int(np.argmin(validation))
                axis.plot([epochs[best]], [validation[best]], "o",
                          color="#d62728", markersize=5, fillstyle="none")
                if seed == seeds[0]:
                    axis.annotate("checkpoint kept", (epochs[best], validation[best]),
                                  textcoords="offset points", xytext=(6, 8),
                                  fontsize=7, color="#d62728")
        axis.set_yscale("log")
        axis.set_xlabel("epoch", fontsize=8)
        axis.set_ylabel("mean squared error, standardised targets", fontsize=8)
        axis.set_title("%s  (%d seeds, window %s s)"
                       % (name, len(seeds),
                          meta["chosen_window"].get(name, "?")), fontsize=9)
        axis.grid(alpha=0.25, which="both")
        axis.legend(fontsize=7)
    figure.suptitle("Training and validation loss, one line per seed.\n"
                    "One loss covers both quantities and all four horizons: "
                    "every target is standardised by its training standard\n"
                    "deviation first, so none is weighted above another. The "
                    "kept checkpoint is the validation minimum.", fontsize=8.5)
    figure.tight_layout(rect=(0, 0, 1, 0.86))
    save(figure, out, "loss")


def plot_overlay(runs, fitted, out, run_name, horizon_index=-1, window=None,
                 stem=None, note=""):
    """Measured against every model on one run, drawn at the target instant."""
    run = find(runs, run_name)
    if run is None:
        return
    index = dataset.scored_index(run)
    if index is None:
        return
    horizon = dataset.HORIZONS[horizon_index]
    horizon_ms = 1000 * horizon / dataset.RATE
    truth, _ = dataset.targets(run, index)
    target_time = run["t"][index + horizon]

    if window:
        keep = (target_time >= window[0]) & (target_time <= window[1])
    else:
        keep = np.ones(len(index), dtype=bool)

    tasks = ("history", "command")
    # Three rows, because on the known-command side every prediction lies on
    # top of the measurement at this scale. Without the error row the panel
    # looks empty and says nothing about which model is closest.
    figure, axes = plt.subplots(3, 2, figsize=(12, 8), sharex=True)
    handles = {}
    for column, task in enumerate(tasks):
        wanted = OVERLAY[task]
        members = sorted([m for m in fitted if m.name in wanted],
                         key=lambda m: wanted.index(m.name))
        label = "history only" if task == "history" else "known command"
        measured = dict(position=1000.0 * run["y"][index + horizon],
                        velocity=run["vy"][index + horizon])
        predictions = {}
        for model in members:
            prediction = model.predict(run, index)
            predictions[model.name] = dict(
                position=1000.0 * (run["y"][index]
                                   + prediction[:, 2 * horizon_index]),
                velocity=prediction[:, 2 * horizon_index + 1])

        for row, (quantity, unit) in enumerate(
                (("position", "mm"), ("velocity", "m/s"))):
            axis = axes[row][column]
            line, = axis.plot(target_time[keep], measured[quantity][keep],
                              label="measured", **STYLE["measured"])
            handles.setdefault("measured", line)
            for model in members:
                values = predictions[model.name][quantity]
                line, = axis.plot(target_time[keep], values[keep],
                                  label=model.name, **style(model.name))
                handles.setdefault(model.name, line)
            axis.set_ylabel("%s  %s" % (quantity, unit), fontsize=8)
            axis.grid(alpha=0.25)
            if row == 0:
                axis.set_title("%s,  %g ms ahead" % (label, horizon_ms), fontsize=9)

        axis = axes[2][column]
        for model in members:
            error = predictions[model.name]["position"] - measured["position"]
            rms = np.sqrt(np.mean(error[keep] ** 2))
            axis.plot(target_time[keep], error[keep],
                      label="%s  (%.3g mm)" % (model.name, rms),
                      **style(model.name))
        axis.axhline(0.0, color="black", linewidth=0.8)
        axis.set_ylabel("position error  mm", fontsize=8)
        axis.set_xlabel("time of the instant predicted  s", fontsize=8)
        axis.annotate("RMS over the span shown, not the whole run",
                      (0.01, 0.03), xycoords="axes fraction", fontsize=6.5,
                      color="#555555")
        # The error spans three decades across models and changes sign, so a
        # symmetric log scale is the only one that shows all of them. The
        # keyword was renamed in matplotlib 3.3; the VM still has 3.1.
        try:
            axis.set_yscale("symlog", linthresh=0.1)
        except (ValueError, TypeError):
            axis.set_yscale("symlog", linthreshy=0.1)
        axis.grid(alpha=0.25, which="both")
        axis.legend(fontsize=6.5, loc="upper right", ncol=2, framealpha=0.85)

    figure.legend(list(handles.values()), list(handles), fontsize=7.5, ncol=4,
                  loc="lower center", frameon=False)
    title = "%s  (%s%s holdout)" % (run_name, run["family"],
                                    ", " + run["holdout"] if run["holdout"] else "")
    figure.suptitle("%s%s\neach curve is plotted at the instant it predicts, "
                    "%g ms after the information it used. The bottom row is the "
                    "same thing as an error, on a symmetric log scale."
                    % (title, note, horizon_ms), fontsize=9)
    figure.tight_layout(rect=(0, 0.07, 1, 0.93))
    save(figure, out, stem or ("overlay-%s" % run_name))


def plot_horizon(training, out):
    rows = []
    for task in ("history", "command"):
        for row in read_rows(Path(training) / ("errors-by-horizon-%s.csv" % task)):
            row["task"] = task
            rows.append(row)
    if not rows:
        return
    figure, axes = plt.subplots(2, 2, figsize=(11, 6.5))
    for column, task in enumerate(("history", "command")):
        label = "history only" if task == "history" else "known command"
        subset = [r for r in rows if r["task"] == task]
        for row, (field, unit) in enumerate((("dy_rmse_mm", "mm"),
                                             ("vy_rmse", "m/s"))):
            axis = axes[row][column]
            for name in sorted({r["model"] for r in subset}):
                members = sorted([r for r in subset if r["model"] == name],
                                 key=lambda r: r["horizon_ms"])
                axis.plot([r["horizon_ms"] for r in members],
                          [r[field] for r in members], marker="o", markersize=4,
                          label=name, **style(name))
            axis.set_yscale("log")
            axis.set_xlabel("prediction horizon  ms", fontsize=8)
            axis.set_ylabel("%s RMSE  %s"
                            % ("position" if row == 0 else "velocity", unit),
                            fontsize=8)
            axis.set_xticks([r["horizon_ms"] for r in members])
            axis.grid(alpha=0.25, which="both")
            if row == 0:
                axis.set_title(label, fontsize=9)
    # One legend for the whole figure, outside the axes: eleven entries inside
    # a log panel cover exactly the curves they are labelling.
    handles, labels = axes[0][1].get_legend_handles_labels()
    figure.legend(handles, labels, fontsize=7.5, ncol=4, loc="lower center",
                  frameon=False)
    figure.suptitle("Error against prediction horizon, pooled over every test "
                    "run. The two tasks are scored separately; a model that "
                    "does not read\nthe command appears in both panels, "
                    "dashed and in the lighter shade.", fontsize=9)
    figure.tight_layout(rect=(0, 0.14, 1, 0.92))
    save(figure, out, "horizon")


def plot_holdouts(training, out):
    """Per-holdout bars, so a win that only happens in one place is visible."""
    rows = []
    for task in ("history", "command"):
        for row in read_rows(Path(training) / ("errors-by-holdout-%s.csv" % task)):
            row["task"] = task
            rows.append(row)
    if not rows:
        return
    longest = max(r["horizon_ms"] for r in rows)
    figure, axes = plt.subplots(1, 2, figsize=(12, 5.0))
    for axis, task in zip(axes, ("history", "command")):
        subset = [r for r in rows if r["task"] == task
                  and r["horizon_ms"] == longest]
        holdouts = sorted({r["holdout"] for r in subset})
        names = sorted({r["model"] for r in subset})
        positions = np.arange(len(holdouts))
        width = 0.8 / max(len(names), 1)
        for slot, name in enumerate(names):
            lookup = {r["holdout"]: r["dy_rmse_mm"] for r in subset
                      if r["model"] == name}
            axis.bar(positions + slot * width, [lookup.get(h, 0) for h in holdouts],
                     width, label=name, color=style(name).get("color", "#777777"))
        axis.set_xticks(positions + 0.4 - width / 2)
        axis.set_xticklabels(holdouts, fontsize=8)
        axis.set_yscale("log")
        axis.set_ylabel("position RMSE at %g ms  mm" % longest, fontsize=8)
        axis.set_title("history only" if task == "history" else "known command",
                       fontsize=9)
        axis.grid(alpha=0.25, axis="y", which="both")
    handles, labels = axes[1].get_legend_handles_labels()
    figure.legend(handles, labels, fontsize=7.5, ncol=4, loc="lower center",
                  frameon=False)
    figure.suptitle("Error by kind of holdout. `repeat` is a condition that is "
                    "in training, driven again: it is the run-to-run floor, not "
                    "a generalisation gap.", fontsize=9)
    figure.tight_layout(rect=(0, 0.16, 1, 0.93))
    save(figure, out, "holdouts")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("collection")
    parser.add_argument("training")
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    out = Path(args.out or (Path(args.training) / "figures"))
    out.mkdir(parents=True, exist_ok=True)
    runs = dataset.load(args.collection)
    with (Path(args.training) / "models.pickle").open("rb") as stream:
        fitted = pickle.load(stream)["models"]

    print("figures in %s" % out)
    plot_acceptance(runs, out)
    plot_frequency_response(args.training, out)
    plot_loss(args.training, out)
    plot_horizon(args.training, out)
    plot_holdouts(args.training, out)

    # Overlays: a periodic holdout, a swept one, a reversal, and whichever run
    # the models actually do worst on, so the set is not quietly flattering.
    # Windows chosen so the individual cycles are resolvable: a whole 12 second
    # multisine at 8 Hz is a solid band of ink and says nothing.
    wanted = [("049_multisine_test", (2.0, 7.0), "a periodic multisine, new seed"),
              ("051_chirp_test", (2.0, 9.0), "a sweep, a whole family held out"),
              ("055_segmented_test", None, "a rhythm change mid-run"),
              ("035_single_test", (1.5, 4.5), "the 2.5 Hz frequency holdout")]
    for name, window, note in wanted:
        plot_overlay(runs, fitted, out, name, window=window, note="  -  " + note)

    worst = read_rows(Path(args.training) / "worst-cases-command.csv")
    longest = max((r["horizon_ms"] for r in worst), default=None)
    if longest is not None:
        hardest = max([r for r in worst if r["horizon_ms"] == longest],
                      key=lambda r: r["dy_rmse_mm"])
        plot_overlay(runs, fitted, out, hardest["run"],
                     stem="overlay-worst-%s" % hardest["run"],
                     note="  -  the worst test run for any command-using model")
    print("ALL DONE")


if __name__ == "__main__":
    main()
