#!/usr/bin/env python3
"""Draw the explicit route's figures: the response it claims, and what it costs.

Three, in the order the argument runs:

  dynamics-frequency-response  the measured gain and phase from command to base
                               velocity, tone by tone, with the deployed fit and
                               the explicit model on the same axes. The gain
                               panel is where the two models disagree about the
                               plant; the phase panel is where the measurement's
                               own run-to-run spread sets the limit of what can
                               be concluded.
  dynamics-held-out            pooled acceleration RMSE on the held-out runs,
                               every model and every kind of holdout.
  dynamics-traces              the estimates against the measurement on a
                               held-out tone and a held-out sweep.

Usage:  python3 plot_dynamics.py FIT OUTPUT [--closed-loop DIR]
"""

import argparse
import json
from pathlib import Path

import numpy as np

from plot_acceleration import COLOURS, LABELS, plt, read_csv, save

MODELS = ("deployed", "filtered_second_order", "accel_ridge", "accel_mlp",
          "accel_timed", "dynamics_plant", "dynamics", "dynamics_calibrated",
          "dynamics_ridge")


def curve(frequencies, resonance_hz, damping, delay_s):
    """The second-order velocity response, with a transport delay."""
    s = 2j * np.pi * np.asarray(frequencies, dtype=float)
    omega = 2.0 * np.pi * resonance_hz
    return (omega ** 2 / (s * s + 2 * damping * omega * s + omega ** 2)
            * np.exp(-s * delay_s))


def frequency_response(fit, output):
    rows = read_csv(fit / "dynamics-frequency-response.csv")
    with (fit / "model_dynamics.json").open(encoding="utf-8") as stream:
        model = json.load(stream)
    frequency = np.array([float(row["frequency_hz"]) for row in rows])
    smooth = np.linspace(0.3, 9.0, 400)
    explicit = curve(smooth, model["resonance_hz"], model["damping"],
                     model["delay_samples"] / model["rate_hz"])
    deployed = curve(smooth, 20.61, 0.25, 0.0)

    figure, (gain, phase) = plt.subplots(1, 2, figsize=(11.6, 4.1))
    for axis, values, label in (
            (gain, np.abs(explicit), "gain"), (phase, np.degrees(np.angle(explicit)), "phase")):
        axis.plot(smooth, values, color=COLOURS["dynamics"], linewidth=1.6,
                  label="Rigid-body model: %.2f Hz, damping %.3f, %+.1f ms"
                  % (model["resonance_hz"], model["damping"],
                     1000.0 * model["delay_samples"] / model["rate_hz"]))
    gain.plot(smooth, np.abs(deployed), color=COLOURS["deployed"], linewidth=1.4,
              linestyle="--", label="Deployed fit: 20.61 Hz, damping 0.25")
    phase.plot(smooth, np.degrees(np.angle(deployed)), color=COLOURS["deployed"],
               linewidth=1.4, linestyle="--", label="Deployed fit: 20.61 Hz, damping 0.25")
    for split, marker in (("train", "o"), ("val", "s"), ("test", "^")):
        members = [row for row in rows if row["split"] == split]
        if not members:
            continue
        gain.scatter([float(row["frequency_hz"]) for row in members],
                     [float(row["measured_gain"]) for row in members],
                     s=26, marker=marker, color="#222222", zorder=3,
                     label="Measured (%s runs)" % split)
        phase.scatter([float(row["frequency_hz"]) for row in members],
                      [float(row["measured_phase_deg"]) for row in members],
                      s=26, marker=marker, color="#222222", zorder=3,
                      label="Measured (%s runs)" % split)
    gain.set(xlabel="Tone frequency (Hz)", ylabel="Base velocity / commanded velocity",
             title="Gain: the amplitude the base actually reaches")
    phase.set(xlabel="Tone frequency (Hz)", ylabel="Phase (deg)",
              title="Phase: lag from command to motion")
    for axis in (gain, phase):
        axis.grid(alpha=0.2)
        axis.set_xlim(0.0, 9.0)
    gain.legend(frameon=False, fontsize=8, loc="upper left")
    figure.suptitle("Command to base velocity, %d tone runs" % len(frequency), fontsize=11)
    figure.tight_layout(rect=(0, 0, 1, 0.94))
    save(figure, output / "dynamics-frequency-response")


def held_out(fit, output):
    scores = [row for row in read_csv(fit / "dynamics-errors.csv")
              if row["split"] == "test"]
    holdouts = list(dict.fromkeys(row["holdout"] for row in scores))
    present = [name for name in MODELS if any(row["model"] == name for row in scores)]

    def weighted(rows):
        if not rows:
            return np.nan
        return np.sqrt(np.average([float(row["rmse"]) ** 2 for row in rows],
                                  weights=[int(row["samples"]) for row in rows]))

    figure, (overall, held) = plt.subplots(1, 2, figsize=(13, 4.4),
                                           gridspec_kw={"width_ratios": [0.9, 1.5]})
    for index, name in enumerate(present):
        members = [row for row in scores if row["model"] == name]
        total = weighted(members)
        overall.barh(index, total, color=COLOURS[name])
        overall.text(total, index, " %.4f" % total, va="center", fontsize=8)
        held.scatter(range(len(holdouts)),
                     [weighted([row for row in members if row["holdout"] == key])
                      for key in holdouts],
                     color=COLOURS[name], label=LABELS[name], s=31)
    overall.set_yticks(list(range(len(present))))
    overall.set_yticklabels([LABELS[name] for name in present], fontsize=9)
    overall.invert_yaxis()
    overall.set(xlabel="Acceleration RMSE (m/s²)", title="All held-out runs")
    held.set_xticks(list(range(len(holdouts))))
    held.set_xticklabels([name.replace("_", " ") or "none" for name in holdouts],
                         rotation=24, ha="right")
    held.set(ylabel="Acceleration RMSE (m/s²)", yscale="log",
             title="By kind of holdout")
    for axis in (overall, held):
        axis.grid(axis="y", alpha=0.2)
    held.legend(frameon=False, fontsize=8, loc="best")
    figure.tight_layout()
    save(figure, output / "dynamics-held-out")


def traces(fit, output):
    path = fit / "dynamics-traces.csv"
    if not path.exists():
        return
    rows = read_csv(path)
    runs = list(dict.fromkeys(row["run"] for row in rows))
    figure, axes = plt.subplots(len(runs), 1, figsize=(10.6, 3.1 * len(runs)),
                               squeeze=False)
    for axis, run in zip(axes[:, 0], runs):
        members = [row for row in rows if row["run"] == run]
        time = np.array([float(row["t"]) for row in members])
        axis.plot(time, [float(row["measured"]) for row in members], color="#555555",
                  linewidth=1.8, alpha=0.7, label="Measured base acceleration")
        for name in MODELS:
            if name not in members[0]:
                continue
            axis.plot(time, [float(row[name]) for row in members],
                      color=COLOURS[name], linewidth=1.0, label=LABELS[name])
        axis.set(title="%s (holdout: %s)" % (run, members[0]["holdout"] or "none"),
                 ylabel="Acceleration (m/s²)")
        axis.grid(alpha=0.2)
    axes[-1, 0].set_xlabel("Seconds after the command starts")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    figure.legend(handles, labels, frameon=False, fontsize=8, loc="upper center",
                  ncol=min(len(labels), 5))
    figure.tight_layout(rect=(0, 0, 1, 0.93))
    save(figure, output / "dynamics-traces")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("fit", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    frequency_response(args.fit, args.output)
    held_out(args.fit, args.output)
    traces(args.fit, args.output)


if __name__ == "__main__":
    main()
