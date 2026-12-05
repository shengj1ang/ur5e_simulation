#!/usr/bin/env python3
"""Score the paired closed-loop trials and draw them.

Pairing is by (condition, repetition): within one repetition every group runs
the same disturbance back to back, so the pair is two trials that sit next to
each other in time with the same world target and the same start offset. The
baseline is `deployed`, the controller that ships; `none` is in the tables as
context for how large the whole feedforward effect is, not as a rival.

Five repetitions is few. Everything here is therefore reported per pair as well
as averaged, with the spread across pairs shown, and the count of pairs that
improved given beside the mean. A mean difference smaller than the spread is
reported as that and not as a win.

Outputs, in <out>:
  trial-summary.csv    one row per group and condition, pooled over repetitions
  paired.csv           one row per pair: both values, the difference, the ratio
  paired-summary.csv   per group and condition: mean difference, spread, wins
  figures/cl-timeseries.*  base disturbance over end-effector error
  figures/cl-paired.*      per-pair differences against the deployed controller
  figures/cl-conditions.*  RMS, P95, peak and orientation by condition
  figures/cl-phase.*       tool error against the measured phase of the input

--baseline moves what everything is paired against. `deployed` is the right
default - it is what ships, so it is the question "should this replace it?" -
but the phase groups ask a different question, and it needs a different
baseline. Whether removing the derivation's 12.5 ms lead helps the network is
`learned_centred` against `learned`, and a difference of two differences
against `deployed` would lose the pairing that makes either readable. Pairing
is by (condition, repetition) whatever the baseline, so the same five
back-to-back repetitions serve both.

Usage:  closed_loop_analysis.py <trials dir> [--out DIR] [--baseline GROUP]
"""

import argparse
import csv
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np                # noqa: E402

BASELINE = "deployed"
# The ceiling first, then what ships, then the variants, then the floor. Only
# the groups a session actually ran are drawn or tabulated, so this list covers
# the sessions before the phase groups existed as well.
ORDER = ("truth", "none", "deployed", "deployed_lead", "aligned",
         "learned", "learned_centred", "accel_ridge", "accel_mlp_original", "accel_mlp",
         "accel_mlp_wide", "accel_timed",
         "dynamics", "dynamics_calibrated", "dynamics_timed", "dynamics_ridge")
COLOUR = {"truth": "#2ca02c", "none": "#8c8c8c", "deployed": "#d62728",
          "deployed_lead": "#e377c2", "aligned": "#ff7f0e",
          "learned": "#1f77b4", "learned_centred": "#17becf",
          "accel_ridge": "#9467bd", "accel_mlp_original": "#6b7280",
          "accel_mlp": "#bc7b28", "accel_mlp_wide": "#46515c", "accel_timed": "#007c71",
          "dynamics": "#2f6f9f", "dynamics_calibrated": "#4f9ac8",
          "dynamics_timed": "#1b4f72", "dynamics_ridge": "#6f4f9f"}
LABEL = {"truth": "measured base acceleration",
         "none": "no feedforward",
         "deployed": "deployed 20.61 Hz / 0.25",
         "deployed_lead": "deployed, led 12.5 ms",
         "aligned": "deployed + refitted delay",
         "learned": "small network",
         "learned_centred": "network, centred difference",
         "accel_ridge": "direct acceleration, ridge residual",
         "accel_mlp_original": "direct acceleration, original MLP residual",
         "accel_mlp": "direct acceleration, MLP residual",
         "accel_mlp_wide": "direct acceleration, wider MLP residual",
         "accel_timed": "direct acceleration, time calibrated",
         "dynamics": "rigid-body model",
         "dynamics_calibrated": "rigid-body model, calibrated output",
         "dynamics_timed": "rigid-body model, time calibrated",
         "dynamics_ridge": "rigid-body model + ridge residual"}
METRICS = (("position_rms_mm", "tool position RMS", "mm"),
           ("position_p95_mm", "tool position P95", "mm"),
           ("position_peak_mm", "tool position peak", "mm"),
           ("orientation_rms_deg", "tool orientation RMS", "deg"))


def read_rows(path):
    with Path(path).open() as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for key, value in row.items():
            try:
                row[key] = float(value)
            except (TypeError, ValueError):
                pass
    return rows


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


def read_trace(path):
    with Path(path).open() as stream:
        reader = csv.reader(stream)
        header = next(reader)
        data = np.array([[float(v) for v in row] for row in reader], dtype=float)
    return header, data


def groups_present(trials):
    return [g for g in ORDER if any(t["group"] == g for t in trials)]


def summarise(trials, out):
    rows = []
    for condition in sorted({t["condition"] for t in trials}):
        for group in groups_present(trials):
            members = [t for t in trials if t["condition"] == condition
                       and t["group"] == group]
            if not members:
                continue
            row = dict(condition=condition, group=group,
                       seen=members[0]["seen"], trials=len(members))
            for field, _, _ in METRICS:
                values = np.array([m[field] for m in members], dtype=float)
                row[field + "_mean"] = float(values.mean())
                row[field + "_min"] = float(values.min())
                row[field + "_max"] = float(values.max())
            for band in ("1", "0.2", "0.1"):
                key = "recovery_%smm_s" % band
                if key in members[0]:
                    values = [m[key] for m in members
                              if isinstance(m[key], float)]
                    row["recovery_%smm_mean_s" % band] = (
                        float(np.mean(values)) if values else "")
                    row["recovery_%smm_reached" % band] = "%d/%d" % (
                        len(values), len(members))
            # The disturbance each group actually received, which has to be
            # comparable or none of the above means anything.
            base = np.array([m["base_velocity_rms"] for m in members], dtype=float)
            row["base_velocity_rms_mean"] = float(base.mean())
            row["base_travel_mm_mean"] = float(np.mean(
                [m["base_travel_mm"] for m in members]))
            # What this group's feedforward input actually was, against the
            # acceleration the base was really undergoing: amplitude ratio and
            # phase, positive meaning the input led. Present only for single
            # tones, and only for sessions recorded with the measurement.
            for field in ("input_gain", "input_phase_deg"):
                values = [m[field] for m in members
                          if isinstance(m.get(field), float)]
                row[field + "_mean"] = (
                    float(np.mean(values)) if values else "")
                row[field + "_spread"] = (
                    float(np.max(values) - np.min(values)) if values else "")
            rows.append(row)
    write_rows(out / "trial-summary.csv", rows)
    return rows


def pair(trials, out):
    index = {}
    for trial in trials:
        index.setdefault((trial["condition"], trial["repeat"]), {})[trial["group"]] = trial
    pairs = []
    for (condition, repeat), members in sorted(index.items()):
        if BASELINE not in members:
            continue
        base = members[BASELINE]
        for group, trial in members.items():
            if group == BASELINE:
                continue
            row = dict(condition=condition, repeat=repeat, group=group,
                       seen=trial["seen"], reference=BASELINE)
            for field, _, _ in METRICS:
                row[field] = trial[field]
                row[field + "_reference"] = base[field]
                row[field + "_difference"] = trial[field] - base[field]
                row[field + "_ratio"] = (trial[field] / base[field]
                                         if base[field] else float("nan"))
            row["base_velocity_rms"] = trial["base_velocity_rms"]
            row["base_velocity_rms_reference"] = base["base_velocity_rms"]
            pairs.append(row)
    write_rows(out / "paired.csv", pairs)

    summary = []
    for condition in sorted({p["condition"] for p in pairs}):
        for group in groups_present(trials):
            if group == BASELINE:
                continue
            members = [p for p in pairs if p["condition"] == condition
                       and p["group"] == group]
            if not members:
                continue
            row = dict(condition=condition, group=group,
                       seen=members[0]["seen"], pairs=len(members))
            for field, _, _ in METRICS:
                differences = np.array([m[field + "_difference"] for m in members])
                ratios = np.array([m[field + "_ratio"] for m in members])
                row[field + "_mean_difference"] = float(differences.mean())
                row[field + "_spread"] = float(differences.max() - differences.min())
                row[field + "_mean_ratio"] = float(ratios.mean())
                row[field + "_better"] = int(np.sum(differences < 0))
                row[field + "_worse"] = int(np.sum(differences > 0))
                # Mean beats spread only when the effect is bigger than how
                # much it moves from pair to pair.
                row[field + "_resolved"] = bool(
                    abs(differences.mean()) > differences.std(ddof=1)
                    if len(differences) > 1 else False)
            summary.append(row)
    write_rows(out / "paired-summary.csv", summary)
    return pairs, summary


def plot_phase(summary, out):
    """Tool error against the measured phase of each group's feedforward input.

    The one figure the phase groups are for. Every group is a point: where its
    published input sat in phase against the acceleration the base was really
    undergoing, and how still the tool was while it ran. If the points fall on
    a curve in phase, then what the input was computed from - a filtered
    command, a network, a measurement - is not what decided the outcome, and
    the two deliberately phase-shifted groups are there to make that readable
    rather than inferred: `deployed_lead` is the shipped input moved onto the
    network's phase, `learned_centred` is the network moved back off it.

    The dashed line is the feedforward switched off, which is where a bad
    enough input ends up.
    """
    rows = [r for r in summary if isinstance(r.get("input_phase_deg_mean"), float)]
    if not rows:
        return
    conditions = sorted({r["condition"] for r in rows})
    figure, axes = plt.subplots(1, len(conditions), squeeze=False,
                                figsize=(5.8 * len(conditions), 4.8))
    for axis, condition in zip(axes[0], conditions):
        here = [r for r in rows if r["condition"] == condition]
        off = [r for r in summary if r["condition"] == condition
               and r["group"] == "none"]
        if off:
            axis.axhline(off[0]["position_rms_mm_mean"], color="#8c8c8c",
                         linestyle="--", linewidth=1.1)
            # On the left, because the groups with the most lead sit on the
            # right and are the ones this line is being compared against.
            axis.annotate("feedforward off, %.3f mm"
                          % off[0]["position_rms_mm_mean"],
                          xy=(0.02, off[0]["position_rms_mm_mean"]),
                          xycoords=("axes fraction", "data"),
                          ha="left", va="bottom", fontsize=7, color="#6b6b6b")
        # Two of these points are meant to land on top of each other - that is
        # the result - so the labels are placed alternately above and below in
        # phase order rather than all above, where they would overprint exactly
        # where the figure is making its point.
        here = sorted(here, key=lambda r: r["input_phase_deg_mean"])
        low_x = min(r["input_phase_deg_mean"] for r in here)
        high_x = max(r["input_phase_deg_mean"] for r in here)
        span = (high_x - low_x) or 1.0
        for index, row in enumerate(here):
            group = row["group"]
            x = row["input_phase_deg_mean"]
            y = row["position_rms_mm_mean"]
            low = y - row["position_rms_mm_min"]
            high = row["position_rms_mm_max"] - y
            axis.errorbar([x], [y], yerr=[[low], [high]],
                          xerr=[[row["input_phase_deg_spread"] / 2.0]] * 2,
                          fmt="o", markersize=7, color=COLOUR[group],
                          capsize=2, elinewidth=0.9)
            above = index % 2 == 0
            align = "center"
            if (x - low_x) / span < 0.2:
                align = "left"
            elif (high_x - x) / span < 0.2:
                align = "right"
            axis.annotate(LABEL[group], xy=(x, y),
                          xytext=(0, 11 if above else -13),
                          textcoords="offset points", ha=align,
                          va="bottom" if above else "top",
                          fontsize=7.5, color=COLOUR[group])
        axis.axvline(0.0, color="black", linewidth=0.8, alpha=0.5)
        axis.set_title(condition, fontsize=9)
        axis.set_xlabel("phase of the published input against the base's real\n"
                        "acceleration, degrees (positive = the input leads)",
                        fontsize=8)
        axis.grid(alpha=0.25)
        axis.set_xlim(low_x - 0.3 * span, high_x + 0.3 * span)
        axis.margins(y=0.16)
    axes[0][0].set_ylabel("tool position RMS while shaken, mm\n"
                          "(mean of the repetitions, bars are their range)",
                          fontsize=8)
    figure.suptitle("When the input arrived, not what produced it", fontsize=10)
    # The bars are honest and wide, and they are not what the claim rests on:
    # the five repetitions differ from each other by more than the groups do,
    # which is exactly why every group runs inside each repetition and is
    # scored against its own partner there. Without this line the figure looks
    # like five overlapping blurs rather than a resolved result.
    figure.text(0.5, 0.012,
                "Bars are the plain range over the five repetitions. The "
                "repetitions differ from each other by more than the groups "
                "do, so the comparison is paired\nwithin a repetition - every "
                "group runs the same disturbance back to back - and those "
                "paired differences are in paired-summary.csv.",
                ha="center", fontsize=7, color="#555555")
    figure.tight_layout(rect=(0, 0.075, 1, 0.94))
    save(figure, out, "cl-phase")


def save(figure, out, stem):
    for suffix in ("png", "svg"):
        figure.savefig(Path(out) / ("%s.%s" % (stem, suffix)), dpi=150)
    plt.close(figure)
    print("  %s.png / .svg" % stem)


def plot_timeseries(root, trials, session, out, condition, repeat=0):
    """Base disturbance above, tool error below, on one time axis."""
    members = {t["group"]: t for t in trials
               if t["condition"] == condition and t["repeat"] == repeat}
    if not members:
        return
    reference = np.array(session["world_target"], dtype=float)
    figure, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True,
                                gridspec_kw=dict(height_ratios=(1, 1.6)))

    # Each trial carries its own absolute clock, so each gets its own anchor:
    # the instant its disturbance started. Anchoring them all to the first
    # trial's clock would lay the groups out end to end instead of on top of
    # each other, which is the whole point of the figure.
    drawn_base = False
    for group in groups_present(trials):
        trial = members.get(group)
        if trial is None:
            continue
        directory = Path(root) / "trials" / trial["trial"]
        _, base = read_trace(directory / "base.csv")
        _, tip = read_trace(directory / "ee.csv")
        anchor = base[0, 0] + session["pre_roll_s"]
        if not drawn_base:
            axes[0].plot(base[:, 0] - anchor, base[:, 4], color="black",
                         linewidth=1.1, label="measured base $v_y$")
            drawn_base = True
        error = 1000.0 * np.linalg.norm(tip[:, 1:4] - reference[:3], axis=1)
        axes[1].plot(tip[:, 0] - anchor, error, color=COLOUR[group],
                     linewidth=1.2, alpha=0.85,
                     label="%s  (RMS %.3f mm over the whole disturbance)"
                           % (LABEL[group], trial["position_rms_mm"]))

    duration = session["conditions"][condition]["duration"]
    # Forty cycles of four overlapping error traces is a solid band of ink. Show
    # the onset and the first couple of seconds, where the cycles are separable
    # and the groups can actually be told apart; the RMS in the legend is still
    # over the whole disturbance, and says so.
    span = (-1.0, min(duration, 2.5))
    for axis in axes:
        axis.axvline(0.0, color="#888888", linewidth=0.9, linestyle="--")
        axis.axvline(duration, color="#888888", linewidth=0.9, linestyle="--")
        axis.set_xlim(*span)
        axis.grid(alpha=0.25)
    axes[0].set_ylabel("base velocity  m/s", fontsize=8)
    axes[0].legend(fontsize=7, loc="upper right")
    axes[0].annotate("disturbance", (0.2, axes[0].get_ylim()[1] * 0.78),
                     fontsize=7, color="#555555")
    axes[1].set_ylabel("world-frame tool position error  mm", fontsize=8)
    axes[1].set_xlabel("time from the start of the disturbance  s", fontsize=8)
    axes[1].legend(fontsize=7, loc="upper right")
    figure.suptitle("%s, repetition %d — the same disturbance, the same target, "
                    "the same gains;\nthe only difference is what is published "
                    "on the base-acceleration topic.  Zoomed to the onset; the "
                    "RMS in the legend covers the whole disturbance."
                    % (condition, repeat), fontsize=9)
    figure.tight_layout(rect=(0, 0, 1, 0.93))
    save(figure, out, "cl-timeseries-%s" % condition)


def plot_paired(pairs, out):
    """Every pair's difference against whichever group is the baseline."""
    conditions = sorted({p["condition"] for p in pairs})
    rivals = [g for g in ORDER if g != BASELINE
              and any(p["group"] == g for p in pairs)]
    figure, axes = plt.subplots(1, len(conditions), figsize=(4.2 * len(conditions), 4.4),
                                squeeze=False, sharey=True)
    for axis, condition in zip(axes[0], conditions):
        for slot, group in enumerate(rivals):
            members = sorted([p for p in pairs if p["condition"] == condition
                              and p["group"] == group],
                             key=lambda p: p["repeat"])
            if not members:
                continue
            values = np.array([m["position_rms_mm_difference"] for m in members])
            x = slot + np.linspace(-0.18, 0.18, len(values))
            axis.plot(x, values, "o", color=COLOUR[group], markersize=5,
                      fillstyle="none")
            axis.plot([slot - 0.3, slot + 0.3], [values.mean()] * 2,
                      color=COLOUR[group], linewidth=2.2)
        axis.axhline(0.0, color="black", linewidth=1.0)
        axis.set_xticks(range(len(rivals)))
        axis.set_xticklabels([LABEL[g] for g in rivals], fontsize=7, rotation=12)
        axis.set_title(condition, fontsize=9)
        axis.grid(alpha=0.25, axis="y")
    axes[0][0].set_ylabel("tool position RMS minus %s  mm\n"
                          "(below zero is better)" % LABEL[BASELINE], fontsize=8)
    figure.suptitle("Every pair, against %s. One circle per repetition, the "
                    "bar is their mean." % LABEL[BASELINE], fontsize=9)
    figure.tight_layout(rect=(0, 0, 1, 0.93))
    save(figure, out, "cl-paired")


def plot_conditions(summary, out):
    conditions = sorted({r["condition"] for r in summary})
    present = [g for g in ORDER if any(r["group"] == g for r in summary)]
    figure, axes = plt.subplots(1, len(METRICS), figsize=(4.0 * len(METRICS), 4.4))
    positions = np.arange(len(conditions))
    width = 0.8 / max(len(present), 1)
    for axis, (field, title, unit) in zip(axes, METRICS):
        for slot, group in enumerate(present):
            lookup = {r["condition"]: r for r in summary if r["group"] == group}
            values = [lookup[c][field + "_mean"] if c in lookup else 0.0
                      for c in conditions]
            low = [lookup[c][field + "_mean"] - lookup[c][field + "_min"]
                   if c in lookup else 0.0 for c in conditions]
            high = [lookup[c][field + "_max"] - lookup[c][field + "_mean"]
                    if c in lookup else 0.0 for c in conditions]
            axis.bar(positions + slot * width, values, width,
                     yerr=[low, high], capsize=2, color=COLOUR[group],
                     label=LABEL[group], error_kw=dict(linewidth=0.8))
        axis.set_xticks(positions + 0.4 - width / 2)
        axis.set_xticklabels(conditions, fontsize=7, rotation=12)
        axis.set_ylabel("%s  %s" % (title, unit), fontsize=8)
        axis.grid(alpha=0.25, axis="y")
    handles, labels = axes[0].get_legend_handles_labels()
    figure.legend(handles, labels, fontsize=8, ncol=4, loc="lower center",
                  frameon=False)
    figure.suptitle("By condition, averaged over repetitions. The bars span the "
                    "best and worst repetition, which is how much a single "
                    "trial moves.", fontsize=9)
    figure.tight_layout(rect=(0, 0.1, 1, 0.93))
    save(figure, out, "cl-conditions")


def main():
    global BASELINE
    parser = argparse.ArgumentParser()
    parser.add_argument("root")
    parser.add_argument("--out", default="")
    parser.add_argument("--baseline", default="deployed", choices=list(ORDER),
                        help="the group everything is paired against")
    args = parser.parse_args()
    BASELINE = args.baseline

    root = Path(args.root)
    out = Path(args.out) if args.out else root / "analysis"
    (out / "figures").mkdir(parents=True, exist_ok=True)
    trials = read_rows(root / "trials.csv")
    assert any(t["group"] == BASELINE for t in trials), (
        "%s is not one of the groups in this session" % BASELINE)
    with (root / "session.json").open() as stream:
        session = json.load(stream)
    print("%d trials, %d conditions, groups %s"
          % (len(trials), len({t["condition"] for t in trials}),
             ", ".join(groups_present(trials))))

    # The comparison is only meaningful if every group was shaken the same.
    print("\ndisturbance actually received, per condition:")
    for condition in sorted({t["condition"] for t in trials}):
        members = [t for t in trials if t["condition"] == condition]
        rms = np.array([m["base_velocity_rms"] for m in members])
        print("  %-16s base velocity RMS %.5f to %.5f m/s  (spread %.2f %% of mean)"
              % (condition, rms.min(), rms.max(),
                 100 * (rms.max() - rms.min()) / rms.mean()))

    summary = summarise(trials, out)
    pairs, paired = pair(trials, out)

    print("\ntool position RMS, mm, mean over repetitions (range in brackets):")
    conditions = sorted({r["condition"] for r in summary})
    print("    %-30s %s" % ("group", "".join("%26s" % c for c in conditions)))
    for group in groups_present(trials):
        cells = []
        for condition in conditions:
            found = [r for r in summary if r["group"] == group
                     and r["condition"] == condition]
            cells.append("%26s" % ("%.3f  [%.3f %.3f]"
                                   % (found[0]["position_rms_mm_mean"],
                                      found[0]["position_rms_mm_min"],
                                      found[0]["position_rms_mm_max"]))
                         if found else "%26s" % "-")
        print("    %-30s %s" % (LABEL[group], "".join(cells)))

    # The point of the phase groups is that this table and the one above have
    # to be read together: a group that lost with a 20-degree lead on its input
    # has not been shown to be a bad predictor.
    if any(isinstance(r.get("input_gain_mean"), float) for r in summary):
        print("\nthe feedforward input each group actually published, against "
              "the base's measured acceleration:")
        print("    %-16s %-32s %22s %22s"
              % ("condition", "group", "amplitude, mean (spread)",
                 "phase, + = lead"))
        for row in summary:
            if not isinstance(row.get("input_gain_mean"), float):
                continue
            print("    %-16s %-32s %14.3f (%.3f) %12.1f deg (%.1f)"
                  % (row["condition"], LABEL[row["group"]],
                     row["input_gain_mean"], row["input_gain_spread"],
                     row["input_phase_deg_mean"], row["input_phase_deg_spread"]))

    print("\npaired against %s, position RMS:" % LABEL[BASELINE])
    print("    %-16s %-32s %10s %10s %8s %9s"
          % ("condition", "group", "mean diff", "spread", "better", "resolved"))
    for row in paired:
        print("    %-16s %-32s %+10.4f %10.4f %4d/%-3d %9s"
              % (row["condition"], LABEL[row["group"]],
                 row["position_rms_mm_mean_difference"],
                 row["position_rms_mm_spread"],
                 row["position_rms_mm_better"], row["pairs"],
                 "yes" if row["position_rms_mm_resolved"] else "no"))

    for condition in conditions:
        plot_timeseries(root, trials, session, out / "figures", condition)
    plot_paired(pairs, out / "figures")
    plot_conditions(summary, out / "figures")
    plot_phase(summary, out / "figures")
    print("\nwritten to %s" % out)
    print("ALL DONE")


if __name__ == "__main__":
    main()
