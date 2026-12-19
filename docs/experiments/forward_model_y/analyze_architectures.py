#!/usr/bin/env python3
"""Score one session that holds every architecture, per condition.

closed_loop_analysis.py reads its group labels from a fixed table and quietly
drops any name it does not know, which has already turned one finished session
into a report of two groups. This reads the group names out of trials.csv
instead, so a session is scored for whatever it actually contains.

Everything is paired within the session. Each repeat runs every group once at
one shared phase slot, so repeat `r` of condition `c` is a matched set and the
difference between two groups inside it is the comparison. Means are reported
beside the paired difference against a chosen reference group, with a
bootstrap interval over repeats and the count of repeats each group won - the
count matters because one condition's spread is wider than most of the gaps
being compared.

The reference defaults to `deployed`, the feedforward that ships.

Usage:
    analyze_architectures.py <session dir> [--reference deployed]
                            [--metric position_rms_mm] [--samples 20000]
"""

import argparse
import csv
from pathlib import Path

import numpy as np

# Only for presentation. A group absent from this still gets scored, under its
# own name, which is the whole point of reading the names from the file.
LABELS = {
    "open_loop": "1 no compensation at all",
    "none": "3 feedback only",
    "deployed": "4 feedback + dynamics feedforward",
    "standalone_ridge": "5 feedback + ridge as the feedforward",
    "standalone_mlp": "5 feedback + MLP as the feedforward",
    "accel_timed": "6 feedback + dynamics + ridge residual",
    "accel_ridge": "6 feedback + dynamics + ridge residual",
    "accel_mlp": "6 feedback + dynamics + MLP residual",
}


def read(path):
    with Path(path).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def bootstrap(values, samples, seed=20261214):
    """Percentile interval of the mean, resampling whole repeats."""
    values = np.asarray(values, dtype=float)
    if len(values) < 2:
        return float("nan"), float("nan")
    rng = np.random.default_rng(seed)
    draws = rng.integers(0, len(values), size=(samples, len(values)))
    means = values[draws].mean(axis=1)
    return float(np.percentile(means, 2.5)), float(np.percentile(means, 97.5))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--reference", default="deployed")
    parser.add_argument("--metric", default="position_rms_mm")
    parser.add_argument("--samples", type=int, default=20000)
    args = parser.parse_args()

    rows = read(args.session / "trials.csv")
    if not rows:
        raise SystemExit("no trials")
    groups = sorted({r["group"] for r in rows})
    conditions = sorted({r["condition"] for r in rows})
    print("%d trials, %d conditions, %d groups: %s"
          % (len(rows), len(conditions), len(groups), ", ".join(groups)))
    if args.reference not in groups:
        raise SystemExit("reference %s is not in this session" % args.reference)

    # Every group must sit in every position equally often, or the comparison
    # carries the order with it. Checked rather than assumed: a frozen rotation
    # has silently voided a session here before.
    order = {}
    for row in rows:
        order.setdefault((row["condition"], int(row["repeat"])), []).append(row["group"])
    positions = {g: [0] * len(groups) for g in groups}
    for sequence in order.values():
        for index, group in enumerate(sequence):
            if index < len(groups):
                positions[group][index] += 1
    print("\norder balance (each group's count in each position):")
    for group in groups:
        print("  %-18s %s" % (group, positions[group]))

    value = {}
    for row in rows:
        try:
            value[(row["condition"], int(row["repeat"]), row["group"])] = float(row[args.metric])
        except (KeyError, ValueError):
            pass

    for condition in conditions:
        repeats = sorted({int(r["repeat"]) for r in rows if r["condition"] == condition})
        print("\n=== %s (%s, %d repeats) ===" % (condition, args.metric, len(repeats)))
        print("%-34s %9s %11s %9s %22s %8s"
              % ("group", "mean", "vs ref", "ratio", "95% CI of difference", "better"))
        base = [value.get((condition, r, args.reference)) for r in repeats]
        for group in groups:
            mine = [value.get((condition, r, group)) for r in repeats]
            pairs = [(a, b) for a, b in zip(mine, base)
                     if a is not None and b is not None]
            if not pairs:
                continue
            a = np.array([p[0] for p in pairs])
            b = np.array([p[1] for p in pairs])
            mean = float(a.mean())
            if group == args.reference:
                print("%-34s %9.4f %11s %9s %22s %8s"
                      % (LABELS.get(group, group)[:34], mean, "reference", "", "", ""))
                continue
            diff = a - b
            lo, hi = bootstrap(diff, args.samples)
            better = int(np.sum(diff < 0))
            resolved = "" if (lo < 0 < hi) else "  *"
            print("%-34s %9.4f %+11.4f %8.3fx  [%+8.4f,%+8.4f]%s %4d/%d"
                  % (LABELS.get(group, group)[:34], mean, float(diff.mean()),
                     mean / b.mean() if b.mean() else float("nan"),
                     lo, hi, resolved, better, len(diff)))
        print("  * = interval excludes zero")

    print("\nDisturbance actually delivered, per condition "
          "(it must not differ between groups):")
    for condition in conditions:
        travel = {}
        for row in rows:
            if row["condition"] == condition:
                travel.setdefault(row["group"], []).append(float(row["base_travel_mm"]))
        means = {g: sum(v) / len(v) for g, v in travel.items()}
        spread = (max(means.values()) - min(means.values())) / max(means.values()) * 100
        print("  %-22s %7.2f mm peak to peak, groups agree to %.2f %%"
              % (condition, sum(means.values()) / len(means), spread))
    print("ALL DONE")


if __name__ == "__main__":
    main()
