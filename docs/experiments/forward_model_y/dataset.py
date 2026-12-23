#!/usr/bin/env python3
"""Turn the recorded runs into aligned arrays, then into windows and targets.

Collection writes raw streams at their own rates; everything that could be got
wrong about lining them up is here, where it can be fixed without re-running
Gazebo.

Alignment. Each run is resampled onto a uniform grid at `RATE`, running from
the start of the pre-roll to the end of the post-roll, with t = 0 at the first
commanded sample. The command is held, not interpolated: the controller holds
the last value it was given until the next one arrives, so a zero-order hold is
what actually reached the axis. The measurements are interpolated linearly.
Both streams are on the same `/clock`, so no clock offset is estimated; the
7 ms from publishing a command to the base moving is a property of the plant
and the controller update, measured once per session into session.json, and is
left in the data for the models to find rather than removed by shifting.

Features. The state the models see is the recent motion of the base, expressed
so that it cannot encode where in the run it is:

    position   y[k-j] - y[k]   for each history lag j  (lag 0 omitted: zero)
    velocity   vy[k-j]         for each history lag j

The lags are `taps` points spread evenly over a history window of `window`
seconds. Spreading rather than taking every sample keeps the input width fixed
while the window length varies, so that comparing 0.25, 0.5, 1 and 2 second
windows compares the span of history and not the number of parameters.

With commands visible, two more blocks are added: the past commands at the same
lags, and the future commands at `FUTURE_TAPS` ahead. Nothing about the
*trajectory* is ever fed in - not the frequency, not the amplitude, not the
waveform family, not the run id. Those are in the manifest for scoring and
traceability only; feeding them in would tell the model which trajectory it is
on instead of making it read the motion.

The arm's configuration is a different kind of thing and `ARM_INPUTS` can add
it. It is not a label of the trajectory: it is a property of the plant that
changes what the same command does, and on a real arm it is known at every
instant from the encoders. Where the pose is held constant through a whole
collection, as the single-pose catalogue holds it, these columns are constant
and carry nothing; that is exactly why the pose study exists.

Targets. For each horizon h, the position *increment* and the velocity:

    y[k+h] - y[k]     and     vy[k+h]

Increments rather than absolute position, so a model cannot score well by
learning where the axis tends to sit.

Scoring region. Every model is scored on the same sample indices: those with a
full `LONGEST_WINDOW` of history behind them and the longest horizon ahead.
A 0.25 s window could be evaluated closer to the edges of a run, but then the
window lengths would be compared on different samples.

Splits are by complete run, as the manifest assigns them. Normalisation
statistics come from the training runs only.
"""

import csv
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arm_state  # noqa: E402

# The analysis grid: everything the models see and are scored on is on this
# grid, whatever rate the raw streams were recorded at. 50 Hz is the rate the
# arm's own state comes back at, so it is the rate a model could actually be
# fed on the real rig; the ground truth is still recorded finer and is
# interpolated down to this grid by align().
RATE = 50.0

# The horizons have to be whole numbers of grid steps, or the label on a column
# is not what the column measures. At 50 Hz the step is 20 ms, so 25 ms and
# 50 ms are not available: asking for them would silently give 20 ms and 40 ms
# under the old names. They are named for what they are instead.
HORIZONS_MS = (20, 40, 100, 200)
HORIZONS = tuple(int(round(ms / 1000.0 * RATE)) for ms in HORIZONS_MS)
assert all(abs(h * 1000.0 / RATE - ms) < 1e-9
           for h, ms in zip(HORIZONS, HORIZONS_MS)), (
    "a horizon is not a whole number of %g Hz steps" % RATE)
WINDOWS_S = (0.25, 0.5, 1.0, 2.0)
LONGEST_WINDOW = max(WINDOWS_S)
DEFAULT_WINDOW = 1.0
DEFAULT_TAPS = 25
# Where the known future command is sampled, in grid steps ahead. Dense near
# the present, thinning out towards the longest horizon, which at 50 Hz is ten
# steps rather than forty.
FUTURE_TAPS = (1, 2, 3, 4, 5, 6, 8, 10)
assert max(FUTURE_TAPS) <= max(HORIZONS), (
    "a future command tap reaches past the longest horizon")
ARM_JOINTS = 6

# What a model may be told about the arm, on top of the base motion.
#
#   none         the arm is not mentioned. What every single-pose result used.
#   joints       the six joint positions of the pose this run was driven at,
#                from arm_poses.csv: one constant row per pose.
#   physical     the pose expressed as the deployed feedforward expresses it -
#                where the chain's mass sits and what a unit of base
#                acceleration along y costs in joint torque. See arm_state.py.
#   joints_live  the six joint positions *as measured at sample k*.
#
# `joints` and `joints_live` differ by less than a milliradian, and the
# difference is not nothing: the servos deflect under the base's acceleration,
# so the measured angles are a faint accelerometer. A model given them can read
# the disturbance instead of reading the configuration, which would flatter it
# for a reason that has nothing to do with knowing the pose. `joints` is the
# clean question and is what the comparison runs; `joints_live` is kept because
# on a real arm that deflection is real information rather than a confound.
ARM_INPUTS = ("none", "joints", "physical", "joints_live")


def read_csv(path):
    with Path(path).open() as stream:
        reader = csv.reader(stream)
        fields = next(reader)
        rows = [[float(value) for value in row] for row in reader]
    return fields, np.array(rows, dtype=float) if rows else np.zeros((0, len(fields)))


def read_arm_poses(root):
    """arm_poses.csv as pose -> row, or {} if the session did not write one."""
    path = Path(root) / "arm_poses.csv"
    if not path.exists():
        return {}
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    table = {}
    for row in rows:
        entry = {}
        for key, value in row.items():
            try:
                entry[key] = float(value)
            except (TypeError, ValueError):
                entry[key] = value
        table[row["pose"]] = entry
    return table


def read_manifest(root):
    with (Path(root) / "runs.csv").open() as stream:
        runs = list(csv.DictReader(stream))
    for run in runs:
        run["parameters"] = json.loads(run["parameters"])
        for key, value in run.items():
            if key == "parameters":
                continue
            try:
                run[key] = float(value)
            except (TypeError, ValueError):
                pass
    return runs


def hold(t, times, values):
    """Zero-order hold: the last value published at or before each t."""
    index = np.searchsorted(times, t, side="right") - 1
    return values[np.clip(index, 0, len(values) - 1)]


def align(root, run, rate=RATE, arm_poses=None):
    """One run on a uniform grid, with t = 0 at the first commanded sample."""
    directory = Path(root) / "runs" / run["run"]
    _, command = read_csv(directory / "command.csv")
    _, base = read_csv(directory / "base.csv")
    joint_fields, joints = read_csv(directory / "joints.csv")
    column = {name: index for index, name in enumerate(joint_fields)}

    begin = run["command_start"] - run["pre_roll"]
    end = run["command_end"] + run["post_roll"]
    # Stay inside what was actually measured, so nothing is extrapolated.
    begin = max(begin, base[0, 0], command[0, 0])
    end = min(end, base[-1, 0], command[-1, 0])
    steps = int(np.floor((end - begin) * rate))
    absolute = begin + np.arange(steps + 1) / rate

    aligned = dict(
        run=run["run"], family=run["family"], split=run["split"],
        holdout=run["holdout"], parameters=run["parameters"],
        t=absolute - run["command_start"],
        u=hold(absolute, command[:, 0], command[:, 1]),
        y=np.interp(absolute, base[:, 0], base[:, 2]),
        vy=np.interp(absolute, base[:, 0], base[:, 9]),
        x=np.interp(absolute, base[:, 0], base[:, 1]),
        z=np.interp(absolute, base[:, 0], base[:, 3]),
        joint_y=np.interp(absolute, joints[:, 0], joints[:, 1]),
        joint_vy=np.interp(absolute, joints[:, 0], joints[:, 2]),
        joint_effort=np.interp(absolute, joints[:, 0], joints[:, 3]),
    )

    # The arm. A single-pose collection carries none of this, so every field
    # here is optional and the `arm` feature sets check for it rather than
    # assuming it.
    aligned["pose"] = run.get("pose") or ""
    live = [column["q%d" % i] for i in range(ARM_JOINTS) if "q%d" % i in column]
    aligned["arm_live"] = (
        np.array([np.interp(absolute, joints[:, 0], joints[:, index])
                  for index in live]) if len(live) == ARM_JOINTS else None)
    entry = (arm_poses or {}).get(aligned["pose"], {})
    aligned["arm_q"] = ([entry["q%d" % i] for i in range(ARM_JOINTS)]
                        if all("q%d" % i in entry for i in range(ARM_JOINTS))
                        else (list(aligned["arm_live"][:, 0])
                              if aligned["arm_live"] is not None else None))
    aligned["arm_physical"] = (
        [entry[name] for name in arm_state.PHYSICAL_FEATURES]
        if all(name in entry and np.isfinite(entry[name])
               for name in arm_state.PHYSICAL_FEATURES) else None)
    yaw = 2.0 * np.arctan2(
        np.interp(absolute, base[:, 0], base[:, 6]),
        np.interp(absolute, base[:, 0], base[:, 7]))
    aligned["yaw"] = np.unwrap(yaw)
    return aligned


def load(root, rate=RATE):
    runs = read_manifest(root)
    arm_poses = read_arm_poses(root)
    return [align(root, run, rate, arm_poses) for run in runs]


def lags(window, taps, rate=RATE):
    """History lags in grid steps: `taps` points over `window` seconds."""
    span = int(round(window * rate))
    return np.unique(np.round(np.linspace(0, span, taps)).astype(int))


def first_valid(rate=RATE):
    """The first index every model can be scored at, whatever its window."""
    return int(round(LONGEST_WINDOW * rate))


def arm_block(aligned, index, arm):
    """The arm columns for one run, and their names. (None, []) for `none`.

    The pose columns are constant down a run, which is the honest shape of the
    thing: the arm is held still while the base is driven. A constant column
    carries nothing *within* a run and everything *across* runs, and it is the
    across-runs part the pose study is about.
    """
    assert arm in ARM_INPUTS, "unknown arm input %r" % (arm,)
    index = np.asarray(index)
    if arm == "none":
        return None, []
    if arm == "joints_live":
        assert aligned["arm_live"] is not None, (
            "%s has no recorded arm joints" % aligned["run"])
        return (aligned["arm_live"][:, index].T,
                ["q%d" % i for i in range(ARM_JOINTS)])
    if arm == "joints":
        assert aligned["arm_q"] is not None, (
            "%s has no arm configuration" % aligned["run"])
        values, names = aligned["arm_q"], ["q%d" % i for i in range(ARM_JOINTS)]
    else:
        assert aligned["arm_physical"] is not None, (
            "%s has no arm_poses.csv entry, so the physical features are not "
            "available; collect with --pose-study on a bringup where PyKDL is "
            "installed, or use arm='joints'" % aligned["run"])
        values, names = aligned["arm_physical"], list(arm_state.PHYSICAL_FEATURES)
    return np.tile(np.asarray(values, dtype=float), (len(index), 1)), names


def features(aligned, index, window=DEFAULT_WINDOW, taps=DEFAULT_TAPS,
             horizons=HORIZONS, commands=True, rate=RATE, arm="none"):
    """The input rows for the given grid indices, and their column names."""
    y, vy, u = aligned["y"], aligned["vy"], aligned["u"]
    back = lags(window, taps, rate)
    index = np.asarray(index)
    blocks = [y[index[:, None] - back[1:]] - y[index, None],
              vy[index[:, None] - back]]
    names = (["dy_lag%d" % j for j in back[1:]]
             + ["vy_lag%d" % j for j in back])
    if commands:
        blocks.append(u[index[:, None] - back])
        names += ["u_lag%d" % j for j in back]
        ahead = np.array([t for t in FUTURE_TAPS if t <= max(horizons)])
        blocks.append(u[index[:, None] + ahead])
        names += ["u_next%d" % t for t in ahead]
    block, arm_names = arm_block(aligned, index, arm)
    if block is not None:
        blocks.append(block)
        names += arm_names
    return np.column_stack(blocks), names


def scored_index(aligned, horizons=HORIZONS, rate=RATE):
    """The grid indices every model is scored at, for one run."""
    begin = first_valid(rate)
    end = len(aligned["y"]) - max(horizons)
    return np.arange(begin, end) if end > begin else None


def targets(aligned, index, horizons=HORIZONS):
    """The labels for the given grid indices, and their column names."""
    y, vy = aligned["y"], aligned["vy"]
    index = np.asarray(index)
    columns, names = [], []
    for h in horizons:
        columns.append(y[index + h] - y[index])
        names.append("dy_h%d" % h)
        columns.append(vy[index + h])
        names.append("vy_h%d" % h)
    return np.column_stack(columns), names


def windows(aligned, window=DEFAULT_WINDOW, taps=DEFAULT_TAPS,
            horizons=HORIZONS, commands=True, rate=RATE, arm="none"):
    """Features, targets and the grid index each row came from, for one run."""
    index = scored_index(aligned, horizons, rate)
    if index is None:
        return None
    x, names = features(aligned, index, window, taps, horizons, commands, rate,
                        arm)
    labels, target_names = targets(aligned, index, horizons)
    return dict(x=x, y=labels,
                index=index, feature_names=names, target_names=target_names,
                run=aligned["run"], family=aligned["family"],
                pose=aligned.get("pose", ""),
                split=aligned["split"], holdout=aligned["holdout"])


def assemble(runs, split, **kwargs):
    """Stack the windows of every run in one split, keeping the run labels."""
    parts = [windows(run, **kwargs) for run in runs if run["split"] == split]
    parts = [part for part in parts if part is not None]
    assert parts, "no usable runs in split %s" % split
    return dict(
        x=np.concatenate([p["x"] for p in parts]),
        y=np.concatenate([p["y"] for p in parts]),
        run=np.concatenate([[p["run"]] * len(p["x"]) for p in parts]),
        holdout=np.concatenate([[p["holdout"]] * len(p["x"]) for p in parts]),
        family=np.concatenate([[p["family"]] * len(p["x"]) for p in parts]),
        pose=np.concatenate([[p["pose"]] * len(p["x"]) for p in parts]),
        feature_names=parts[0]["feature_names"],
        target_names=parts[0]["target_names"], parts=parts)


class Scaler:
    """Mean and scale per column, fitted on the training split only."""

    def __init__(self, data):
        self.mean = data.mean(axis=0)
        scale = data.std(axis=0)
        # A column that never varies - the still runs' commands, say - would
        # otherwise divide by zero and turn into infinities.
        self.scale = np.where(scale > 1e-12, scale, 1.0)

    def __call__(self, data):
        return (data - self.mean) / self.scale

    def invert(self, data):
        return data * self.scale + self.mean

    def state(self):
        return dict(mean=self.mean.tolist(), scale=self.scale.tolist())


if __name__ == "__main__":
    root = sys.argv[1]
    runs = load(root)
    print("%d runs" % len(runs))
    for run in runs:
        t, y, vy, u = run["t"], run["y"], run["vy"], run["u"]
        print("%-34s %-16s %5.1f s  %5d samples  cmd peak %.3f  base peak %.3f  "
              "travel %+.3f..%+.3f  effort |max| %.3g"
              % (run["run"], run["pose"] or "-", t[-1] - t[0], len(t),
                 np.max(np.abs(u)), np.max(np.abs(vy)), y.min(), y.max(),
                 np.max(np.abs(run["joint_effort"]))))
    poses = {}
    for run in runs:
        poses[run["pose"]] = poses.get(run["pose"], 0) + 1
    print("\nposes: %s" % ", ".join("%s %d runs" % item for item in poses.items()))
    for arm in ARM_INPUTS:
        try:
            sets = windows(runs[-1], arm=arm)
        except AssertionError as why:
            print("  arm=%-12s unavailable: %s" % (arm, why))
            continue
        if sets is None:
            continue
        print("  arm=%-12s feature width %3d, targets %d, rows per run about %d"
              % (arm, sets["x"].shape[1], sets["y"].shape[1], len(sets["x"])))
        print("    %s ... %s" % (", ".join(sets["feature_names"][:3]),
                                 ", ".join(sets["feature_names"][-3:])))
    print("targets:  %s" % ", ".join(windows(runs[-1])["target_names"]))
