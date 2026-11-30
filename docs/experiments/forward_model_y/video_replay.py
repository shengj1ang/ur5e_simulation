"""Render a synchronized MP4 from recorded, paired end-effector trajectories."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import animation
from matplotlib import pyplot as plt
from matplotlib import ticker
import numpy as np


MODELS = ("deployed", "accel_timed")
LABELS = ("Default second-order controller", "New model with calibrated timing")
COLORS = ("#ff8c7d", "#50dfba")
CONDITIONS = (("tone_5hz", "5 Hz single tone"), ("sweep_0.5_8hz", "0.5–8 Hz held-out sweep"))
BACKGROUND = "#111a25"
SURFACE = "#172332"
TEXT = "#f1f5fa"
MUTED = "#a9b9ca"
FPS = 25


def read_rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def prepare(root, trials, name, session):
    pairs = {}
    for row in trials:
        if row["condition"] == name and row["group"] in MODELS:
            pairs.setdefault(int(row["repeat"]), {})[row["group"]] = row
    complete = sorted(key for key, members in pairs.items() if all(model in members for model in MODELS))
    if not complete:
        raise ValueError(f"no complete {name} comparison pairs")
    score = np.array([[float(pairs[key][model]["position_rms_mm"]) for model in MODELS]
                      for key in complete])
    difference = score[:, 1] - score[:, 0]
    representative = complete[np.argmin(np.abs(difference - np.median(difference)))]
    duration = session["conditions"][name]["duration"]
    clock = np.linspace(0.0, duration, int(round(duration * FPS)) + 1)
    target = np.asarray(session["world_target"][:3])
    errors = []
    for model in MODELS:
        trial = pairs[representative][model]
        path = root / "trials" / trial["trial"] / "ee.csv"
        trace = np.loadtxt(path, delimiter=",", skiprows=1)
        time = trace[:, 0] - float(trial["disturbance_begin"])
        if time[0] > 0 or time[-1] < duration:
            raise ValueError(f"recorded trace does not cover the disturbance: {path}")
        sampled = np.column_stack([np.interp(clock, time, component) for component in trace[:, 1:4].T])
        errors.append((sampled - target) * 1000)
    return clock, np.stack(errors), representative, score, int(np.count_nonzero(difference < 0))


def styled(axis):
    axis.set_facecolor(SURFACE)
    axis.grid(alpha=0.27, color="#7891aa")
    axis.set_axisbelow(True)
    axis.tick_params(colors=MUTED, labelsize=9, length=0, pad=5)
    for spine in axis.spines.values():
        spine.set_color("#34485c")
    axis.xaxis.label.set_color(MUTED)
    axis.yaxis.label.set_color(MUTED)


def draw_case(fig, title, clock, errors, repeat, scores, wins):
    fig.clear()
    fig.set_facecolor(BACKGROUND)
    means = scores.mean(axis=0)
    drop = 100 * (1 - means[1] / means[0])
    fig.text(0.075, 0.935, title, color=TEXT, fontsize=22, weight="bold")
    fig.text(0.075, 0.885, f"Mean tool RMS   {means[0]:.3f} → {means[1]:.3f} mm    "
             f"{drop:.1f}% lower   ·   {wins}/{len(scores)} paired runs improved", color=MUTED, fontsize=12)
    fig.text(0.925, 0.944, "UR5e / Y-axis trial replay", color=MUTED, fontsize=10, ha="right")
    fig.text(0.925, 0.891, f"Representative pair {repeat + 1:02d}", color=MUTED, fontsize=10, ha="right")

    grid = fig.add_gridspec(2, 2, left=0.083, right=0.925, bottom=0.125, top=0.795,
                           hspace=0.50, wspace=0.18, height_ratios=(1.8, 1))
    points, tails, labels = [], [], []
    # Both panels share limits and equal aspect so displacement has the same scale.
    bound = max(0.5, np.ceil(np.max(np.abs(errors[:, :, 1:])) * 2 + 0.2) / 2)
    for i in range(2):
        axis = fig.add_subplot(grid[0, i])
        styled(axis)
        axis.set(xlim=(-bound, bound), ylim=(-bound, bound), xlabel="World Y error (mm)")
        if i == 0:
            axis.set_ylabel("World Z error (mm)")
        axis.set_aspect("equal", adjustable="datalim")
        axis.xaxis.set_major_locator(ticker.MaxNLocator(5))
        axis.yaxis.set_major_locator(ticker.MaxNLocator(5))
        axis.axvline(0, color=MUTED, alpha=0.5, linewidth=0.7)
        axis.axhline(0, color=MUTED, alpha=0.5, linewidth=0.7)
        axis.scatter(0, 0, marker="+", color=TEXT, s=70, linewidth=1.3, zorder=3)
        axis.set_title(LABELS[i], color=COLORS[i], fontsize=12, pad=8)
        trail, = axis.plot([], [], color=COLORS[i], linewidth=1.6, alpha=0.8)
        marker, = axis.plot([], [], color=COLORS[i], marker="o", markersize=6, zorder=4)
        stat = axis.text(0.97, 0.07, "", transform=axis.transAxes, ha="right", va="bottom",
                         fontsize=10, color=COLORS[i])
        points.append(marker)
        tails.append(trail)
        labels.append(stat)

    trend = fig.add_subplot(grid[1, :])
    styled(trend)
    loss = np.linalg.norm(errors, axis=2)
    trend.set(xlim=(0, clock[-1]), ylim=(0, np.max(loss) * 1.13),
              xlabel="Time since disturbance began (s)", ylabel="3D tool error (mm)")
    trend.yaxis.set_major_locator(ticker.MaxNLocator(4))
    for curve, color in zip(loss, COLORS):
        trend.plot(clock, curve, color=color, linewidth=1.25, alpha=0.85)
    cursor = trend.axvline(0, color=TEXT, linewidth=1.15)
    dots = [trend.plot([], [], marker="o", color=color, markersize=4)[0] for color in COLORS]
    stamp = fig.text(0.925, 0.059, "", ha="right", color=MUTED, fontsize=9)
    fig.text(0.083, 0.059, "Crosshair = world-fixed target. Top views show Y/Z; RMS and the timeline use X/Y/Z.",
             color=MUTED, fontsize=9)

    def update(frame):
        begin = max(0, frame - round(0.5 * FPS))
        for i in range(2):
            trace = errors[i, begin:frame + 1, 1:]
            tails[i].set_data(trace.T)
            points[i].set_data([trace[-1, 0]], [trace[-1, 1]])
            dots[i].set_data([clock[frame]], [loss[i, frame]])
            labels[i].set_text(f"3D error  {loss[i, frame]:.2f} mm")
        cursor.set_xdata([clock[frame], clock[frame]])
        stamp.set_text(f"Gazebo measurement replay   ·   {clock[frame]:04.1f} s")

    return update


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    session = json.loads((args.session / "session.json").read_text(encoding="utf-8"))
    trials = read_rows(args.session / "trials.csv")
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    writer = animation.FFMpegWriter(fps=FPS, codec="libx264", bitrate=3400,
                                    extra_args=["-pix_fmt", "yuv420p", "-preset", "veryfast",
                                                "-movflags", "+faststart"])
    with writer.saving(fig, str(args.output), dpi=100):
        for name, title in CONDITIONS:
            data = prepare(args.session, trials, name, session)
            update = draw_case(fig, title, *data)
            for frame in range(len(data[0]) + round(0.5*FPS)):
                update(min(frame, len(data[0]) - 1))
                writer.grab_frame(facecolor=BACKGROUND)
            print(f"{name}: representative pair {data[2] + 1}", flush=True)
    plt.close(fig)


if __name__ == "__main__":
    main()
