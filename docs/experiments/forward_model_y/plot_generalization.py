"""Compare one frozen acceleration model with the deployed controller by condition."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.text import Text
from matplotlib.ticker import MaxNLocator, PercentFormatter
import numpy as np
from scipy.stats import t as student_t

from plot_acceleration import acceleration_scores, read_csv, write_rows


CASES = (
    ("reference", "tone_5hz", "5 Hz 单频｜取料姿态一", "已见参考"),
    ("pick", "holdout_2p5hz", "2.5 Hz · 0.25 m/s｜姿态一", "未见频率"),
    ("pick", "holdout_6p5hz", "6.5 Hz · 0.098 m/s｜姿态一", "未见频率"),
    ("pick", "holdout_reversal_075", "往返换向 · 0.30 m/s｜姿态一", "未见换向间隔"),
    ("reference", "sweep_0.5_8hz", "0.5–8 Hz 扫频｜取料姿态一", "未见波形"),
    ("pose", "sweep_0.5_8hz", "相同扫频｜取料姿态二", "未见姿态 + 波形"),
)
GROUPS = ("deployed", "accel_timed")
METRICS = ("acceleration", "tool")
FONT = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")


def read_session(root):
    with (root / "session.json").open(encoding="utf-8") as stream:
        session = json.load(stream)
    trials = read_csv(root / "trials.csv")
    measured = {r["trial"]: r["rmse_mps2"] for r in acceleration_scores(root, trials, session)}
    return session, trials, measured


def summaries(sessions, paired_rows):
    for source, condition, title, note in CASES:
        session, trials, measured = sessions[source]
        indexed = {}
        for row in trials:
            if row["condition"] == condition:
                indexed.setdefault(int(row["repeat"]), {})[row["group"]] = row
        count = session["repeats"]
        if len(indexed) != count or any(set(pair) != set(GROUPS) for pair in indexed.values()):
            raise ValueError(f"{source}/{condition}: expected {count} complete pairs")
        result = dict(session=source, pose=session["pose"], condition=condition,
                      label=title, comparison=note, pairs=count)
        paired = {key: [] for key in METRICS}
        base_velocity = []
        for repeat, pair in sorted(indexed.items()):
            baseline, new = (pair[group] for group in GROUPS)
            acceleration = [measured[row["trial"]] for row in (baseline, new)]
            tool = [float(row["position_rms_mm"]) for row in (baseline, new)]
            paired["acceleration"].append(acceleration)
            paired["tool"].append(tool)
            velocities = [float(row["base_velocity_rms"]) for row in (baseline, new)]
            base_velocity.append(100 * abs(velocities[1] - velocities[0]) / np.mean(velocities))
            paired_rows.append(dict(session=source, pose=session["pose"], condition=condition, repeat=repeat,
                                    baseline_trial=baseline["trial"], model_trial=new["trial"],
                                    acceleration_baseline_mps2=acceleration[0], acceleration_model_mps2=acceleration[1],
                                    tool_baseline_mm=tool[0], tool_model_mm=tool[1],
                                    base_velocity_baseline_mps=velocities[0], base_velocity_model_mps=velocities[1]))
        result["max_base_velocity_mismatch_pct"] = max(base_velocity)
        for metric, values in paired.items():
            baseline, new = np.asarray(values).T
            improvement = 100 * (baseline - new) / baseline
            average = improvement.mean()
            half = student_t.ppf(0.975, count - 1) * improvement.std(ddof=1) / np.sqrt(count)
            result.update({f"{metric}_baseline_mean": baseline.mean(), f"{metric}_model_mean": new.mean(),
                           f"{metric}_improvement_pct": average, f"{metric}_ci95_low_pct": average - half,
                           f"{metric}_ci95_high_pct": average + half,
                           f"{metric}_improved_pairs": np.count_nonzero(improvement > 0)})
        yield result


def plot(rows, destination, font):
    plt.rcParams["axes.unicode_minus"] = False
    fig = plt.figure(figsize=(13.6, 7.4), facecolor="#f9f9f6")
    grid = fig.add_gridspec(1, 3, left=0.05, right=0.95, top=0.77, bottom=0.16,
                           width_ratios=(1.05, 1.7, 1.7), wspace=0.12)
    fig.text(0.05, 0.93, "新模型的跨工况泛化", fontsize=27, weight="bold", color="#192630")
    fig.text(0.05, 0.875, "同一套冻结参数 · Gazebo Y 轴 · 近期默认控制器作基线",
             fontsize=14, color="#435665")
    fig.text(0.05, 0.805, "工况", fontsize=14, weight="bold", color="#192630")
    y = np.arange(len(rows))
    side = fig.add_subplot(grid[0, 0])
    side.set(ylim=(len(rows) - 0.5, -0.5), xlim=(0, 1))
    side.axis("off")
    for i, row in enumerate(rows):
        side.text(0, i - 0.08, row["label"], fontsize=11, weight="bold", va="center", color="#192630")
        side.text(0, i + 0.21, f'{row["comparison"]} · {row["pairs"]} 对',
                  fontsize=9, va="center", color="#566875")

    for column, (metric, label, unit) in enumerate((
        ("acceleration", "前馈加速度误差", "m/s²"), ("tool", "末端三维位置误差", "mm"),
    ), start=1):
        axis = fig.add_subplot(grid[0, column], sharey=side)
        low = min(0, min(row[f"{metric}_ci95_low_pct"] for row in rows))
        high = max(0, max(row[f"{metric}_ci95_high_pct"] for row in rows))
        pad = max(3, (high - low) * 0.08)
        low, high = low - pad, high + pad
        axis.set_xlim(low, high)
        axis.axvspan(low, 0, color="#eeb4a7", alpha=0.20)
        axis.axvspan(0, high, color="#a5d6c7", alpha=0.23)
        axis.axvline(0, color="#71828b", linewidth=1)
        axis.set_title(label, loc="left", fontsize=14, weight="bold", color="#192630", pad=12)
        axis.set_xlabel("改善率（右侧表示误差下降）", fontsize=10, color="#435665", labelpad=7)
        axis.xaxis.set_major_locator(MaxNLocator(5))
        axis.xaxis.set_major_formatter(PercentFormatter(xmax=100, decimals=0))
        axis.tick_params(axis="x", length=0, labelcolor="#435665", labelsize=9)
        axis.tick_params(axis="y", left=False, labelleft=False)
        for spine in axis.spines.values():
            spine.set_visible(False)
        for index, row in enumerate(rows):
            effect = row[f"{metric}_improvement_pct"]
            lower = row[f"{metric}_ci95_low_pct"]
            upper = row[f"{metric}_ci95_high_pct"]
            color = "#06775a" if effect >= 0 else "#b54d3b"
            axis.errorbar(effect, index - 0.13, xerr=[[effect - lower], [upper - effect]],
                          fmt="o", capsize=3, color=color, linewidth=1.4, markersize=5)
            axis.text(low + pad * 0.27, index + 0.21,
                      f'{row[f"{metric}_baseline_mean"]:.3f} → {row[f"{metric}_model_mean"]:.3f} {unit}'
                      f'   {effect:+.1f}%   {row[f"{metric}_improved_pairs"]}/{row["pairs"]} 对改善',
                      fontsize=8.7, va="center", color="#253846")
    fig.text(0.05, 0.065, "点为配对改善率均值，横线为 95% 配对区间。区间跨过 0 时，现有重复次数仍无法确认稳定收益。",
             fontsize=10, color="#435665")
    if font.is_file():
        for text in fig.findobj(Text):
            properties = text.get_fontproperties().copy()
            properties.set_file(str(font))
            text.set_fontproperties(properties)
    for suffix in (".png", ".svg"):
        fig.savefig(destination.with_suffix(suffix), dpi=165, facecolor=fig.get_facecolor())
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("pick", type=Path)
    parser.add_argument("new_pose", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--font", type=Path, default=FONT)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    sessions = {name: read_session(path) for name, path in (
        ("reference", args.reference), ("pick", args.pick), ("pose", args.new_pose))}
    paired_rows = []
    rows = list(summaries(sessions, paired_rows))
    write_rows(args.output / "generalization-summary.csv", rows)
    write_rows(args.output / "generalization-pairs.csv", paired_rows)
    plot(rows, args.output / "generalization", args.font)
    for row in rows:
        print(f'{row["condition"]} {row["pose"]}: '
              f'acceleration {row["acceleration_improvement_pct"]:+.1f}%, '
              f'tool {row["tool_improvement_pct"]:+.1f}% '
              f'({row["tool_improved_pairs"]}/{row["pairs"]} improved)', flush=True)


if __name__ == "__main__":
    main()
