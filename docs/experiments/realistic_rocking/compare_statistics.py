#!/usr/bin/env python3
"""How the simulated base really moved, next to the real one.

    compare_statistics.py <run dir> <label> [<label> ...]     # rocking
    compare_statistics.py <run dir> --turn <label> [...]      # turning

Reads <label>.base.csv as written by evaluate_rocking.py: the motion Gazebo
reports for base_link, not the command. Prints a markdown table; a value more
than 30 % outside the range measured on the real robot is marked.
"""

import argparse
from pathlib import Path
import sys

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[3] / "sim_joint_compensation"
sys.path.insert(0, str(PACKAGE / "src"))
from sim_joint_compensation import rocking_statistics as statistics  # noqa: E402
from sim_joint_compensation.estimators import euler  # noqa: E402
from sim_joint_compensation.kinematics import quaternion_matrix  # noqa: E402

NAMES = {
    "pitch_peak_hz": "pitch 主频 (Hz)",
    "pitch_energy_0p5_2": "pitch 0.5–2 Hz 能量占比",
    "pitch_std_band_mrad": "pitch 0.5–4 Hz 标准差 (mrad)",
    "pitch_std_full_mrad": "pitch 全频段标准差 (mrad)",
    "pitch_std_2s_min_mrad": "pitch 每 2 s 标准差，最小 (mrad)",
    "pitch_std_2s_max_mrad": "pitch 每 2 s 标准差，最大 (mrad)",
    "roll_std_band_mrad": "roll 0.5–4 Hz 标准差 (mrad)",
    "roll_std_full_mrad": "roll 全频段标准差 (mrad)",
    "marker_heave_std_mm": "动捕刚体处竖直起伏标准差 (mm)",
    "arm_base_heave_std_mm": "臂基座竖直起伏标准差 (mm)",
    "arm_base_marker_heave_correlation": "臂基座与动捕点竖直起伏的相关系数",
    "arm_base_x_std_mm": "臂基座 x 位移标准差 (mm)",
    "coherence_x_pitch": "x 加速度与 pitch 相干性",
    "coherence_z_pitch": "z 加速度与 pitch 相干性",
    "coherence_y_roll": "y 加速度与 roll 相干性",
    "coherence_yaw_pitch": "yaw 角速度与 pitch 相干性",
    "hold_r2_50ms": "R²，提前 50 ms，不预测",
    "linear_r2_50ms": "R²，提前 50 ms，线性预测",
    "hold_r2_100ms": "R²，提前 100 ms，不预测",
    "linear_r2_100ms": "R²，提前 100 ms，线性预测",
}
TURN = {"time_to_half_s": ("达到指令一半的时间 (s)", (0.75, 0.75)),
        "overshoot": ("过冲（相对指令的倍数）", (1.10, 1.26)),
        "ring_hz": ("随后振荡的频率 (Hz)", (1.3, 1.3))}


def load(path):
    rows = np.loadtxt(path, delimiter=",", skiprows=1)
    rows = rows[np.concatenate(([True], np.diff(rows[:, 0]) > 0))]
    angles = np.array([euler(quaternion_matrix(*q)) for q in rows[:, 4:]])
    angles[:, 2] = np.unwrap(angles[:, 2])
    return rows[:, 0], rows[:, 1:4], angles


def show(name, real, values):
    def off(v):
        return real and not 0.7 * real[0] <= v <= 1.3 * real[1]
    span = "—" if not real else "%.3g" % real[0] if real[0] == real[1] else "%.3g–%.3g" % real
    print("| %s | %s | %s |" % (name, span, " | ".join(
        "%.3g%s" % (v, " ⚠" if off(v) else "") for v in values)))


def main():
    sys.stdout.reconfigure(encoding="utf-8")   # a Chinese Windows console defaults to GBK
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("labels", nargs="+")
    parser.add_argument("--turn", action="store_true")
    args = parser.parse_args()
    config = yaml.safe_load((PACKAGE / "config" / "rocking.yaml").read_text(encoding="utf-8"))
    marker = np.subtract(config["marker_from_pivot_m"], config["arm_base_from_pivot_m"])
    print("| 量 | 实机 | %s |" % " | ".join(args.labels))
    print("|---|---|%s" % ("---|" * len(args.labels)))
    columns = []
    for label in args.labels:
        t, position, angles = load(args.run / (label + ".base.csv"))
        if args.turn:
            turn = yaml.safe_load((PACKAGE / "config" / "rocking_turn.yaml").read_text(encoding="utf-8"))["turn"]
            start = turn["start_s"]
            columns.append(statistics.turn_step(t, angles[:, 2], turn["rate_rad_s"], start,
                                                start + turn["duration_s"]))
        else:
            keep = (t >= config["ramp_s"]) & (t <= config["duration_s"] - config["ramp_s"])
            columns.append(statistics.rocking(t[keep], position[keep], angles[keep], marker))
    if args.turn:
        for key, (name, real) in TURN.items():
            show(name, real, [c[key] for c in columns])
    else:
        for key, name in NAMES.items():
            show(name, statistics.REAL.get(key), [c[key] for c in columns])


if __name__ == "__main__":
    main()
