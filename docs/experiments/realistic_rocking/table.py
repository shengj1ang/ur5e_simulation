#!/usr/bin/env python3
"""Mean and min-max over the repeats, as a markdown table.

    table.py <run dir> [<run dir> ...] [--full]
"""

import argparse
import csv
from collections import OrderedDict
from pathlib import Path
import sys

import numpy as np

SHORT = (("rms_mm", "末端 RMS (mm)", 2), ("peak_mm", "末端峰值 (mm)", 1),
         ("command_acceleration_rad_s2", "指令加速度 RMS (rad/s²)", 1),
         ("command_30_60hz_mrad_s", "指令速度 30–60 Hz (mrad/s)", 1), ("faults", "故障次数", 0))
FULL = tuple(("rms_%s_mm" % a, "%s RMS (mm)" % a, 2) for a in "xyz") + tuple(
    ("peak_%s_mm" % a, "%s 峰值 (mm)" % a, 1) for a in "xyz") + tuple(
    ("rms_%s_mrad" % a, "%s RMS (mrad)" % a, 2) for a in ("roll", "pitch", "yaw")) + (
    ("peak_first_4s_mm", "前 4 s 峰值 (mm)", 1), ("tool_last_5s_std_mm", "末 5 s 抖动 (mm)", 3),
    ("base_pitch_std_mrad", "底盘 pitch (mrad)", 2))


def read(folders):
    cases = OrderedDict()
    for folder in folders:
        for path in sorted(Path(folder).glob("trials.*.csv")):
            with path.open(encoding="utf-8") as stream:
                for row in csv.DictReader(stream):
                    cases.setdefault(row["case"], {})[row["seed"]] = row
    return cases


def main():
    sys.stdout.reconfigure(encoding="utf-8")   # a Chinese Windows console defaults to GBK
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+")
    parser.add_argument("--full", action="store_true")
    args = parser.parse_args()
    columns = FULL if args.full else SHORT
    print("| 配置 | 次数 | %s |" % " | ".join(name for _, name, _ in columns))
    print("|---|---|%s" % ("---|" * len(columns)))
    for case, rows in read(args.runs).items():
        cells = []
        for key, _, digits in columns:
            v = np.array([float(r[key]) for r in rows.values()])
            if key == "faults":
                cells.append("%d" % v.sum())
            elif len(v) == 1:
                cells.append("%.*f" % (digits, v[0]))
            else:
                cells.append("%.*f (%.*f–%.*f)" % (digits, v.mean(), digits, v.min(), digits, v.max()))
        print("| %s | %d | %s |" % (case, len(rows), " | ".join(cells)))


if __name__ == "__main__":
    main()
