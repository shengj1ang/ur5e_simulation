#!/usr/bin/env python3
"""What the real relay's faults cost, worked out without a simulator.

  1. twist noise at rest, from differencing neighbouring frames, and how far
     lead * twist noise throws the tool;
  2. how often stale_s trips when the frames stop for a while.

    relay_check.py           # about 20 s
"""

from pathlib import Path
import sys

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[3] / "sim_joint_compensation"
sys.path.insert(0, str(PACKAGE / "src"))
from sim_joint_compensation import rocking  # noqa: E402
from sim_joint_compensation.degrade import Relay  # noqa: E402
from sim_joint_compensation.estimators import ESTIMATORS, SampleClock  # noqa: E402

CONFIG = PACKAGE / "config"
TOOL = np.array([0.65, 0.0, 0.47])          # tool0 in base_link, m
STALE, PERIOD = 0.06, 0.02                  # s


def load(name):
    return yaml.safe_load((CONFIG / name).read_text(encoding="utf-8"))


def frames(settings, seed, seconds, delta=None):
    relay, out = Relay(settings, seed), []
    for i in range(int(200 * seconds)):
        t = i * 0.005
        d = np.zeros(6) if delta is None else delta[i]
        relay.push(t, d[:3], rocking.matrices(*d[3:]))
        while relay.next_due() is not None and relay.next_due() <= t:
            out += relay.pop(relay.next_due())
    return out


def main():
    settings, filters = load("degraded_odometry.yaml"), load("estimators.yaml")["estimators"]
    still = frames(settings, 1, 60.0)
    v = np.array([np.linalg.norm(f[3]) for f in still])
    w = np.array([np.linalg.norm(f[4]) for f in still])
    print("静止时差分速度 p99：%.3f m/s，%.3f rad/s（实机 0.05–0.14）"
          % (np.percentile(v, 99), np.percentile(w, 99)))
    print("\n| 速度来源 | 提前 20 ms，末端随机跳动 RMS (mm) | p99 (mm) |\n|---|---|---|")
    clock = SampleClock(0.005, settings["delay_s"])
    taken = [clock(f[0]) for f in still]
    for name in ("raw", "butterworth", "kalman", "oscillator"):
        jump = []
        if name == "raw":
            twists = [(f[3], f[4]) for f in still]
        else:
            estimator = ESTIMATORS[name](filters[name])
            samples = [estimator.update(t, f[0], f[1], f[2]) for t, f in zip(taken, still)]
            twists = [(s.linear, s.angular) for s in samples]
        for linear, angular in twists[200:]:
            jump.append(1e3 * 0.02 * np.linalg.norm(linear + np.cross(angular, TOOL)))
        print("| %s | %.3f | %.3f |" % (name, np.sqrt(np.mean(np.square(jump))), np.percentile(jump, 99)))

    arrivals = np.array([f[0] for f in still])
    print("\n到达间隔：中位 %.1f ms，p99 %.1f ms，最大 %.1f ms"
          % tuple(1e3 * np.array([np.median(np.diff(arrivals)), np.percentile(np.diff(arrivals), 99),
                                  np.diff(arrivals).max()])))
    print("\n| 数据中断时长 (ms) | stale_s = 0.06 s 时停机的概率 |\n|---|---|")
    random = np.random.RandomState(3)
    for gap in (0.02, 0.04, 0.05, 0.06, 0.07, 0.08, 0.10):
        # The control loop looks every 20 ms, at a random phase to the gap;
        # the newest frame arrived just before the gap began.
        tripped = 0
        for _ in range(4000):
            first = random.uniform(0, PERIOD)
            looks = np.arange(first, gap, PERIOD)
            tripped += bool(len(looks) and looks[-1] > STALE)
        print("| %.0f | %.0f %% |" % (1e3 * gap, 100.0 * tripped / 4000))


if __name__ == "__main__":
    main()
