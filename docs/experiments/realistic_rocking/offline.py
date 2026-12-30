#!/usr/bin/env python3
"""The compensation loop without a simulator, for choosing filter settings.

Seen from the world, a base displacement b and a compensation c reach the tool
through the joint servo alone: tool = H (b - c), H = (d s + p) / (J s^2 + d s + p),
critically damped at 28 rad/s (gazebo_joint_pid_gains.yaml). The base does not
feel the arm, so nothing here can tell whether a setting is stable.

    offline.py check       # against the simulator's own numbers
    offline.py rate        # control rate against lead, oscillator
    offline.py vibration   # how much of the error is the 6.5 Hz vibration
    offline.py turn        # rocking and turning against how fast the drift may change
    offline.py tune        # sweep on seeds the experiments do not use; about 1 min
"""

from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path
import sys

import numpy as np
from scipy import signal
import yaml

PACKAGE = Path(__file__).resolve().parents[3] / "sim_joint_compensation"
sys.path.insert(0, str(PACKAGE / "src"))
from sim_joint_compensation import rocking  # noqa: E402
from sim_joint_compensation.degrade import Relay  # noqa: E402
from sim_joint_compensation.estimators import ESTIMATORS, SampleClock  # noqa: E402
from sim_joint_compensation.kinematics import rotation_exp  # noqa: E402

TOOL = np.array([0.65, 0.0, 0.47])
TUNING_SEEDS = (101, 102, 103, 104)
W, DT = 28.0, 0.005


def load(name):
    return yaml.safe_load((PACKAGE / "config" / name).read_text(encoding="utf-8"))


@lru_cache(None)
def data(seed, delay, ideal=False, vibration=True, turn=False):
    config = load("rocking.yaml")
    if turn:
        config.update(load("rocking_turn.yaml"))
    if not vibration:
        config["pitch"]["vibration_std_rad"] = config["roll"]["vibration_std_rad"] = 0.0
    motion = rocking.generate(config, 1.0, seed)
    settings = dict(load("degraded_odometry.yaml"), delay_s=delay)
    if ideal:
        settings.update(jitter_s=0.0, burst_chance=0.0, position_noise_m=0.0, angle_noise_rad=0.0)
    relay, frames = Relay(settings, seed), []
    for t, d in zip(motion.t, motion.delta):
        relay.push(t, d[:3], rocking.matrices(*d[3:]))
        while relay.next_due() is not None and relay.next_due() <= t + DT:
            frames += relay.pop(relay.next_due())
    truth = motion.delta[:, :3] + np.array([rocking.matrices(*d[3:]) @ TOOL for d in motion.delta])
    return motion.t, truth, frames


def run(seed, delay, name, options, lead, known_delay=True, ideal=False, rate=50.0, vibration=True, turn=False):
    """RMS of the tool error, mm."""
    t, truth, frames = data(seed, delay, ideal, vibration, turn)
    clock = SampleClock(0.005, delay) if known_delay else None
    estimator = ESTIMATORS[name](options) if name else None
    samples = []
    for arrival, p, r, v, w in frames:
        taken = clock(arrival) if clock else arrival
        samples.append((arrival, estimator.update(taken, arrival, p, r) if estimator else (taken, p, r, v, w)))
    arrivals = np.array([s[0] for s in samples])
    ticks = np.arange(0.1, t[-1], 1.0 / rate)
    wanted = np.empty((len(ticks), 3))
    for k, now in enumerate(ticks):
        s = samples[max(np.searchsorted(arrivals, now, side="right") - 1, 0)][1]
        if estimator is None:
            taken, p, r, v, w = s
            ahead = now - taken + lead
            p, r = p + ahead * v, rotation_exp(ahead * w) @ r
        elif name == "oscillator":
            p, r = s.ahead(now - s.stamp + lead)
        else:
            ahead = now - s.stamp + lead
            p, r = s.position + ahead * s.linear, rotation_exp(ahead * s.angular) @ s.rotation
        wanted[k] = p + r @ TOOL
    # One point per tick, reached one period later, a straight line in between.
    done = np.column_stack([np.interp(t, ticks + 1.0 / rate, c) for c in wanted.T])
    b, a = signal.bilinear([2 * W, W * W], [1, 2 * W, W * W], 1 / DT)
    error = signal.lfilter(b, a, truth - done, axis=0)[int(1.0 / DT):]
    return 1e3 * float(np.sqrt(np.mean(np.sum(error ** 2, axis=1))))


def score(job):
    label, seeds, args = job
    return label, [run(seed, *args) for seed in seeds]


def table(jobs):
    with ProcessPoolExecutor(12) as pool:
        for label, values in pool.map(score, jobs):
            print("| %s | %.2f | %s |" % (label, np.mean(values), " ".join("%.2f" % v for v in values)), flush=True)


def main():
    filters = load("estimators.yaml")["estimators"]
    osc = filters["oscillator"]
    if sys.argv[1:] == ["check"]:
        jobs = [("ideal extrapolate 0.02", (23,), (0.0, None, None, 0.02, False, True))]
        for lead in (0.0, 0.02, 0.03, 0.04, 0.05):
            jobs.append(("d20 oscillator %g" % lead, (23,), (0.02, "oscillator", osc, lead)))
        for name in (None, "butterworth", "kalman"):
            jobs.append(("d20 clock %s 0.02" % name, (23, 41, 64), (0.02, name, filters.get(name), 0.02)))
        jobs.append(("d20 clock oscillator 0.02", (23, 41, 64), (0.02, "oscillator", osc, 0.02)))
        table(jobs)
        return
    if sys.argv[1:] == ["rate"]:
        table([("delay %g s, %g Hz, lead %g s" % (delay, rate, lead), TUNING_SEEDS[:3],
                (delay, "oscillator", osc, lead, True, False, rate))
               for delay in (0.0, 0.02, 0.04) for rate in (50.0, 100.0, 125.0) for lead in (0.0, 0.01, 0.02, 0.03)])
        return
    if sys.argv[1:] == ["vibration"]:
        jobs = []
        for delay in (0.0, 0.02, 0.04):
            for name in (None, "kalman", "oscillator"):
                for shake in (True, False):
                    jobs.append(("delay %g s, %s, %s vibration" % (delay, name, "with" if shake else "without"),
                                 (23, 41, 64), (delay, name, filters.get(name), 0.02, True, False, 50.0, shake)))
        table(jobs)
        return
    if sys.argv[1:] == ["turn"]:
        jobs = [("turn %s, extrapolate 50 Hz lead 0.02" % turn, TUNING_SEEDS,
                 (0.02, None, None, 0.02, False, False, 50.0, True, turn)) for turn in (False, True)]
        for drift in (0.006, 0.02, 0.06, 0.2, 0.6):
            for swing in (0.04, 0.12):
                options = dict(osc, drift_angle_rad_s2=drift, swing_angle_rad_s2=swing)
                for turn in (False, True):
                    jobs.append(("turn %s, drift %g swing %g" % (turn, drift, swing), TUNING_SEEDS,
                                 (0.02, "oscillator", options, 0.01, True, False, 100.0, True, turn)))
        table(jobs)
        return
    jobs = []
    for corner in (3.0, 5.0):
        for vibration in (0.001, 0.002):
            for swing in (0.005, 0.01, 0.02, 0.04):
                for noise in (0.0001, 0.0005):
                    options = dict(osc, vibration_hz=corner, vibration_angle_rad=vibration,
                                   vibration_position_m=0.5 * vibration, swing_angle_rad_s2=swing,
                                   swing_position_m_s2=0.5 * swing, noise_angle_rad=noise, noise_position_m=noise)
                    jobs.append(("corner %g vib %g swing %g noise %g" % (corner, vibration, swing, noise),
                                 TUNING_SEEDS[:2], (0.02, "oscillator", options, 0.03)))
    table(jobs)


if __name__ == "__main__":
    main()
