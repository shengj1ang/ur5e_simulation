"""Calibrate output timing from archived measured-acceleration trials."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.optimize import minimize_scalar

from acceleration_model import AccelerationModel, RATE
import models
import profiles


def align(root, row, session):
    """One archived trial on its own time base, with the disturbance start recovered.

    Everything a replay needs that does not depend on which model is being
    replayed: the published series, the measurements, the planned waveform on a
    grid, and the offset between the two. calibrate_dynamics.py replays a
    different estimator over the same trials and shares this.
    """
    condition = dict(session["conditions"][row["condition"]])
    condition.pop("seen", None)
    duration = condition["duration"]
    wave = profiles.WAVEFORMS[condition.pop("family")]
    directory = root / "trials" / row["trial"]
    published = np.loadtxt(directory / "published.csv", delimiter=",", skiprows=1)
    base = np.loadtxt(directory / "base.csv", delimiter=",", skiprows=1)
    measured = np.loadtxt(directory / "measured.csv", delimiter=",", skiprows=1)
    times, nominal = published.T
    begin = float(row.get("disturbance_begin") or times[-1] - duration - session["post_roll_s"])
    relative = times - begin
    grid = np.arange(-500, round(duration * RATE) + 600) / RATE
    planned = wave(grid, **condition)
    simulated = models.simulate(np.gradient(planned, 1 / RATE), 2*np.pi*20.61, 0.25, 1 / RATE)
    settled = (relative >= 1.0) & (relative <= duration - 1.0)

    def replay_error(offset):
        reference = np.interp(relative[settled] + offset, grid, simulated)
        return float(np.mean((reference - nominal[settled]) ** 2))

    # Recover the exact disturbance start from the published mathematical
    # baseline before rebuilding the command component of the network input.
    offset = minimize_scalar(replay_error, bounds=(-0.015, 0.015), method="bounded").x
    return dict(times=times, nominal=nominal, base=base, measured=measured,
                relative=relative, grid=grid, planned=planned, offset=offset,
                settled=settled, duration=duration)


def replay(root, row, session, checkpoint):
    piece = align(root, row, session)
    times, nominal, base = piece["times"], piece["nominal"], piece["base"]
    measured, settled = piece["measured"], piece["settled"]
    grid, planned, relative, offset = (piece["grid"], piece["planned"],
                                       piece["relative"], piece["offset"])
    command = np.interp(relative + offset, grid, planned)
    observation = np.clip(np.searchsorted(base[:, 0], times + 1e-8, side="right") - 1, 0, len(base)-1)
    estimator = AccelerationModel(checkpoint)
    predicted = np.array([estimator.step(u, v, y) for u, v, y in
                          zip(nominal, command, base[observation, 4])])
    target = np.interp(times[settled], measured[:, 0], measured[:, 2])
    return times, predicted, target, settled


def compare(examples, delay, gain):
    residual = [gain * np.interp(time[settled] - delay, time, predicted) - target
                for time, predicted, target, settled in examples]
    return float(np.sqrt(np.mean(np.concatenate(residual)**2)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    session = json.loads((args.archive / "session.json").read_text(encoding="utf-8"))
    with (args.archive / "trials.csv").open(newline="", encoding="utf-8") as stream:
        rows = [row for row in csv.DictReader(stream) if row["group"] == "deployed"]
    train = [replay(args.archive, row, session, args.checkpoint) for row in rows if int(row["repeat"]) < 4]
    holdout = [replay(args.archive, row, session, args.checkpoint) for row in rows if int(row["repeat"]) >= 4]
    target = np.concatenate([example[2] for example in train])
    candidates = []
    for delay in np.linspace(0, 0.015, 61):
        prediction = np.concatenate([np.interp(t[mask] - delay, t, values) for t, values, _, mask in train])
        gain = float(prediction @ target / (prediction @ prediction))
        candidates.append((float(np.mean((gain*prediction - target)**2)), float(delay), gain))
    _, delay, gain = min(candidates)
    model = json.loads(args.checkpoint.read_text(encoding="utf-8"))
    model.update(output_delay_s=delay, output_gain=gain,
                 calibration=dict(train_runs=len(train), validation_runs=len(holdout),
                                  validation_original_rmse=compare(holdout, 0, 1),
                                  validation_calibrated_rmse=compare(holdout, delay, gain)))
    args.output.write_text(json.dumps(model), encoding="utf-8")
    print(json.dumps(dict(delay_ms=1000*delay, gain=gain, **model["calibration"]), indent=2))


if __name__ == "__main__":
    main()
