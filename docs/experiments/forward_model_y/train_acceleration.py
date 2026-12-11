"""Fit a direct acceleration residual and compare it on complete held-out runs."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy import signal

import dataset
import models
import profiles
from acceleration_model import RATE, SPAN, TAPS, features
from inference import Network


DT = 1 / RATE
LOW_PASS_HZ = 35.0


def low_pass(acceleration):
    alpha = -np.expm1(-2 * np.pi * LOW_PASS_HZ * DT)
    return signal.lfilter([alpha], [1, alpha - 1], acceleration)


def reference_acceleration(velocity):
    """Derive offline labels from base twist at the centre of the derivative window."""
    return low_pass(signal.savgol_filter(velocity, 9, 3, deriv=1, delta=DT))


def objective_data(root, run, match_collection_command=False, base_response=None, taps=TAPS):
    raw = Path(root) / "runs" / run["run"]
    _, base = dataset.read_csv(raw / "base.csv")
    _, commands = dataset.read_csv(raw / "command.csv")
    # Anchor the grid at command start, including integer pre-roll steps.
    start = run["command_start"]
    first = int(np.ceil((max(base[0, 0], commands[0, 0]) - start) * RATE))
    end = int(np.floor((min(base[-1, 0], commands[-1, 0]) - start) * RATE))
    timeline = np.arange(first, end + 1) * DT
    stamps = np.round(start + timeline, 8)
    velocity = dataset.hold(stamps, base[:, 0], base[:, 9])
    command = dataset.hold(stamps, commands[:, 0], commands[:, 1])
    # The baseline knows its own planned waveform. Rebuild that signal rather
    # than differentiating transport jitter in the logged command timestamps.
    if match_collection_command:
        # Normalize on the driven interval before padding with rest, just as
        # collection and closed loop do. Multisine amplitude depends on this.
        command_t, command_v = profiles.command(dict(family=run["family"],
                                                      duration=run["duration"], **run["parameters"]))
        planned = np.interp(timeline, command_t, command_v, left=0.0, right=0.0)
    else:
        planned = profiles.WAVEFORMS[run["family"]](timeline, duration=run["duration"],
                                                    **run["parameters"])
    commanded_acceleration = np.gradient(planned, DT)
    if base_response is None:
        nominal = models.simulate(commanded_acceleration, 2 * np.pi * 20.61, 0.25, DT)
    else:
        nominal = base_response(commanded_acceleration, DT)
    label_velocity = np.interp(stamps, base[:, 0], base[:, 9])
    target = reference_acceleration(label_velocity)
    span = int(taps[-1]) + 1
    slots = np.arange(span - 1, len(stamps) - 4)
    slots = slots[(timeline[slots] >= 0) & (stamps[slots] <= run["command_end"] + 0.25)]
    history = slots[:, None] - np.arange(span)
    inputs = features(nominal[history], command[history], velocity[history], taps=taps)
    return dict(run=run, t=timeline[slots], x=inputs, base=nominal[slots],
                filtered=low_pass(nominal)[slots], target=target[slots], index=slots,
                aligned=dict(t=timeline, u=planned, vy=velocity,
                             y=dataset.hold(stamps, base[:, 0], base[:, 2])))


def legacy_acceleration(samples, network_state):
    aligned = dict(samples["aligned"])
    lookahead = max(network_state["horizons"])
    aligned["u"] = np.pad(aligned["u"], (0, lookahead), mode="constant")
    index = samples["index"]
    network = Network(network_state)
    view, _ = dataset.features(aligned, index, network_state["window_s"], network_state["taps"],
                               network_state["horizons"], commands=True)
    # Network.__call__ also accepts a matrix of feature rows.
    speed = network(view)[:, 1]
    horizon = min(network_state["horizons"])
    return ((speed - aligned["vy"][index]) / (horizon * DT),
            (speed - aligned["vy"][index - horizon]) / (2 * horizon * DT))


def fit_data(examples, split, stride):
    rows = [row for row in examples if row["run"]["split"] == split]
    x = np.concatenate([row["x"][::stride] for row in rows])
    y = np.concatenate([(row["target"] - row["base"])[::stride] for row in rows])
    return x, y[:, None]


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def shift_filtered(example, delay):
    t, filtered = example["t"], example["filtered"]
    return np.interp(t - delay, t, filtered)


def fit_filtered_baseline(examples):
    """Fit one gain and one delay to training runs before examining test results."""
    train = [row for row in examples if row["run"]["split"] == "train"]
    target = np.concatenate([row["target"][::4] for row in train])
    candidates = []
    for delay in np.linspace(-0.005, 0.015, 81):
        trace = np.concatenate([shift_filtered(row, delay)[::4] for row in train])
        gain = float(trace @ target / (trace @ trace))
        loss = float(np.mean((gain * trace - target) ** 2))
        candidates.append((loss, float(delay), gain))
    _, delay, gain = min(candidates)
    return delay, gain


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("collection", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--legacy", type=Path, required=True)
    parser.add_argument("--epochs", type=int, default=60)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with args.legacy.open(encoding="utf-8") as stream:
        legacy = json.load(stream)
    runs = dataset.read_manifest(args.collection)
    examples = [objective_data(args.collection, run) for run in runs]
    train = fit_data(examples, "train", 4)
    validation = fit_data(examples, "val", 4)
    print(f"train samples={len(train[0])}, validation samples={len(validation[0])}", flush=True)
    delay, gain = fit_filtered_baseline(examples)
    baseline = dict(delay_s=delay, gain=gain, low_pass_hz=LOW_PASS_HZ)
    (args.output / "acceleration-baseline.json").write_text(json.dumps(baseline), encoding="utf-8")
    ridge_candidates = [models.Linear(penalty=p).fit(*train) for p in (1e-5, 3e-4, 1e-2, 0.10)]
    mlp = models.MLP(hidden=(128, 128), seed=9).fit(
        *train, validation=validation, epochs=args.epochs, batch=512,
        weight_decay=0.001, patience=10, verbose=True)

    def rmse(model):
        return float(np.sqrt(np.mean((model.apply(validation[0]) - validation[1]) ** 2)))

    ridge = min(ridge_candidates, key=rmse)
    candidates = {"accel_ridge": ridge, "accel_mlp": mlp}
    print(f"validation acceleration RMSE: nominal={np.sqrt(np.mean(validation[1]**2)):.4f}",
          flush=True)
    for name, model in candidates.items():
        path = args.output / f"model_{name}.json"
        data = dict(rate_hz=RATE, feature_taps=TAPS.tolist(),
                    target_low_pass_hz=LOW_PASS_HZ, validation_rmse_mps2=rmse(model),
                    residual=model.state())
        path.write_text(json.dumps(data), encoding="utf-8")
        print(f"{name}: {rmse(model):.4f} m/s²", flush=True)
    write_csv(args.output / "acceleration-loss.csv", mlp.history)

    rows = []
    for example in examples:
        run = example["run"]
        if run["split"] == "train":
            continue
        forward, centred = legacy_acceleration(example, legacy)
        predictions = {"deployed": example["base"],
                       "filtered_second_order": gain * shift_filtered(example, delay),
                       "learned_legacy": forward, "learned_centred": centred}
        for name, model in candidates.items():
            predictions[name] = example["base"] + model.apply(example["x"])[:, 0]
        for name, guess in predictions.items():
            error = guess - example["target"]
            rows.append(dict(run=run["run"], split=run["split"], family=run["family"],
                             holdout=run["holdout"], model=name, samples=len(error),
                             rmse=float(np.sqrt(np.mean(error ** 2))),
                             p95=float(np.percentile(np.abs(error), 95))))
    write_csv(args.output / "acceleration-errors.csv", rows)
    for name in predictions:
        selected = [row for row in rows if row["split"] == "test" and row["model"] == name]
        pooled = np.sqrt(np.average([row["rmse"]**2 for row in selected],
                                    weights=[row["samples"] for row in selected]))
        print(f"held-out {name}: {pooled:.4f} m/s²", flush=True)


if __name__ == "__main__":
    main()
