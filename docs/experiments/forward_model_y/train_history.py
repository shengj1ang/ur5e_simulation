"""History-only forecasting with a multi-rate network and an adaptive oscillator."""

import argparse
import json
from pathlib import Path

import numpy as np

import dataset
import models
from inference import Network
from train_acceleration import DT, objective_data, write_csv


H = np.asarray(dataset.HORIZONS) * DT
SHORT = np.arange(0, 25, 2)
LONG = np.arange(28, 401, 8)
LAGS = np.concatenate((SHORT, LONG))
OSCILLATOR_TICKS = np.arange(0, 301, 4)[::-1]
OSCILLATOR_TIME = -OSCILLATOR_TICKS * DT


def oscillator(velocity):
    """Estimate frequency and mean directly from recent velocity observations."""
    centre = velocity[:, 1:-1]
    centred = centre - centre.mean(axis=1, keepdims=True)
    curvature = velocity[:, 2:] + velocity[:, :-2] - 2 * centre
    energy = np.sum(centred**2, axis=1) + 1e-12
    curvature_gain = -np.sum(centred * curvature, axis=1) / energy
    step = OSCILLATOR_TIME[1] - OSCILLATOR_TIME[0]
    phase_step = np.arccos(np.clip(1 - 0.5*curvature_gain,
                                   np.cos(2*np.pi*9*step), np.cos(2*np.pi*0.3*step)))
    omega = phase_step[:, None] / step
    angle = omega * OSCILLATOR_TIME
    design = np.stack((np.ones_like(angle), np.cos(angle), np.sin(angle)), axis=2)
    transpose = np.swapaxes(design, 1, 2)
    coefficients = np.linalg.solve(transpose @ design + np.eye(3)*1e-8,
                                   transpose @ velocity[:, :, None])[:, :, 0]
    fit_error = velocity - np.einsum("nki,ni->nk", design, coefficients)
    noise = np.sqrt(np.mean(fit_error**2, axis=1))
    motion = velocity.std(axis=1)
    quality = noise / np.maximum(motion, 0.004)
    bias, cosine, sine = coefficients.T[:, :, None]
    angle_ahead = omega * H
    position = bias*H + (cosine*np.sin(angle_ahead) + sine*(1-np.cos(angle_ahead))) / omega
    speed = bias + cosine*np.cos(angle_ahead) + sine*np.sin(angle_ahead)
    return np.stack((position, speed), axis=2).reshape(len(velocity), -1), quality


def example(root, run, previous):
    data = objective_data(root, run)
    aligned = data["aligned"]
    index = data["index"]
    index = index[(index >= LAGS[-1]) & (index < len(aligned["t"]) - max(dataset.HORIZONS))]
    relative = aligned["y"][index[:, None] - LAGS] - aligned["y"][index, None]
    velocity = aligned["vy"][index[:, None] - LAGS]
    x = np.column_stack((relative[:, 1:], velocity))
    old_x, _ = dataset.features(aligned, index, previous["window_s"], previous["taps"],
                                previous["horizons"], commands=False)
    target, _ = dataset.targets(aligned, index)
    harmonic, quality = oscillator(aligned["vy"][index[:, None] - OSCILLATOR_TICKS])
    return dict(run=run, x=x, old_x=old_x, target=target, harmonic=harmonic, quality=quality)


def fit_rows(examples, split, stride):
    selected = [e for e in examples if e["run"]["split"] == split]
    return tuple(np.concatenate([e[key][::stride] for e in selected]) for key in ("x", "target"))


def blend(network, harmonic, quality, threshold):
    weight = np.clip(1 - quality[:, None] / threshold, 0, 1)
    return weight*harmonic + (1-weight)*network


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("collection", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--legacy", type=Path, required=True)
    parser.add_argument("--epochs", type=int, default=45)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    previous = json.loads(args.legacy.read_text(encoding="utf-8"))
    examples = [example(args.collection, row, previous) for row in dataset.read_manifest(args.collection)]
    train = fit_rows(examples, "train", 5)
    validation = fit_rows(examples, "val", 4)
    fitted = models.MLP(hidden=(192, 128), seed=11, commands=False).fit(
        *train, validation=validation, epochs=args.epochs, batch=512,
        weight_decay=0.001, patience=9)
    valid = [e for e in examples if e["run"]["split"] == "val"]
    estimates = [(fitted.apply(e["x"]), e) for e in valid]

    def objective(threshold):
        # Weight horizons by the training difficulty, as the MLP does.
        scale = np.maximum(train[1][:, ::2].std(axis=0), 1e-5)
        errors = [(blend(predicted, e["harmonic"], e["quality"], threshold)[:, ::2]
                   - e["target"][:, ::2]) / scale for predicted, e in estimates]
        return np.mean(np.concatenate(errors)**2)

    threshold = min((0.10, 0.20, 0.35, 0.55), key=objective)
    legacy = Network(previous)
    rows = []
    for e in examples:
        if e["run"]["split"] == "train":
            continue
        wide = fitted.apply(e["x"])
        forecasts = {"previous": legacy(e["old_x"]), "wide_mlp": wide,
                     "adaptive_harmonic": e["harmonic"],
                     "hybrid": blend(wide, e["harmonic"], e["quality"], threshold)}
        for name, prediction in forecasts.items():
            position = (prediction[:, ::2] - e["target"][:, ::2]) * 1000
            velocity = prediction[:, 1::2] - e["target"][:, 1::2]
            for i, horizon in enumerate(dataset.HORIZONS_MS):
                row = e["run"]
                rows.append(dict(run=row["run"], split=row["split"], family=row["family"],
                                 holdout=row["holdout"], model=name, samples=len(position),
                                 horizon_ms=horizon, rmse_mm=float(np.sqrt(np.mean(position[:, i]**2))),
                                 velocity_rmse_mps=float(np.sqrt(np.mean(velocity[:, i]**2)))))
    write_csv(args.output / "history-errors.csv", rows)
    write_csv(args.output / "history-loss.csv", fitted.history)
    checkpoint = dict(network=fitted.state(), threshold=threshold, rate_hz=dataset.RATE,
                      lags=LAGS.tolist(), oscillator_ticks=OSCILLATOR_TICKS.tolist())
    (args.output / "model_history_hybrid.json").write_text(json.dumps(checkpoint), encoding="utf-8")
    print(f"{fitted.parameters()} parameters, validation threshold={threshold:.2f}")
    for name in forecasts:
        selected = [r for r in rows if r["split"] == "test" and r["model"] == name and r["horizon_ms"] == 200]
        pooled = np.sqrt(np.average([r["rmse_mm"]**2 for r in selected],
                                    weights=[r["samples"] for r in selected]))
        print(f"held-out {name}: {pooled:.3f} mm at 200 ms")


if __name__ == "__main__":
    main()
