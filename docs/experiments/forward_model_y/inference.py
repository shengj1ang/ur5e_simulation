#!/usr/bin/env python3
"""Run a fitted model online, inside a control loop.

train.py writes each model as JSON - weights, scalers and the window settings
it was fitted with. This loads one back without pickle, without scipy and
without importing the training code, so it can run in the simulation VM beside
the controller.

Two things live here:

  Network / LinearModel   the forward pass, from a feature row to the model's
                          outputs, identical to what models.py computed at fit
                          time. The scalers come from the file, so a model is
                          never accidentally evaluated against statistics other
                          than the ones it was trained with.

  OnlineFeatures          the same feature row as dataset.features, built from
                          a ring buffer of what has arrived so far rather than
                          from a finished run. The lags, the taps and the
                          future command offsets are read from the model file,
                          not restated here, so the two cannot drift apart.

About the acceleration. The compensation interface wants the base's linear
acceleration now; the models predict position increment and velocity at 25, 50,
100 and 200 ms. The acceleration handed over is therefore derived:

    a = (predicted v at the shortest horizon - measured v now) / that horizon

which is the mean acceleration over the next 25 ms, so it leads the present
instant by about 12 ms. For a 125 Hz control loop that lead is wanted rather
than not. It is a derived quantity and not what the network was trained to
output: a head trained on acceleration directly is the obvious next refinement,
and would need a stated filter for the labels, since differentiating the
measured velocity raises its noise by 1/dt.

That lead was an assumption, and `acceleration_centred` is here to test it.
A 12.5 ms lead is 22.5 degrees at 5 Hz, which is large next to the whole
feedforward's worth, and the closed-loop comparison found the network giving up
nearly all of that benefit - so whether the estimate is wrong in value or
merely early is a question the error tables cannot answer. Differencing the
same prediction against the measurement from one horizon *ago* instead of now
straddles the present instant, so the estimate lands on it:

    a = (predicted v at +h - measured v at -h) / 2h

Same model, same file, same weights; only the arithmetic differs. Running both
as separate groups in one session makes the lead the single thing that changes
between them. The averaging window also attenuates: over 2h = 50 ms a 5 Hz tone
loses 10 %, against 2.5 % over the 25 ms of the forward difference, so the
centred variant is not a pure phase shift and the gain difference is reported
with it.
"""

import json
from pathlib import Path

import numpy as np


def _lags(window, taps, rate):
    span = int(round(window * rate))
    return np.unique(np.round(np.linspace(0, span, taps)).astype(int))


class Network:
    """A tanh MLP, evaluated forward. Matches models.MLP._forward exactly."""

    def __init__(self, state):
        self.layers = [(np.array(w), np.array(b)) for w, b in state["layers"]]
        self.x_mean = np.array(state["x_scaler"]["mean"])
        self.x_scale = np.array(state["x_scaler"]["scale"])
        self.y_mean = np.array(state["y_scaler"]["mean"])
        self.y_scale = np.array(state["y_scaler"]["scale"])

    def __call__(self, row):
        value = (np.asarray(row, dtype=float) - self.x_mean) / self.x_scale
        for index, (weight, bias) in enumerate(self.layers):
            value = value @ weight + bias
            if index < len(self.layers) - 1:
                value = np.tanh(value)
        return value * self.y_scale + self.y_mean


class LinearModel:
    """Ridge least squares, evaluated forward. Matches models.Linear.apply."""

    def __init__(self, state):
        self.weights = np.array(state["weights"])
        self.x_mean = np.array(state["x_scaler"]["mean"])
        self.x_scale = np.array(state["x_scaler"]["scale"])
        self.y_mean = np.array(state["y_scaler"]["mean"])
        self.y_scale = np.array(state["y_scaler"]["scale"])

    def __call__(self, row):
        value = (np.asarray(row, dtype=float) - self.x_mean) / self.x_scale
        value = np.concatenate((value, [1.0]))
        return value @ self.weights * self.y_scale + self.y_mean


class OnlineFeatures:
    """The training feature row, from a ring buffer of what has arrived.

    `future` is a callable returning the commanded velocity a given number of
    seconds ahead of now. Only a model that was fitted with commands asks for
    it, and in this rig the disturbance node is the one generating the
    waveform, so it genuinely knows.
    """

    def __init__(self, settings, rate, future_taps):
        self.rate = float(rate)
        self.commands = bool(settings["commands"])
        self.lags = _lags(settings["window_s"], settings["taps"], self.rate)
        self.horizons = list(settings["horizons"])
        self.ahead = [t for t in future_taps if t <= max(self.horizons)]
        self.span = int(self.lags.max()) + 1
        self.y = np.zeros(self.span)
        self.vy = np.zeros(self.span)
        self.u = np.zeros(self.span)
        self.filled = 0

    def push(self, y, vy, u):
        """Newest sample at index 0, oldest at the end."""
        self.y = np.roll(self.y, 1)
        self.vy = np.roll(self.vy, 1)
        self.u = np.roll(self.u, 1)
        self.y[0], self.vy[0], self.u[0] = y, vy, u
        self.filled = min(self.filled + 1, self.span)

    @property
    def ready(self):
        return self.filled >= self.span

    def row(self, future):
        blocks = [self.y[self.lags[1:]] - self.y[0], self.vy[self.lags]]
        if self.commands:
            blocks.append(self.u[self.lags])
            blocks.append(np.array([future(t / self.rate) for t in self.ahead]))
        return np.concatenate(blocks)


class Predictor:
    """A model file plus its ring buffer, answering with an acceleration."""

    def __init__(self, path, rate, future_taps):
        with Path(path).open() as stream:
            state = json.load(stream)
        self.name = Path(path).stem.replace("model_", "")
        self.state = state
        self.model = (LinearModel(state) if "weights" in state else Network(state))
        self.features = OnlineFeatures(state, rate, future_taps)
        self.rate = float(rate)
        self.horizon = min(state["horizons"])
        self.horizon_s = self.horizon / self.rate

    def push(self, y, vy, u):
        self.features.push(y, vy, u)

    def acceleration(self, future, measured_velocity):
        """Mean acceleration over the next `horizon_s`, or None if not ready."""
        if not self.features.ready:
            return None
        outputs = self.model(self.features.row(future))
        slot = self.state["horizons"].index(self.horizon)
        predicted_velocity = outputs[2 * slot + 1]
        value = (predicted_velocity - measured_velocity) / self.horizon_s
        return float(value) if np.isfinite(value) else None

    def acceleration_centred(self, future):
        """The same prediction, differenced about now instead of ahead of it.

        `acceleration` pairs the prediction at +h with the measurement at 0 and
        so estimates the acceleration at +h/2. This pairs it with the
        measurement at -h, which is one tap back in the same ring buffer the
        features come from, and estimates it at 0. The module docstring says why
        that difference is worth a group of its own.
        """
        if not self.features.ready:
            return None
        outputs = self.model(self.features.row(future))
        slot = self.state["horizons"].index(self.horizon)
        predicted_velocity = outputs[2 * slot + 1]
        past_velocity = self.features.vy[self.horizon]
        value = (predicted_velocity - past_velocity) / (2.0 * self.horizon_s)
        return float(value) if np.isfinite(value) else None

    def velocity(self, future):
        if not self.features.ready:
            return None
        outputs = self.model(self.features.row(future))
        slot = self.state["horizons"].index(self.horizon)
        return float(outputs[2 * slot + 1])


if __name__ == "__main__":
    import sys
    import dataset
    predictor = Predictor(sys.argv[1], dataset.RATE, dataset.FUTURE_TAPS)
    print("%s: %s window %.2f s, %d taps, commands %s, horizons %s"
          % (predictor.name, type(predictor.model).__name__,
             predictor.state["window_s"], predictor.state["taps"],
             predictor.state["commands"], predictor.state["horizons"]))
    print("feature width %d, acceleration from the %g ms horizon"
          % (len(predictor.features.row(lambda t: 0.0)),
             1000 * predictor.horizon_s))

    # Two checks, both worth failing on. The closed-loop groups must run the
    # model that was scored, and the online feature builder must produce the
    # same row as the offline one - a ring buffer indexed the wrong way round
    # would still give plausible-looking predictions.
    #
    #   inference.py <model json> <collection dir> [<pickle dir>]
    if len(sys.argv) > 2:
        runs = dataset.load(sys.argv[2])
        run = next(r for r in runs if r["split"] == "test"
                   and np.max(np.abs(r["u"])) > 0.1)
        index = dataset.scored_index(run)
        settings = dict(window=predictor.state["window_s"],
                        taps=predictor.state["taps"],
                        commands=predictor.state["commands"])
        offline_rows, _ = dataset.features(run, index, **settings)

        if len(sys.argv) > 3:
            import pickle
            with (Path(sys.argv[3]) / "models.pickle").open("rb") as stream:
                fitted = pickle.load(stream)["models"]
            scored = next(m for m in fitted if m.name == predictor.name)
            reference = scored.predict(run, index)
            mine = np.array([predictor.model(row) for row in offline_rows])
            gap = float(np.max(np.abs(mine - reference)))
            print("forward pass vs the scored model: worst difference %.3e" % gap)
            assert gap < 1e-9, "the JSON model is not the model that was scored"

        # Replay the run through the ring buffer and compare the rows it builds
        # with the ones dataset.features builds for the same instants.
        online = OnlineFeatures(predictor.state, dataset.RATE, dataset.FUTURE_TAPS)
        worst, checked = 0.0, 0
        for k in range(index[-1] + 1):
            online.push(run["y"][k], run["vy"][k], run["u"][k])
            if k in set(index[:400].tolist()):
                future = lambda t, base=k: run["u"][min(base + int(round(t * dataset.RATE)),
                                                        len(run["u"]) - 1)]
                slot = int(np.flatnonzero(index == k)[0])
                worst = max(worst, float(np.max(np.abs(
                    online.row(future) - offline_rows[slot]))))
                checked += 1
        print("online features vs offline on %d rows: worst difference %.3e"
              % (checked, worst))
        assert worst < 1e-12, "the online feature row does not match training"
        print("ALL CHECKS PASSED")
