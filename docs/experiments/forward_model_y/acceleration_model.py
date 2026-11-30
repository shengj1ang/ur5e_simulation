"""Direct acceleration residual over the deployed second-order estimate."""

from collections import deque
import json
from pathlib import Path

import numpy as np

from inference import LinearModel, Network


RATE = 200.0
TAPS = np.array([0, 1, 2, 3, 4, 6, 8, 12, 16])
SPAN = int(TAPS[-1]) + 1


def features(nominal, command, velocity):
    """Newest first. Position and speed offsets do not identify the run."""
    reference = nominal[..., TAPS]
    commanded = command[..., TAPS]
    observed = velocity[..., TAPS]
    return np.concatenate((reference, commanded - commanded[..., :1],
                           observed - observed[..., :1], observed - commanded), axis=-1)


class AccelerationModel:
    def __init__(self, path):
        with Path(path).open(encoding="utf-8") as stream:
            checkpoint = json.load(stream)
        if checkpoint.get("feature_taps") != TAPS.tolist() or checkpoint.get("rate_hz") != RATE:
            raise ValueError("acceleration model and online feature settings differ")
        state = checkpoint["residual"]
        self.predict = LinearModel(state) if "weights" in state else Network(state)
        self.delay = float(checkpoint.get("output_delay_s", 0.0))
        self.gain = float(checkpoint.get("output_gain", 1.0))
        if not 0 <= self.delay <= 0.020 or not 0.5 <= self.gain <= 1.5:
            raise ValueError("unexpected acceleration output calibration")
        self.history = np.zeros((3, SPAN))
        self.outputs = deque(maxlen=12)
        self.samples = 0

    def step(self, nominal, command, velocity, stamp=None):
        """Return the physics estimate during warm-up, then add learned acceleration."""
        self.history[:, 1:] = self.history[:, :-1]
        self.history[:, 0] = nominal, command, velocity
        self.samples += 1
        if self.samples < SPAN:
            return nominal
        row = features(*self.history)
        corrected = nominal + float(self.predict(row)[0])
        if not np.isfinite(corrected):
            return nominal
        if self.delay:
            if stamp is None:
                raise ValueError("timestamp required for a calibrated acceleration model")
            self.outputs.append((stamp, corrected))
            times, values = zip(*self.outputs)
            corrected = float(np.interp(stamp - self.delay, times, values))
        return self.gain * corrected
