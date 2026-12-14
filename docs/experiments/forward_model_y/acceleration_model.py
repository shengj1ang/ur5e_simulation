"""Direct acceleration residual over the deployed second-order estimate."""

from collections import deque
import json
from pathlib import Path

import numpy as np

from inference import LinearModel, Network


RATE = 200.0
TAPS = np.array([0, 1, 2, 3, 4, 6, 8, 12, 16])
SPAN = int(TAPS[-1]) + 1


def one_pole(cutoff_hz, rate=RATE):
    """The per-sample weight of `train_acceleration.low_pass`, as a streaming filter.

    Same discretisation, so a signal filtered here and the training labels
    filtered there see the same corner. Zero disables the filter.
    """
    if not cutoff_hz:
        return 0.0
    return float(-np.expm1(-2 * np.pi * float(cutoff_hz) / rate))


def features(nominal, command, velocity, taps=TAPS):
    """Newest first. Position and speed offsets do not identify the run."""
    reference = nominal[..., taps]
    commanded = command[..., taps]
    observed = velocity[..., taps]
    return np.concatenate((reference, commanded - commanded[..., :1],
                           observed - observed[..., :1], observed - commanded), axis=-1)


class AccelerationModel:
    def __init__(self, path):
        with Path(path).open(encoding="utf-8") as stream:
            checkpoint = json.load(stream)
        if checkpoint.get("rate_hz") != RATE:
            raise ValueError("acceleration model and online feature settings differ")
        # The taps come from the checkpoint rather than from TAPS, so a model
        # fitted over a longer history runs here without a code change and a
        # model fitted over the default one is unaffected: every checkpoint
        # written before this records exactly TAPS.
        self.taps = np.asarray(checkpoint["feature_taps"], dtype=int)
        if (self.taps.ndim != 1 or self.taps.size < 2 or self.taps[0] != 0
                or np.any(np.diff(self.taps) <= 0)):
            raise ValueError("feature taps must start at zero and increase")
        self.span = int(self.taps[-1]) + 1
        state = checkpoint["residual"]
        self.predict = LinearModel(state) if "weights" in state else Network(state)
        self.delay = float(checkpoint.get("output_delay_s", 0.0))
        self.gain = float(checkpoint.get("output_gain", 1.0))
        if not 0 <= self.delay <= 0.020 or not 0.5 <= self.gain <= 1.5:
            raise ValueError("unexpected acceleration output calibration")
        # Two band limits, both absent from every checkpoint fitted before
        # 2026-12-07, so those load and run exactly as they did.
        #
        # `residual_low_pass_hz` filters the learned correction, and only it -
        # not `nominal`, which arrives from the second-order or explicit
        # estimator already smooth and already timed. Measured on the four
        # stage-4 cases, the unfiltered residual publishes 0.13 m/s^2 between
        # 20 and 50 Hz where the physics estimate publishes 0.005, and that
        # content is not the carriage: the band error rises from 100 % of the
        # measured acceleration (publishing nothing) to 122 % (publishing this),
        # so it is worse than silence. Nothing downstream can use it either -
        # the joint servos corner at 2.2 to 3.6 Hz and resonate at 4.5 to 7 Hz -
        # while in band, 0 to 8 Hz, the same residual is genuinely better than
        # the physics estimate, 0.034 m/s^2 against 0.053.
        #
        # `observation_low_pass_hz` filters the measured carriage velocity
        # before it reaches the features. That is where the out-of-band content
        # comes in. The labels were built from a fixed-arm collection resampled
        # by `dataset.hold`, with no Cartesian controller running, so the
        # velocity the network saw in training carried none of the arm's
        # reaction; deployed, it reads a raw 200 Hz p3d twist while the arm is
        # working against the same structure. `observed - observed[..., :1]` and
        # `observed - commanded` difference that signal across the taps, which
        # turns the mismatch into exactly the wideband output above.
        # `standalone` makes this a feedforward rather than a correction to one:
        # the physics estimate is withheld from the features and is not added
        # to the output, so what is published is the model's own answer. The
        # key is absent from every checkpoint written before 2026-12-14, so
        # those keep taking the nominal in both places exactly as they did.
        self.standalone = bool(checkpoint.get("standalone", False))
        self.residual_alpha = one_pole(checkpoint.get("residual_low_pass_hz", 0.0))
        self.observation_alpha = one_pole(checkpoint.get("observation_low_pass_hz", 0.0))
        self.history = np.zeros((3, self.span))
        self.outputs = deque(maxlen=12)
        self.samples = 0
        self.residual = 0.0
        self.observed = None

    def step(self, nominal, command, velocity, stamp=None):
        """Return the physics estimate during warm-up, then add learned acceleration."""
        if self.observation_alpha:
            self.observed = (velocity if self.observed is None else
                             self.observed + self.observation_alpha * (velocity - self.observed))
            velocity = self.observed
        self.history[:, 1:] = self.history[:, :-1]
        # Zeroed here for the same reason the training features were zeroed:
        # a standalone model never saw this column carry anything.
        self.history[:, 0] = (0.0 if self.standalone else nominal), command, velocity
        self.samples += 1
        if self.samples < self.span:
            return nominal
        row = features(*self.history, taps=self.taps)
        residual = float(self.predict(row)[0])
        if self.residual_alpha:
            self.residual += self.residual_alpha * (residual - self.residual)
            residual = self.residual
        corrected = residual if self.standalone else nominal + residual
        if not np.isfinite(corrected):
            return nominal
        if self.delay:
            if stamp is None:
                raise ValueError("timestamp required for a calibrated acceleration model")
            self.outputs.append((stamp, corrected))
            times, values = zip(*self.outputs)
            corrected = float(np.interp(stamp - self.delay, times, values))
        return self.gain * corrected
