"""Checks for the online/offline residual features and acceleration target."""

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from scipy import signal

import models
from acceleration_model import AccelerationModel, RATE, SPAN, TAPS, features, one_pole
from train_acceleration import low_pass, reference_acceleration
from train_history import H, OSCILLATOR_TIME, oscillator


def low_pass_at(trace, cutoff_hz):
    """`train_acceleration.low_pass` at an arbitrary corner, for the expectations."""
    alpha = one_pole(cutoff_hz)
    return signal.lfilter([alpha], [1, alpha - 1], trace)


class AccelerationModelTests(unittest.TestCase):
    def test_batch_and_streaming_match(self):
        rng = np.random.RandomState(70)
        trace = rng.normal(size=(3, 80))
        current = np.arange(SPAN - 1, trace.shape[1])
        history = trace[:, current[:, None] - np.arange(SPAN)]
        rows = features(*history)
        target = rows[:, 0:1] * 0.3 + rows[:, -1:] * 0.17
        fitted = models.Linear().fit(rows, target)
        checkpoint = dict(feature_taps=TAPS.tolist(), rate_hz=RATE, residual=fitted.state())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "model.json"
            path.write_text(json.dumps(checkpoint), encoding="utf-8")
            online = AccelerationModel(path)
            prediction = np.array([online.step(*sample) for sample in trace.T])
        np.testing.assert_array_equal(prediction[:SPAN - 1], trace[0, :SPAN - 1])
        expected = trace[0, current] + fitted.apply(rows)[:, 0]
        np.testing.assert_allclose(prediction[current], expected, atol=1e-12)

    def band_limited_pair(self, directory, trace, **extra):
        """The same fitted residual with and without a band limit, streamed."""
        rng = np.random.RandomState(12)
        current = np.arange(SPAN - 1, trace.shape[1])
        rows = features(*trace[:, current[:, None] - np.arange(SPAN)])
        fitted = models.Linear().fit(rows, rows @ rng.normal(size=(rows.shape[1], 1)))
        outputs = []
        for fields in ({}, extra):
            path = Path(directory) / f"model{len(outputs)}.json"
            path.write_text(json.dumps(dict(feature_taps=TAPS.tolist(), rate_hz=RATE,
                                            residual=fitted.state(), **fields)), encoding="utf-8")
            online = AccelerationModel(path)
            outputs.append(np.array([online.step(*sample) for sample in trace.T]))
        return current, trace[0], outputs[0], outputs[1]

    def test_residual_low_pass_filters_only_the_correction(self):
        rng = np.random.RandomState(4)
        trace = np.stack((np.cumsum(rng.normal(size=90)) / 20, rng.normal(size=90),
                          rng.normal(size=90)))
        with tempfile.TemporaryDirectory() as directory:
            current, nominal, plain, filtered = self.band_limited_pair(
                directory, trace, residual_low_pass_hz=20.0)
        # The physics estimate is passed through untouched; only what the
        # network adds to it is smoothed, by the training-side discretisation.
        expected = nominal[current] + low_pass_at((plain - nominal)[current], 20.0)
        np.testing.assert_allclose(filtered[current], expected, atol=1e-12)
        np.testing.assert_array_equal(filtered[:SPAN - 1], nominal[:SPAN - 1])
        self.assertGreater(np.abs(filtered[current] - plain[current]).max(), 1e-6)

    def test_observation_low_pass_reaches_the_features(self):
        trace = np.zeros((3, 60))
        trace[2, 20:] = 1.0        # a step in the measured carriage velocity
        with tempfile.TemporaryDirectory() as directory:
            _, _, plain, filtered = self.band_limited_pair(
                directory, trace, observation_low_pass_hz=20.0)
        # A step reaches the features gradually, so the two differ while it
        # settles and agree once the one-pole has caught up.
        self.assertGreater(np.abs(filtered[21:30] - plain[21:30]).max(), 1e-3)
        np.testing.assert_allclose(filtered[-5:], plain[-5:], atol=1e-4)

    def test_absent_band_limits_change_nothing(self):
        rng = np.random.RandomState(31)
        trace = rng.normal(size=(3, 70))
        with tempfile.TemporaryDirectory() as directory:
            _, _, plain, same = self.band_limited_pair(directory, trace,
                                                       residual_low_pass_hz=0.0,
                                                       observation_low_pass_hz=0.0)
        np.testing.assert_array_equal(plain, same)

    def test_reference_phase_and_amplitude(self):
        time = np.arange(600) / RATE
        omega = 2 * np.pi * 5
        velocity = 0.1 * np.sin(omega * time)
        acceleration = low_pass(omega * 0.1 * np.cos(omega * time))
        np.testing.assert_allclose(reference_acceleration(velocity)[30:-6],
                                   acceleration[30:-6], atol=0.0015)

    def test_output_delay_uses_timestamps(self):
        row = features(*np.zeros((3, SPAN)))
        size = len(row)
        state = dict(weights=np.zeros((size + 1, 1)).tolist(),
                     x_scaler=dict(mean=[0] * size, scale=[1] * size),
                     y_scaler=dict(mean=[0], scale=[1]))
        checkpoint = dict(feature_taps=TAPS.tolist(), rate_hz=RATE, residual=state,
                          output_delay_s=0.0075, output_gain=1.0)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "model.json"
            path.write_text(json.dumps(checkpoint), encoding="utf-8")
            online = AccelerationModel(path)
            time = np.cumsum(np.resize([0.004, 0.006], 40))
            estimate = [online.step(2*t, 0.0, 0.0, t) for t in time]
        np.testing.assert_allclose(estimate[SPAN + 2:], 2*(time[SPAN + 2:] - 0.0075), atol=1e-12)

    def test_history_oscillator_infers_unseen_frequency(self):
        omega = 2 * np.pi * 2.5
        history = 0.04 + 0.17 * np.sin(omega * OSCILLATOR_TIME + 0.3)
        prediction, quality = oscillator(history[None, :])
        expected = 0.04 * H + 0.17 * (np.cos(0.3) - np.cos(omega * H + 0.3)) / omega
        np.testing.assert_allclose(prediction[0, ::2], expected, atol=1e-7)
        self.assertLess(quality[0], 1e-6)


if __name__ == "__main__":
    unittest.main()
