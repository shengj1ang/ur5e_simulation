"""Checks for the online/offline residual features and acceleration target."""

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

import models
from acceleration_model import AccelerationModel, RATE, SPAN, TAPS, features
from train_acceleration import low_pass, reference_acceleration
from train_history import H, OSCILLATOR_TIME, oscillator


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
