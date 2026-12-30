#!/usr/bin/env python3
"""The rocking generator, the degraded relay and the estimators; no ROS."""

import os
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))
from sim_joint_compensation import rocking, working_pose  # noqa: E402
from sim_joint_compensation.compensator import BaseSample  # noqa: E402
from sim_joint_compensation.degrade import Relay  # noqa: E402
from sim_joint_compensation.estimators import (  # noqa: E402
    ESTIMATORS, SampleClock, angular_velocity, euler, mount)
from sim_joint_compensation.kinematics import rotation_log  # noqa: E402
from sim_joint_compensation.predictors import History, Oscillator  # noqa: E402

CONFIG = HERE.parent / "config"
ROCKING = yaml.safe_load((CONFIG / "rocking.yaml").read_text(encoding="utf-8"))
TURN = dict(ROCKING, **yaml.safe_load((CONFIG / "rocking_turn.yaml").read_text(encoding="utf-8")))
RELAY = yaml.safe_load((CONFIG / "degraded_odometry.yaml").read_text(encoding="utf-8"))
FILTERS = yaml.safe_load((CONFIG / "estimators.yaml").read_text(encoding="utf-8"))["estimators"]
SHORT = dict(ROCKING, duration_s=20.0)


class Generator(unittest.TestCase):
    def test_same_seed_same_trajectory(self):
        a, b, c = (rocking.generate(SHORT, seed=s) for s in (5, 5, 6))
        np.testing.assert_array_equal(a.delta, b.delta)
        self.assertGreater(np.abs(a.delta - c.delta).max(), 1e-3)

    def test_scale_multiplies_and_starts_at_rest(self):
        one, two = (rocking.generate(SHORT, scale=s) for s in (1.0, 2.0))
        np.testing.assert_allclose(two.delta[:, 3:], 2 * one.delta[:, 3:], atol=1e-12)
        np.testing.assert_allclose(one.delta[[0, -1]], 0.0, atol=1e-12)

    def test_angles_are_limited_smoothly(self):
        delta = rocking.generate(SHORT, scale=100.0).delta
        self.assertLessEqual(np.abs(delta[:, 3:]).max(), ROCKING["angle_limit_rad"])
        x = np.linspace(-1, 1, 20001)
        y = rocking.soft_limit(x, 0.14)
        np.testing.assert_allclose(y[np.abs(x) < 0.09], x[np.abs(x) < 0.09])
        slope = np.diff(y) / np.diff(x)
        self.assertLess(np.abs(np.diff(slope)).max(), 0.005)        # no kink

    def test_units_and_the_rigid_rotation(self):
        """Pitch of 1 mrad moves an arm base 0.38 m up by 0.38 mm forward and,
        0.19 m ahead of the pivot, 0.19 mm down; roll moves it to the right."""
        for angle, expected in (((0, 1e-3, 0), (0.38e-3, 0, -0.19e-3)),
                                ((1e-3, 0, 0), (0, -0.38e-3, 0))):
            arm = np.array(ROCKING["arm_base_from_pivot_m"])
            np.testing.assert_allclose(rocking.matrices(*angle) @ arm - arm, expected, atol=5e-7)
        delta = rocking.generate(SHORT).delta
        self.assertAlmostEqual(np.polyfit(delta[:, 4], delta[:, 0], 1)[0], 0.38, delta=0.01)

    def test_gantry_commands_reproduce_the_motion(self):
        motion = rocking.generate(TURN)
        position, velocity, attitude = motion.gantry(0.05)
        yaw, pitch, roll = attitude.T
        lever = np.array([0, 0, 0.05])
        base = position + rocking.matrices(roll, pitch, yaw) @ lever - lever
        np.testing.assert_allclose(base, motion.delta[:, :3], atol=1e-12)
        np.testing.assert_allclose(np.cumsum(velocity, axis=0)[-1] / 200.0, position[-1], atol=1e-4)

    def test_turn_response(self):
        turn = TURN["turn"]
        t = np.arange(0, 7, 0.005)
        rate = rocking.turn_rate(t, turn) / turn["rate_rad_s"]
        self.assertAlmostEqual(t[np.argmax(rate >= 0.5)], 0.75, delta=0.05)
        self.assertTrue(1.10 <= rate.max() <= 1.26, rate.max())
        delta = rocking.generate(TURN).delta
        self.assertAlmostEqual(delta[-1, 5], 0.25 * 7.0, places=2)
        np.testing.assert_allclose(delta[:400, 3:5], 0.0, atol=1e-9)        # no turn, no rocking

    def test_replay_round_trip_and_sample_file(self):
        motion = rocking.generate(dict(ROCKING, duration_s=10.0))
        handle, path = tempfile.mkstemp(suffix=".csv")
        os.close(handle)
        try:
            motion.write(path)
            np.testing.assert_allclose(rocking.replay(path).delta, motion.delta, atol=1e-6)
            with open(path, "w") as stream:
                stream.write("t,x\n0,0\n")
            with self.assertRaises(ValueError):
                rocking.replay(path)
        finally:
            os.remove(path)
        self.assertGreater(rocking.replay(str(CONFIG / "replay_example.csv")).duration, 1.0)


def relayed(motion=None, seconds=30.0, seed=1, **changes):
    """(frames, true pose lookup) of a relay fed at 200 Hz."""
    relay = Relay(dict(RELAY, **changes), seed)
    frames = []
    for k in range(int(seconds * 1000)):
        now = k / 1000.0
        if k % 5 == 0:
            d = motion.delta[k // 5] if motion else np.zeros(6)
            relay.push(now, d[:3], rocking.matrices(*d[3:]))
        frames += relay.pop(now)
    return frames


class Degraded(unittest.TestCase):
    def test_noise_of_the_twist_at_rest_is_that_of_the_real_relay(self):
        frames = relayed()[10:]
        linear, angular = (np.abs([f[i] for f in frames]) for i in (3, 4))
        for value in list(np.percentile(linear, 99, axis=0)) + list(np.percentile(angular, 99, axis=0)):
            self.assertTrue(0.05 <= value <= 0.14, value)

    def test_delay_order_and_determinism(self):
        frames = relayed(seconds=5.0, delay_s=0.04)
        stamps = np.array([f[0] for f in frames])
        self.assertTrue(np.all(np.diff(stamps) >= 0))
        self.assertGreaterEqual(stamps[0], 0.04)
        again = relayed(seconds=5.0, delay_s=0.04)
        np.testing.assert_array_equal(frames[-1][1], again[-1][1])

    def test_mount_is_undone_by_the_node_side(self):
        offset, angles = [0.193, 0.011, 0.378], [0.0195, 0.0232, 0.0]
        relay = Relay(dict(RELAY, mount_xyz_m=offset, mount_rpy_rad=angles, position_noise_m=0.0,
                           angle_noise_rad=0.0, jitter_s=0.0, burst_chance=0.0, delay_s=0.0))
        position, rotation = np.array([1.0, 2.0, 3.0]), rocking.matrices(0.02, -0.03, 0.7)
        relay.push(0.0, position, rotation)
        _, p, r, v, w = relay.pop(0.0)[0]
        p, r, _, _ = mount(p, r, v, w, np.array(offset), rocking.matrices(*angles))
        np.testing.assert_allclose(p, position, atol=1e-12)
        np.testing.assert_allclose(r, rotation, atol=1e-12)


class Estimators(unittest.TestCase):
    def test_angles_and_rates(self):
        a, rates, h = np.array([0.02, -0.05, 1.3]), np.array([0.3, -0.2, 0.25]), 1e-6
        r0, r1 = rocking.matrices(*a), rocking.matrices(*(a + h * rates))
        np.testing.assert_allclose(euler(r0), a, atol=1e-12)
        np.testing.assert_allclose(angular_velocity(a, rates), rotation_log(r1 @ r0.T) / h, atol=1e-5)

    def phase(self, kind, hz=1.27):
        """Phase (deg, negative lags) and gain of the filtered pitch."""
        f = ESTIMATORS[kind](FILTERS[kind])
        t = np.arange(0, 12, 0.005)
        out = np.array([euler(f.update(s, s, np.zeros(3),
                                       rocking.matrices(0, 0.004 * np.sin(2 * np.pi * hz * s), 0)).rotation)[1]
                        for s in t])
        keep = t >= 12 - 6 / hz
        ratio = 2 * np.mean(out[keep] * np.exp(-2j * np.pi * hz * t[keep])) / (-1j * 0.004)
        return np.degrees(np.angle(ratio)), abs(ratio)

    def test_phase_at_the_rocking_frequency(self):
        for kind in ("kalman", "oscillator"):
            angle, gain = self.phase(kind)
            self.assertLess(abs(angle), 15.0, kind)
            self.assertAlmostEqual(gain, 1.0, delta=0.1, msg=kind)
        self.assertAlmostEqual(self.phase("butterworth")[0], -13.0, delta=1.5)

    def test_sample_clock_removes_jitter_and_survives_a_gap(self):
        random = np.random.RandomState(0)
        clock, errors = SampleClock(0.005, 0.02), []
        for k in range(4000):
            if 2000 <= k < 2030:
                continue
            taken = 0.005 * k
            errors.append(clock(taken + 0.02 + 0.002 * random.standard_normal()) - taken)
        self.assertLess(np.std(errors[500:]), 0.0005)
        self.assertLess(np.abs(errors[-1]), 0.001)

    def test_oscillator_forecasts_a_shaken_swing_better_than_extrapolation(self):
        """A swing with faster shaking and measurement noise on top, 40 ms
        ahead: the oscillator model against either filter's own velocity."""
        random, ahead = np.random.RandomState(3), 0.04
        filters = {k: ESTIMATORS[k](FILTERS[k]) for k in ("kalman", "oscillator")}
        history, errors = History(1), {"model": [], "kalman": [], "oscillator": []}

        def pitch(s):
            return 0.005 * np.sin(2 * np.pi * 1.27 * s) + 0.0015 * np.sin(2 * np.pi * 7.3 * s)
        for s in np.arange(0, 12, 0.005):
            seen = rocking.matrices(0, pitch(s) + 1e-4 * random.standard_normal(), 0)
            base = {k: f.update(s, s, np.zeros(3), seen) for k, f in filters.items()}
            if s < 4:
                continue
            for k, b in base.items():
                errors[k].append(euler(b.rotation)[1] + ahead * b.angular[1] - pitch(s + ahead))
            history.push(base["oscillator"], np.zeros(6))
            errors["model"].append(euler(base["oscillator"].rotation)[1] - pitch(s + ahead)
                                   + Oscillator(200).step(history, ahead).base_delta[4])
        rms = {k: float(np.sqrt(np.mean(np.square(v)))) for k, v in errors.items()}
        self.assertLess(rms["model"], 0.8 * rms["kalman"], rms)

    def test_without_a_model_the_oscillator_is_not_valid(self):
        history = History(1)
        history.push(BaseSample(0, np.zeros(3), np.eye(3), np.zeros(3), np.zeros(3)), np.zeros(6))
        self.assertFalse(Oscillator(50).step(history, 0.02).valid)


class WorkingPose(unittest.TestCase):
    def test_the_gripper_is_level_and_points_ahead(self):
        for heading in (0.0, 0.7, -2.0):
            rotation = working_pose.tool_ahead(heading)
            np.testing.assert_allclose(rotation @ rotation.T, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(rotation), 1.0)
            np.testing.assert_allclose(rotation[:, 0], (np.cos(heading), np.sin(heading), 0.0), atol=1e-12)
            np.testing.assert_allclose(rotation[:, 2], (0.0, 0.0, -1.0), atol=1e-12)


if __name__ == "__main__":
    unittest.main()
