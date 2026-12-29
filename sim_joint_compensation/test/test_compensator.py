#!/usr/bin/env python3
"""The parts that need no ROS. Runs under nosetests or directly."""

from pathlib import Path
import sys
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))
from sim_joint_compensation.compensator import BaseSample, Fault, JointCompensator  # noqa: E402
from sim_joint_compensation.kinematics import Chain, rotation_exp, rotation_log  # noqa: E402
from sim_joint_compensation.predictors import BaseForward, Extrapolate, Prediction, Predictor  # noqa: E402

JOINTS = ["j%d" % i for i in range(6)]
# UR5e proportions: xyz, rpy, axis of each joint in its parent.
GEOMETRY = [((0, 0, .163), (0, 0, 0), (0, 0, 1)), ((0, .138, 0), (0, 1.5708, 0), (0, 1, 0)),
            ((0, -.131, .425), (0, 0, 0), (0, 1, 0)), ((0, 0, .392), (0, 1.5708, 0), (0, 1, 0)),
            ((0, .127, 0), (0, 0, 0), (0, 0, 1)), ((0, 0, .1), (0, 0, 0), (0, 1, 0))]
URDF = "<robot name='t'>" + "".join(
    "<joint name='j%d' type='revolute'><parent link='l%d'/><child link='l%d'/>"
    "<origin xyz='%s' rpy='%s'/><axis xyz='%s'/></joint>"
    % ((i, i, i + 1) + tuple(" ".join(map(str, part)) for part in row))
    for i, row in enumerate(GEOMETRY)) + (
    "<joint name='tool' type='fixed'><parent link='l6'/><child link='tip'/>"
    "<origin xyz='0 .1 0' rpy='0 0 1.5708'/></joint></robot>")
SETTINGS = dict(lead_s=0.0, stale_s=0.06, joint_min=[-3.0] * 6, joint_max=[3.0] * 6,
                max_joint_speed=3.0, max_joint_residual=0.025, max_following_error=0.2,
                max_servo_offset=0.05, max_base_acceleration=10.0, sigma_min=0.05,
                max_damping=0.2)
Q0 = np.array([0.0, -1.57, 1.57, 0.0, 1.57, 1.57])
DT = 0.02
CHAIN = Chain(URDF, "l0", "tip", JOINTS)
MODEL = HERE.parent / "config" / "models" / "base_forward_y_50hz.json"


def base_at(t, amplitude=0.03, hz=1.0, yaw=0.0):
    w = 2 * np.pi * hz
    return BaseSample(t, [0.0, amplitude * np.sin(w * t), 1.0],
                      rotation_exp([0, 0, yaw * np.sin(w * t)]),
                      [0.0, amplitude * w * np.cos(w * t), 0.0],
                      [0, 0, yaw * w * np.cos(w * t)])


def make(predictor=None, **changes):
    return JointCompensator(CHAIN, predictor or Extrapolate(50), dict(SETTINGS, **changes))


def tool(base, q):
    rotation, position, _ = CHAIN.solve(q)
    return base.rotation @ rotation, base.position + base.rotation @ position


class Kinematics(unittest.TestCase):
    def test_jacobian_is_the_derivative(self):
        rotation, position, jacobian = CHAIN.solve(Q0)
        for i in range(6):
            q = Q0.copy()
            q[i] += 1e-6
            r, p, _ = CHAIN.solve(q)
            numeric = np.concatenate((p - position, rotation_log(r @ rotation.T))) / 1e-6
            np.testing.assert_allclose(jacobian[:, i], numeric, atol=1e-5)

    def test_wrong_joint_order_is_refused(self):
        with self.assertRaises(ValueError):
            Chain(URDF, "l0", "tip", JOINTS[::-1])


class Holding(unittest.TestCase):
    def test_tool_stays_put_on_a_moving_and_yawing_base(self):
        core, offset = make(), np.full(6, 0.01)
        q = Q0.copy()
        start = base_at(0.0, yaw=0.03)
        core.enable(start, q, q + offset)
        r0, p0 = tool(start, q)
        for k in range(1, 200):
            base = base_at(k * DT, yaw=0.03)
            core.observe(base, q)
            q = core.step(k * DT, base, q, k * DT) - offset
            r, p = tool(base, q)
            self.assertLess(np.linalg.norm(p - p0), 2e-4)
            self.assertLess(np.linalg.norm(rotation_log(r @ r0.T)), 1e-3)

    def test_enabling_on_a_still_base_does_not_move_the_command(self):
        core, still = make(), base_at(0.0, amplitude=0.0)
        commanded = Q0 + 0.02
        core.enable(still, Q0, commanded)
        core.observe(still, Q0)
        np.testing.assert_allclose(core.step(0.0, still, Q0, 0.0), commanded, atol=1e-9)

    def test_lead_compensates_delay(self):
        def worst(lead):
            core, q, pending = make(lead_s=lead), Q0.copy(), []
            core.enable(base_at(0.0), q, q)
            _, p0 = tool(base_at(0.0), q)
            errors = []
            for k in range(1, 150):
                base = base_at(k * DT)
                core.observe(base, q)
                pending.append(core.step(k * DT, base, q, k * DT))
                q = pending[-3] if len(pending) > 2 else q      # 40 ms late
                errors.append(np.linalg.norm(tool(base, q)[1] - p0))
            return max(errors[50:])
        self.assertLess(worst(0.04), 0.3 * worst(0.0))


class Limits(unittest.TestCase):
    def test_speed(self):
        core = make(max_joint_speed=0.1)
        core.enable(base_at(0.0), Q0, Q0)
        last = Q0
        for k in range(1, 50):
            command = core.step(k * DT, base_at(k * DT), last, k * DT)
            self.assertLessEqual(np.max(np.abs(command - last)), 0.1 * DT + 1e-12)
            last = command

    def test_joint_range(self):
        top = Q0 + 0.01
        core = make(joint_max=top.tolist())
        core.enable(base_at(0.0), Q0, Q0)
        for k in range(1, 100):
            command = core.step(k * DT, base_at(k * DT), core.q, k * DT)
            self.assertTrue(np.all(command <= top))

    def test_residual_is_clipped_and_not_accumulated(self):
        class Loud(Predictor):
            def step(self, history, lead):
                return Prediction(np.zeros(6), np.full(6, 5.0))
        still = base_at(0.0, amplitude=0.0)
        core = make(Loud(50))
        core.enable(still, Q0, Q0)
        for k in range(20):
            now = BaseSample(k * DT, still.position, still.rotation, still.linear, still.angular)
            command = core.step(k * DT, now, Q0, k * DT)
        np.testing.assert_allclose(command, Q0 + 0.025, atol=1e-6)

    def test_implausible_or_invalid_predictions_fall_back(self):
        class Wrong(Predictor):
            value = 1.0

            def step(self, history, lead):
                return Prediction([0, self.value, 0, 0, 0, 0])
        for value in (1.0, float("nan")):
            predictor = Wrong(50)
            predictor.value = value
            core = make(predictor, lead_s=0.04)
            still = base_at(0.0, amplitude=0.0)
            core.enable(still, Q0, Q0)
            core.observe(still, Q0)
            np.testing.assert_allclose(core.step(0.0, still, Q0, 0.0), Q0, atol=1e-9)
            self.assertEqual(core.fallbacks, 1)


class Faults(unittest.TestCase):
    def test_stale_inputs(self):
        for base_stamp, joint_stamp in ((0.0, 0.1), (0.1, 0.0)):
            core = make()
            core.enable(base_at(0.0), Q0, Q0)
            with self.assertRaises(Fault):
                core.step(0.1, base_at(base_stamp), Q0, joint_stamp)

    def test_future_stamps(self):
        """One period ahead is accepted, unless a tolerance is asked for."""
        for tolerance, ahead, fine in ((0.0, 0.015, True), (0.0, 0.025, False),
                                       (0.03, 0.025, True), (0.03, 0.035, False)):
            core = make(future_tolerance_s=tolerance)
            core.enable(base_at(0.0), Q0, Q0)
            if fine:
                core.step(0.0, base_at(ahead), Q0, 0.0)
            else:
                with self.assertRaises(Fault):
                    core.step(0.0, base_at(ahead), Q0, 0.0)

    def test_blocked_arm(self):
        core = make()
        core.enable(base_at(0.0), Q0, Q0)
        with self.assertRaises(Fault):
            core.step(DT, base_at(DT), Q0 + 0.3, DT)

    def test_refuses_a_singular_or_unsettled_start(self):
        with self.assertRaises(Fault):
            make().enable(base_at(0.0), Q0, Q0 + 0.1)
        straight = np.array([0.0, -1.57, 0.0, 0.0, 0.0, 0.0])
        with self.assertRaises(Fault):
            make().enable(base_at(0.0), straight, straight)


class Forward(unittest.TestCase):
    def test_beats_extrapolation_on_a_tone_it_was_trained_near(self):
        model = BaseForward(50, str(MODEL))
        core = make(model)
        errors = {"model": [], "extrapolate": []}
        for k in range(400):
            core.observe(base_at(k * DT, 0.02, 2.0), Q0)
            if k * DT < 3.0:
                continue
            truth = base_at(k * DT + 0.06, 0.02, 2.0).position[1] - core.history.position[0, 1]
            for name, p in (("model", model), ("extrapolate", core.fallback)):
                errors[name].append(p.step(core.history, 0.06).base_delta[1] - truth)
        rms = {k: np.sqrt(np.mean(np.square(v))) for k, v in errors.items()}
        self.assertLess(rms["model"], 0.7 * rms["extrapolate"], rms)

    def test_not_ready_and_wrong_rate(self):
        model = BaseForward(50, str(MODEL))
        core = make(model)
        core.observe(base_at(0.0), Q0)
        self.assertFalse(model.step(core.history, 0.04).valid)
        with self.assertRaises(ValueError):
            BaseForward(125, str(MODEL))


if __name__ == "__main__":
    unittest.main()
