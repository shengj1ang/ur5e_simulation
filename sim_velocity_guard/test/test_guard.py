#!/usr/bin/env python3
"""The parts that need no ROS. Runs under nosetests or directly."""

from pathlib import Path
import sys
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "src")]
from sim_velocity_guard.guard import Fault, VelocityGuard  # noqa: E402

SETTINGS = dict(command_timeout_s=0.1, joint_state_timeout_s=0.1, max_linear_speed=1.0,
                max_angular_speed=2.0, max_joint_speed=3.0, joint_min=[-3.0] * 6,
                joint_max=[3.0] * 6, limit_slowdown_s=0.2)


class Identity:
    """Joint i moves the tool along twist axis i, so joint speed == twist."""

    def __init__(self, gains=np.ones(6)):
        self.jacobian = np.diag(gains)

    def solve(self, q):
        return None, None, self.jacobian


def guard(chain=None, **changes):
    return VelocityGuard(chain or Identity(), dict(SETTINGS, **changes))


class Guard(unittest.TestCase):
    q = np.zeros(6)

    def test_normal_command_is_untouched(self):
        twist = np.array([.1, -.2, .05, .3, 0, -.1])
        out, scale = guard().filter(twist, 0.0, self.q, 0.0)
        np.testing.assert_array_equal(out, twist)
        self.assertEqual(scale, 1.0)

    def test_stale_or_bad_input_faults(self):
        for twist, command_age, joint_age in ((np.zeros(6), .11, 0), (np.zeros(6), 0, .11),
                                              ([np.nan] + [0] * 5, 0, 0), ([np.inf] + [0] * 5, 0, 0)):
            with self.assertRaises(Fault):
                guard().filter(twist, command_age, self.q, joint_age)

    def test_tool_speed_is_limited_and_direction_kept(self):
        twist = np.array([3.0, 4.0, 0, 0, 0, 1.0])
        out, _ = guard(max_joint_speed=100).filter(twist, 0, self.q, 0)
        np.testing.assert_allclose(out, twist / 5.0)
        out, _ = guard(max_joint_speed=100).filter([0, 0, 0, 8.0, 0, 0], 0, self.q, 0)
        self.assertAlmostEqual(out[3], 2.0)

    def test_joint_speed_is_limited_near_a_singularity(self):
        near = Identity([1, 1, .01, 1, 1, 1])
        out, _ = guard(near).filter([0, 0, 0.5, 0, 0, 0], 0, self.q, 0)
        self.assertAlmostEqual(out[2] / .01, 3.0)

    def test_slows_into_a_joint_limit_but_may_leave_it(self):
        q = np.array([2.98, 0, 0, 0, 0, 0])
        out, _ = guard().filter([.5, 0, 0, 0, 0, 0], 0, q, 0)
        self.assertAlmostEqual(out[0], 0.1)
        out, _ = guard().filter([-.5, 0, 0, 0, 0, 0], 0, q, 0)
        self.assertAlmostEqual(out[0], -0.5)

    def test_never_crosses_the_limit(self):
        g, q = guard(), np.array([2.5, 0, 0, 0, 0, 0])
        for _ in range(2500):
            q = q + 0.004 * g.filter([.9, 0, 0, 0, 0, 0], 0, q, 0)[0]
        self.assertLessEqual(q[0], 3.0)
        self.assertGreater(q[0], 2.99)

    def test_outside_a_limit_faults(self):
        with self.assertRaises(Fault):
            guard().filter(np.zeros(6), 0, np.array([0, 0, -3.01, 0, 0, 0]), 0)

    def test_bad_settings_are_refused(self):
        for bad in (dict(joint_min=[-3.0] * 5), dict(joint_min=[4.0] * 6), dict(command_timeout_s=0)):
            with self.assertRaises(ValueError):
                guard(**bad)


if __name__ == "__main__":
    unittest.main()
