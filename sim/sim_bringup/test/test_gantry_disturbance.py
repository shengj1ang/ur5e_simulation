"""Pin down the per-axis base-response plumbing in gantry_disturbance.py.

Imports the node module - which imports rospy, but calls no init_node - the
same way test_wait_for_arm_settle.py imports its script. Nothing here starts a
master.

What matters is that the parameters keep accepting what every archived command
passes (one number, or 0 for none) while also taking one value per axis, and
that a per-axis setting reaches the right axis and only that axis.
"""

import importlib.util
import math
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np
import rospkg


SCRIPT = Path(rospkg.RosPack().get_path("sim_bringup"))/"scripts"/"gantry_disturbance.py"
SPEC = importlib.util.spec_from_file_location("gantry_disturbance", SCRIPT)
gantry = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(gantry)


class PerAxisTest(unittest.TestCase):
    """`per_axis` is what turns a parameter into one value per axis."""

    def test_scalar_broadcasts(self):
        self.assertEqual(gantry.per_axis(20.61, "f"), [20.61, 20.61, 20.61])
        self.assertEqual(gantry.per_axis(0, "f"), [0.0, 0.0, 0.0])

    def test_integer_is_accepted_as_a_number(self):
        """rosrun passes _base_response_frequency:=0 as an int."""
        self.assertEqual(gantry.per_axis(3, "f"), [3.0, 3.0, 3.0])

    def test_single_tone_keeps_the_legacy_response_on_x_and_z(self):
        with patch.object(gantry.rospy, 'get_param', side_effect=lambda name, default: default):
            frequency, damping = gantry.response_parameters(False)
            self.assertEqual(frequency, [20.61] * 3)
            self.assertEqual(damping, [0.25] * 3)

    def test_multisine_defaults_to_per_axis_but_can_override_either_parameter(self):
        with patch.object(gantry.rospy, 'get_param', side_effect=lambda name, default: default):
            frequency, damping = gantry.response_parameters(True)
            self.assertEqual(list(zip(frequency, damping)), list(gantry.BASE_RESPONSE_PER_AXIS))
        with patch.object(gantry.rospy, 'get_param', side_effect=lambda name, default:
                          0 if name == '~base_response_frequency' else default):
            self.assertEqual(gantry.response_parameters(True), ([0.0] * 3, damping))

    def test_list_of_three_is_taken_per_axis(self):
        self.assertEqual(gantry.per_axis([1.0, 2.0, 3.0], "f"), [1.0, 2.0, 3.0])
        self.assertEqual(gantry.per_axis((1, 2, 3), "f"), [1.0, 2.0, 3.0])

    def test_wrong_length_is_rejected(self):
        for value in ([1.0], [1.0, 2.0], [1.0, 2.0, 3.0, 4.0]):
            with self.assertRaises(ValueError) as caught:
                gantry.per_axis(value, "base_response_frequency")
            self.assertIn("base_response_frequency", str(caught.exception))

    def test_non_numbers_are_rejected(self):
        for value in ("20.61", None, True, {"x": 1}):
            with self.assertRaises(ValueError):
                gantry.per_axis(value, "f")

    def test_non_finite_is_rejected(self):
        for value in (float("nan"), float("inf"), [1.0, float("nan"), 3.0]):
            with self.assertRaises(ValueError) as caught:
                gantry.per_axis(value, "f")
            self.assertIn("finite", str(caught.exception))

    def test_defaults_have_one_pair_per_translation_axis(self):
        self.assertEqual(len(gantry.BASE_RESPONSE_PER_AXIS), gantry.TRANSLATION_AXES)
        for frequency, damping in gantry.BASE_RESPONSE_PER_AXIS:
            # A zero frequency is the documented "this axis needs no
            # correction", which z uses; anything else has to be a usable
            # second-order model, and well under the 200 Hz publish rate.
            self.assertGreaterEqual(frequency, 0.0)
            self.assertLess(frequency, 100.0)
            self.assertGreaterEqual(damping, 0.0)
            if frequency == 0.0:
                self.assertEqual(damping, 0.0)
            else:
                self.assertGreater(damping, 0.0)

    def test_a_zero_frequency_axis_is_left_uncorrected(self):
        """(0, 0) in BASE_RESPONSE_PER_AXIS has to mean "publish as asked".

        No axis uses it today - all three ended up with a model - but it is
        the documented way to switch one off, and an axis measured flat in a
        later run would take it.
        """
        frequencies = [0.0, 20.61, 0.0]
        filters = [None if f <= 0.0 else gantry.BaseResponse(f, 0.25)
                   for f in frequencies]
        out = gantry.correct(filters, np.array([1.0, 2.0, 3.0]), 0.005)
        self.assertEqual(out[0], 1.0)
        self.assertEqual(out[2], 3.0)
        self.assertNotEqual(out[1], 2.0)

    def test_the_deployed_dampings_span_the_overshoot_boundary(self):
        """The three axes needed different shapes, not just different scales.

        1/sqrt(2) is where a second-order low pass stops overshooting below
        resonance. Y is under it because Y overshoots 12.7 % at 8 Hz; Z is at
        it because Z's gain is flat. If a later identification collapses them
        onto one damping, this test is the thing that should be deleted
        deliberately rather than quietly.
        """
        dampings = [pair[1] for pair in gantry.BASE_RESPONSE_PER_AXIS
                    if pair[0] > 0.0]
        self.assertGreater(len(set(dampings)), 1,
                           "all three axes share a damping, so nothing here needed "
                           "per-axis parameters")
        flat = 1.0/math.sqrt(2.0)
        self.assertLess(gantry.BASE_RESPONSE_PER_AXIS[gantry.AXES.index("y")][1], flat)

    def test_the_scalar_constants_are_still_y(self):
        """bench.py imports these two names and drives one axis at a time."""
        self.assertEqual(
            (gantry.BASE_RESPONSE_FREQUENCY, gantry.BASE_RESPONSE_DAMPING),
            gantry.BASE_RESPONSE_PER_AXIS[gantry.AXES.index("y")])


class CorrectTest(unittest.TestCase):
    """`correct` has to route each component through its own filter."""

    def filters(self, frequencies, dampings=None):
        dampings = dampings or [0.25]*len(frequencies)
        return [None if f <= 0.0 else gantry.BaseResponse(f, d)
                for f, d in zip(frequencies, dampings)]

    def test_a_none_axis_passes_through_untouched(self):
        filters = self.filters([0.0, 20.61, 0.0])
        out = gantry.correct(filters, np.array([1.0, 1.0, 1.0]), 0.005)
        self.assertEqual(out[0], 1.0)
        self.assertEqual(out[2], 1.0)
        # The filter starts from rest, so its first output is not the input.
        self.assertNotEqual(out[1], 1.0)

    def test_each_axis_uses_its_own_parameters(self):
        """Two axes driven identically but modelled differently must differ."""
        filters = self.filters([10.0, 40.0, 20.61])
        step = 1.0/200.0
        drive = np.sin(2.0*np.pi*8.0*np.arange(400)*step)
        out = np.array([gantry.correct(filters, np.array([v, v, v]), step)
                        for v in drive])
        tail = out[200:]
        self.assertFalse(np.allclose(tail[:, 0], tail[:, 1]))
        self.assertFalse(np.allclose(tail[:, 1], tail[:, 2]))

    def test_identical_parameters_give_identical_axes(self):
        filters = self.filters([20.61, 20.61, 20.61])
        step = 1.0/200.0
        drive = np.sin(2.0*np.pi*5.0*np.arange(200)*step)
        out = np.array([gantry.correct(filters, np.array([v, v, v]), step)
                        for v in drive])
        np.testing.assert_allclose(out[:, 0], out[:, 1])
        np.testing.assert_allclose(out[:, 1], out[:, 2])

    def test_axes_do_not_share_filter_state(self):
        """Only x is driven; y and z must stay at zero, not pick up x's history."""
        filters = self.filters([20.61, 20.61, 20.61])
        step = 1.0/200.0
        for value in np.sin(2.0*np.pi*5.0*np.arange(200)*step):
            out = gantry.correct(filters, np.array([value, 0.0, 0.0]), step)
            self.assertEqual(out[1], 0.0)
            self.assertEqual(out[2], 0.0)
        self.assertNotEqual(out[0], 0.0)


class AngularMotionTest(unittest.TestCase):
    def test_angular_derivatives_of_composed_rotations(self):
        from tf.transformations import euler_matrix
        angular_motion = gantry.import_local('gantry_kinematics').angular_motion
        angles = np.array([0.2, -0.3, 0.4])
        rates = np.array([0.4, -0.5, 0.6])
        accelerations = np.array([-0.7, 0.8, 0.9])

        def rotation(t):
            return euler_matrix(*(angles + t*rates + 0.5*t*t*accelerations))[:3, :3]

        h = 1e-4
        middle, before, after = rotation(0), rotation(-h), rotation(h)
        derivative = (after - before)/(2*h)
        omega_skew = derivative @ middle.T
        alpha_skew = ((after - 2*middle + before)/(h*h)) @ middle.T + derivative @ derivative.T
        omega, alpha = angular_motion(angles, rates, accelerations)
        np.testing.assert_allclose(omega, omega_skew[[2, 0, 1], [1, 2, 0]], atol=1e-8)
        np.testing.assert_allclose(alpha, alpha_skew[[2, 0, 1], [1, 2, 0]], atol=1e-7)


class BaseResponseTest(unittest.TestCase):
    """The filter itself, which the identification fits and the node applies."""

    def gain_and_phase(self, frequency, damping, tone, rate=200.0,
                       cycles=30, skip=10):
        step = 1.0/rate
        count = int(round(cycles*rate/tone))
        start = int(round(skip*rate/tone))
        times = np.arange(count)*step
        drive = np.sin(2.0*np.pi*tone*times)
        filtered = gantry.BaseResponse(frequency, damping)
        out = np.array([filtered(float(v), 0.0 if i == 0 else step)
                        for i, v in enumerate(drive)])

        def phasor(values):
            t = times[start:] - times[start]
            omega = 2.0*np.pi*tone
            design = np.column_stack((np.ones(len(t)), np.cos(omega*t), np.sin(omega*t)))
            c = np.linalg.lstsq(design, values[start:], rcond=None)[0]
            return complex(c[1], -c[2])

        ratio = phasor(out)/phasor(drive)
        return abs(ratio), math.degrees(np.angle(ratio))

    def test_dc_gain_is_one(self):
        gain, phase = self.gain_and_phase(20.61, 0.25, 0.25)
        self.assertAlmostEqual(gain, 1.0, places=3)
        self.assertAlmostEqual(phase, 0.0, delta=0.5)

    def test_it_overshoots_and_lags_below_resonance(self):
        """Underdamped, so the gain rises above one before it falls."""
        gain, phase = self.gain_and_phase(20.61, 0.25, 8.0)
        self.assertGreater(gain, 1.0)
        self.assertLess(phase, 0.0)

    def test_a_higher_natural_frequency_is_flatter(self):
        low, _ = self.gain_and_phase(20.61, 0.25, 8.0)
        high, _ = self.gain_and_phase(60.0, 0.25, 8.0)
        self.assertLess(abs(high - 1.0), abs(low - 1.0))

    def test_more_damping_overshoots_less(self):
        light, _ = self.gain_and_phase(20.61, 0.25, 8.0)
        heavy, _ = self.gain_and_phase(20.61, 0.9, 8.0)
        self.assertLess(heavy, light)

    def test_a_zero_step_holds_the_output(self):
        """A repeated stamp must not advance the filter or divide by zero."""
        filtered = gantry.BaseResponse(20.61, 0.25)
        filtered(1.0, 0.0)
        for _ in range(5):
            filtered(1.0, 1.0/200.0)
        held = filtered(1.0, 0.0)
        self.assertEqual(filtered(1.0, 0.0), held)


if __name__ == "__main__":
    unittest.main()
