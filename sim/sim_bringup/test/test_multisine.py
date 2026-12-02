"""Pin down the multisine generator: reproducibility, independence, derivatives, limits.

Everything here is arithmetic on the waveform. No ROS master, no Gazebo, no
clock - multisine.py imports neither rospy nor yaml at module level, so these
run under `catkin_make run_tests_sim_bringup` and equally under a bare
`python3 -m pytest`.

The derivative tests compare the closed-form p, p', p'' and p''' against
central differences of the order below, which is the only check that catches a
wrong product-rule term: an analytic jerk that is self-consistent but does not
belong to the acceleration above it would pass any test written in terms of
itself alone.
"""

import importlib.util
import math
from pathlib import Path
import unittest

import numpy as np
import rospkg


PACKAGE = Path(rospkg.RosPack().get_path("sim_bringup"))
SCRIPT = PACKAGE/"scripts"/"multisine.py"
SPEC = importlib.util.spec_from_file_location("multisine", SCRIPT)
multisine = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(multisine)

AXES = multisine.AXES


def config(**overrides):
    """A small, fast, fully specified base configuration."""
    base = dict(duration=2.0, ramp_up=0.5, ramp_down=0.5, rate=200.0,
                seed=12345, limit_samples=4001, normalisation_samples=2000,
                limits=dict(displacement=None, velocity=None,
                            acceleration=None, jerk=None),
                axes=dict(y=dict(amplitude=0.020, frequencies=[1.0, 2.5, 4.0])))
    base.update(overrides)
    return base


def build(**overrides):
    wave, _ = multisine.Multisine.from_config(config(**overrides))
    return wave


class PortabilityTest(unittest.TestCase):
    """The same configuration is the same waveform on every machine.

    ReproducibilityTest below checks that one configuration gives one waveform
    *within* an interpreter, which was true even while the waveform differed
    between numpy versions - so it caught nothing when `SeedSequence`'s
    `spawn_key` turned out not to be portable. These are hard-coded golden
    values instead, which is the only form of this test that can fail on one
    machine and pass on another.

    A failure here means the waveform has moved. That is sometimes intended -
    see axis_seed's docstring for the one time it was - but it invalidates
    every recorded result, so update these numbers only together with a note
    saying why and a re-run of whatever they feed.
    """

    # multisine.axis_seed(412195, index) for index 0..5.
    SEEDS = (7334218467325684847, 8056496568895912117, 8947920863878684850,
             6033370302133257355, 642283131277296468, 13808720473136545616)

    def test_axis_seed_is_fixed(self):
        for index, expected in enumerate(self.SEEDS):
            self.assertEqual(multisine.axis_seed(412195, index), expected, index)

    def test_axis_seed_does_not_use_spawn_key(self):
        """The portability defect, pinned so it cannot come back.

        A SeedSequence spawn_key of (0,) is ignored on numpy 1.17 and honoured
        on 1.26, so an axis derived that way is not portable. axis_seed must
        not agree with it on either version.
        """
        unportable = np.random.default_rng(
            np.random.SeedSequence(entropy=412195, spawn_key=(0,)))
        ours = np.random.default_rng(multisine.axis_seed(412195, 0))
        self.assertFalse(np.allclose(unportable.uniform(-1, 1, 4),
                                     ours.uniform(-1, 1, 4)))

    def test_axis_seeds_are_distinct(self):
        self.assertEqual(len(set(self.SEEDS)), len(self.SEEDS))

    def test_a_given_seed_is_used_verbatim(self):
        """A per-axis `seed` is the stream, not an input to the derivation."""
        wave = build(axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 2.5, 4.0],
                                      seed=777)))
        expected = np.random.default_rng(777).uniform(-math.pi, math.pi, 3)
        np.testing.assert_allclose(wave.waveforms["y"].phases, expected)

    def test_shipped_single_axis_phases(self):
        wave, _ = multisine.load(str(PACKAGE/"config"/"gantry_multisine.yaml"))
        np.testing.assert_allclose(
            wave.waveforms["y"].phases[:3],
            [-1.443211199, 0.352421903, -2.193823751], atol=1e-9)

    def test_shipped_xyz_phases(self):
        wave, _ = multisine.load(str(PACKAGE/"config"/"gantry_multisine_xyz.yaml"))
        for axis, expected in (("x", [-1.982856427, 1.821890850, 2.167564263]),
                               ("y", [-2.230688086, -2.645947650, -2.108469513]),
                               ("z", [-2.342031874, -0.420274948, 0.899165243])):
            np.testing.assert_allclose(wave.waveforms[axis].phases[:3], expected,
                                       atol=1e-9, err_msg=axis)

    def test_shipped_six_axis_phases(self):
        """Both groups, so the rotation group's seed offset is pinned too."""
        import yaml
        config = yaml.safe_load((PACKAGE/"config"/"gantry_multisine_6dof.yaml").read_text())
        translation, rotation = multisine.run_waveforms(config)
        expected = {"x": [-0.460880152, 2.094796298],
                    "y": [0.103092066, 3.089547601],
                    "z": [1.831866186, -2.526611536],
                    "roll": [-1.422209994, -0.443774544],
                    "pitch": [-1.433900368, -1.310434295],
                    "yaw": [-1.774960068, -0.215663943]}
        for wave in (translation, rotation):
            self.assertIsNotNone(wave)
            for axis in wave.axes:
                np.testing.assert_allclose(wave.waveforms[axis].phases,
                                           expected[axis], atol=1e-9, err_msg=axis)

    def test_rotation_group_does_not_collide_with_translation(self):
        """roll/pitch/yaw must not reuse x/y/z's streams."""
        import yaml
        config = yaml.safe_load((PACKAGE/"config"/"gantry_multisine_6dof.yaml").read_text())
        translation, rotation = multisine.run_waveforms(config)
        for linear, angular in zip(("x", "y", "z"), ("roll", "pitch", "yaw")):
            self.assertFalse(np.allclose(translation.waveforms[linear].phases,
                                         rotation.waveforms[angular].phases),
                             "%s and %s share a stream" % (linear, angular))


class ReproducibilityTest(unittest.TestCase):
    """The same configuration is the same waveform, every time."""

    def test_same_config_same_waveform(self):
        times = np.linspace(0.0, 3.0, 977)
        first = build()(times)
        second = build()(times)
        for name in ("position", "velocity", "acceleration", "jerk"):
            np.testing.assert_array_equal(getattr(first, name), getattr(second, name))

    def test_seed_changes_the_phases_only(self):
        one, other = build(seed=1), build(seed=2)
        self.assertFalse(np.allclose(one.waveforms["y"].phases, other.waveforms["y"].phases))
        # Same tones, same amplitudes-per-weight shape: only the phases moved.
        np.testing.assert_array_equal(one.waveforms["y"].frequencies,
                                      other.waveforms["y"].frequencies)
        np.testing.assert_allclose(one.waveforms["y"].weights, other.waveforms["y"].weights)

    def test_phases_are_in_range(self):
        phases = build(seed=99)
        drawn = phases.waveforms["y"].phases
        self.assertTrue(np.all(drawn >= -math.pi) and np.all(drawn <= math.pi))

    def test_per_axis_seed_overrides_the_derivation(self):
        shared = build(axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 2.5, 4.0], seed=777)))
        # A different global seed cannot move an axis that names its own.
        other = build(seed=54321,
                      axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 2.5, 4.0], seed=777)))
        np.testing.assert_array_equal(shared.waveforms["y"].phases,
                                      other.waveforms["y"].phases)

    def test_fixed_phase_is_used_verbatim(self):
        fixed = [0.0, 0.5, -1.25]
        wave = build(axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 2.5, 4.0],
                                      phase=fixed)))
        np.testing.assert_allclose(wave.waveforms["y"].phases, fixed)

    def test_scalar_phase_applies_to_every_tone(self):
        wave = build(axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 2.5, 4.0], phase=0.25)))
        np.testing.assert_allclose(wave.waveforms["y"].phases, [0.25]*3)


class AxisIndependenceTest(unittest.TestCase):
    """Changing one axis must not move another axis' waveform."""

    THREE = dict(
        x=dict(amplitude=0.010, frequencies=[1.0, 3.0]),
        y=dict(amplitude=0.020, frequencies=[1.0, 2.5, 4.0]),
        z=dict(amplitude=0.005, frequencies=[2.0, 5.0, 7.0, 8.0]),
    )

    def waveform(self, axes):
        return build(axes=axes)

    def test_changing_x_leaves_y_and_z_alone(self):
        reference = self.waveform(self.THREE)
        changed = dict(self.THREE)
        changed["x"] = dict(amplitude=0.030, frequencies=[0.5, 1.5, 2.5, 6.0])
        moved = self.waveform(changed)
        for axis in ("y", "z"):
            np.testing.assert_array_equal(reference.waveforms[axis].phases,
                                          moved.waveforms[axis].phases)
            np.testing.assert_array_equal(reference.waveforms[axis].amplitudes,
                                          moved.waveforms[axis].amplitudes)
        self.assertFalse(np.array_equal(reference.waveforms["x"].phases,
                                        moved.waveforms["x"].phases))

    def test_disabling_an_axis_leaves_the_others_alone(self):
        reference = self.waveform(self.THREE)
        without = dict(self.THREE)
        without["y"] = dict(self.THREE["y"], enabled=False)
        reduced = self.waveform(without)
        self.assertEqual(reduced.axes, ("x", "z"))
        for axis in ("x", "z"):
            np.testing.assert_array_equal(reference.waveforms[axis].phases,
                                          reduced.waveforms[axis].phases)

    def test_single_axis_matches_the_same_axis_in_a_triple(self):
        """A one-axis run and a three-axis run command that axis identically."""
        triple = self.waveform(self.THREE)
        alone = self.waveform({"z": self.THREE["z"]})
        np.testing.assert_array_equal(triple.waveforms["z"].phases,
                                      alone.waveforms["z"].phases)
        times = np.linspace(0.0, 3.0, 511)
        np.testing.assert_allclose(triple(times).position[:, 2],
                                   alone(times).position[:, 2])

    def test_disabled_axes_command_exactly_zero(self):
        wave = self.waveform({"y": self.THREE["y"]})
        sample = wave(np.linspace(0.0, 3.0, 101))
        for index, axis in enumerate(AXES):
            for name in ("position", "velocity", "acceleration", "jerk"):
                column = getattr(sample, name)[:, index]
                if axis == "y":
                    self.assertTrue(np.any(column != 0.0))
                else:
                    np.testing.assert_array_equal(column, np.zeros(len(column)))

    def test_every_axis_combination_builds(self):
        """x, y, z alone; each pair; and all three."""
        names = ("x", "y", "z")
        combinations = [(a,) for a in names] \
            + [("x", "y"), ("x", "z"), ("y", "z")] + [names]
        for combination in combinations:
            wave = self.waveform({axis: self.THREE[axis] for axis in combination})
            self.assertEqual(wave.axes, tuple(a for a in AXES if a in combination),
                             combination)
            sample = wave(np.linspace(0.0, wave.total, 201))
            for index, axis in enumerate(AXES):
                moving = np.any(sample.position[:, index] != 0.0)
                self.assertEqual(moving, axis in combination, (combination, axis))

    def test_two_axes_do_not_share_phases(self):
        wave = self.waveform({"x": dict(amplitude=0.02, frequencies=[1.0, 2.5, 4.0]),
                              "y": dict(amplitude=0.02, frequencies=[1.0, 2.5, 4.0])})
        self.assertFalse(np.allclose(wave.waveforms["x"].phases, wave.waveforms["y"].phases))


class DerivativeTest(unittest.TestCase):
    """The analytic p', p'' and p''' are the derivatives of the order above."""

    def numeric(self, wave, order, times, step=1e-6):
        """Central difference of the (order-1)-th analytic field."""
        field = ("position", "velocity", "acceleration")[order-1]
        ahead = getattr(wave(times + step), field)
        behind = getattr(wave(times - step), field)
        return (ahead - behind) / (2.0*step)

    def check(self, wave, times, tolerance):
        sample = wave(times)
        for order, name in ((1, "velocity"), (2, "acceleration"), (3, "jerk")):
            analytic = getattr(sample, name)
            np.testing.assert_allclose(analytic, self.numeric(wave, order, times),
                                       rtol=tolerance, atol=tolerance*max(
                                           1.0, float(np.max(np.abs(analytic)))),
                                       err_msg="%s, %s envelope" % (name, wave.envelope.shape))

    def interior_times(self, wave, count=97):
        """Times strictly inside each of the three segments.

        The knots themselves are excluded: a central difference straddling a
        knot is comparing two different polynomials, so it measures the step
        rather than the derivative. The steps are what BoundaryTest is for.
        """
        envelope = wave.envelope
        margin = 1e-3
        return np.concatenate([
            np.linspace(margin, envelope.ramp_up - margin, count),
            np.linspace(envelope.ramp_up + margin, envelope.steady_end - margin, count),
            np.linspace(envelope.steady_end + margin, envelope.total - margin, count),
        ])

    def test_each_envelope(self):
        for shape in multisine.ENVELOPES:
            wave = build(envelope=shape)
            self.check(wave, self.interior_times(wave), 1e-5)

    def test_three_axes_at_once(self):
        wave = build(axes=dict(
            x=dict(amplitude=0.010, frequencies=[1.0, 3.0]),
            y=dict(amplitude=0.020, frequencies=[1.0, 2.5, 4.0]),
            z=dict(amplitude=0.005, frequencies=[2.0, 5.0, 7.0, 8.0])))
        self.check(wave, self.interior_times(wave), 1e-5)

    def test_steady_part_is_the_bare_sum(self):
        """With e == 1 and e' == 0 the four fields are the sum's own."""
        wave = build()
        times = np.linspace(wave.envelope.ramp_up + 1e-6,
                            wave.envelope.steady_end - 1e-6, 401)
        s, s1, s2, s3 = wave.waveforms["y"](times)
        sample = wave(times)
        np.testing.assert_allclose(sample.position[:, 1], s)
        np.testing.assert_allclose(sample.velocity[:, 1], s1)
        np.testing.assert_allclose(sample.acceleration[:, 1], s2)
        np.testing.assert_allclose(sample.jerk[:, 1], s3)

    def test_single_tone_closed_form(self):
        """One tone, zero phase, no ramps: compare against sin by hand."""
        wave = build(ramp_up=0.0, ramp_down=0.0, duration=2.0, normalisation="none",
                     axes=dict(y=dict(frequencies=[2.0], weights=[0.03], phase=[0.0])))
        times = np.linspace(0.0, 2.0, 257)
        w = 2.0*math.pi*2.0
        sample = wave(times)
        np.testing.assert_allclose(sample.position[:, 1], 0.03*np.sin(w*times), atol=1e-12)
        np.testing.assert_allclose(sample.velocity[:, 1], 0.03*w*np.cos(w*times), atol=1e-12)
        np.testing.assert_allclose(sample.acceleration[:, 1], -0.03*w*w*np.sin(w*times),
                                   atol=1e-12)
        np.testing.assert_allclose(sample.jerk[:, 1], -0.03*w**3*np.cos(w*times), atol=1e-10)

    def test_scalar_and_array_agree(self):
        wave = build()
        for t in (0.0, 0.3, 1.0, 2.3, 2.9, 3.5):
            scalar = wave(t)
            array = wave(np.array([t]))
            for name in ("position", "velocity", "acceleration", "jerk"):
                np.testing.assert_allclose(getattr(scalar, name), getattr(array, name)[0])


class BoundaryTest(unittest.TestCase):
    """What is continuous at the start and the stop, and what is not."""

    FIELDS = ("position", "velocity", "acceleration", "jerk")

    def jumps(self, wave, t, step=1e-7):
        """|field(t+h) - field(t-h)| for each of the four, across a knot."""
        ahead, behind = wave(t + step), wave(t - step)
        return {name: float(np.max(np.abs(getattr(ahead, name) - getattr(behind, name))))
                for name in self.FIELDS}

    def assertContinuous(self, wave, t, name):
        """The field does not step at t.

        Measured by how the gap across the knot behaves as the gap narrows,
        not by an absolute threshold: either side of a knot is a different
        polynomial, so |f(t+h) - f(t-h)| is never exactly zero even for a
        continuous f - it is about 2h*|f'|, which for a jerk of a few hundred
        over a 0.5 s ramp is around 1e-4 at h = 1e-7, large enough to look
        like a step. What separates the two cases is the trend: a continuous
        field's gap shrinks with h, a step's does not. Shrinking by at least
        2.5x per 4x in h catches a step (ratio about 1) with room to spare.
        """
        coarse = self.jumps(wave, t, 4e-7)[name]
        fine = self.jumps(wave, t, 1e-7)[name]
        if coarse < 1e-12:
            return                      # identically zero on both sides
        self.assertLess(fine, coarse / 2.5,
                        "%s steps at t=%.3f: gap %.3g at h=4e-7 and %.3g at h=1e-7, "
                        "so it is not shrinking with h" % (name, t, coarse, fine))

    def assertSteps(self, wave, t, name, expected):
        """The field steps at t by `expected`, to within the sampling."""
        measured = self.jumps(wave, t)[name]
        self.assertGreater(expected, 1e-3, "pick a case where the step is measurable")
        self.assertAlmostEqual(measured, expected, delta=1e-3*expected + 1e-9,
                               msg="%s at t=%.3f" % (name, t))

    def knots(self, wave):
        return (0.0, wave.envelope.ramp_up, wave.envelope.steady_end, wave.total)

    def test_septic_is_continuous_through_jerk(self):
        wave = build(envelope="septic")
        for t in self.knots(wave):
            for name in self.FIELDS:
                self.assertContinuous(wave, t, name)

    def test_quintic_steps_in_jerk_only(self):
        """The window bench.py uses: acceleration continuous, jerk not."""
        wave = build(envelope="quintic")
        for t in self.knots(wave):
            for name in ("position", "velocity", "acceleration"):
                self.assertContinuous(wave, t, name)
        s0 = wave.waveforms["y"](0.0)[0]
        self.assertSteps(wave, 0.0, "jerk", abs(60.0 * s0 / wave.envelope.ramp_up**3))

    def test_raised_cosine_steps_in_acceleration(self):
        """The window gantry_disturbance.py's single-tone path applies."""
        wave = build(envelope="raised_cosine")
        for t in self.knots(wave):
            for name in ("position", "velocity"):
                self.assertContinuous(wave, t, name)
        s0 = wave.waveforms["y"](0.0)[0]
        self.assertSteps(wave, 0.0, "acceleration",
                         abs(0.5 * math.pi**2 * s0 / wave.envelope.ramp_up**2))

    def test_the_continuity_check_catches_a_real_step(self):
        """assertContinuous has to fail on the steps the other two assert."""
        with self.assertRaises(AssertionError):
            self.assertContinuous(build(envelope="quintic"), 0.0, "jerk")
        with self.assertRaises(AssertionError):
            self.assertContinuous(build(envelope="raised_cosine"), 0.0, "acceleration")

    def test_everything_is_zero_at_and_outside_the_ends(self):
        wave = build(envelope="septic")
        for t in (-5.0, -1e-9, 0.0, wave.total, wave.total + 1e-9, wave.total + 5.0):
            sample = wave(t)
            for name in ("position", "velocity", "acceleration", "jerk"):
                np.testing.assert_allclose(getattr(sample, name), np.zeros(3), atol=1e-12,
                                           err_msg="%s at t=%.3g" % (name, t))

    def test_finished(self):
        wave = build()
        self.assertFalse(wave.finished(wave.total))
        self.assertTrue(wave.finished(wave.total + 1e-6))

    def test_envelope_knots(self):
        wave = build()
        self.assertAlmostEqual(wave.envelope.ramp_up, 0.5)
        self.assertAlmostEqual(wave.envelope.steady_end, 2.5)
        self.assertAlmostEqual(wave.total, 3.0)
        self.assertAlmostEqual(wave.duration, 2.0)

    def test_zero_ramp_holds_the_bare_sum(self):
        wave = build(ramp_up=0.0, ramp_down=0.0)
        times = np.linspace(0.0, wave.total, 201)
        s = wave.waveforms["y"](times)[0]
        np.testing.assert_allclose(wave(times).position[:, 1], s)


class NormalisationTest(unittest.TestCase):

    def test_peak_hits_the_requested_amplitude(self):
        for amplitude in (0.005, 0.020, 0.030):
            wave = build(normalisation="peak", normalisation_samples=20000,
                         axes=dict(y=dict(amplitude=amplitude)))
            steady = np.linspace(wave.envelope.ramp_up, wave.envelope.steady_end, 40001)
            peak = float(np.max(np.abs(wave(steady).position[:, 1])))
            self.assertAlmostEqual(peak, amplitude, delta=1e-4*amplitude)

    def test_rms_hits_the_requested_amplitude(self):
        wave = build(normalisation="rms", duration=8.0,
                     axes=dict(y=dict(amplitude=0.010)))
        self.assertAlmostEqual(wave.waveforms["y"].rms(), 0.010, places=12)

    def test_none_takes_weights_as_metres(self):
        wave = build(normalisation="none",
                     axes=dict(y=dict(frequencies=[1.0, 2.0], weights=[0.01, 0.002])))
        np.testing.assert_allclose(wave.waveforms["y"].amplitudes, [0.01, 0.002])

    def test_none_rejects_an_amplitude(self):
        with self.assertRaises(multisine.ConfigError):
            build(normalisation="none",
                  axes=dict(y=dict(amplitude=0.02, frequencies=[1.0], weights=[0.01])))

    def test_normalisation_scales_uniformly(self):
        """Doubling the amplitude doubles the waveform and nothing else."""
        one = build(axes=dict(y=dict(amplitude=0.010)))
        two = build(axes=dict(y=dict(amplitude=0.020)))
        np.testing.assert_allclose(two.waveforms["y"].amplitudes,
                                   2.0*one.waveforms["y"].amplitudes)
        np.testing.assert_array_equal(one.waveforms["y"].phases, two.waveforms["y"].phases)
        times = np.linspace(0.0, 3.0, 301)
        np.testing.assert_allclose(two(times).jerk[:, 1], 2.0*one(times).jerk[:, 1])

    def test_default_weights_are_the_four_hertz_rolloff(self):
        frequencies = np.array([0.5, 4.0, 8.0])
        wave = build(normalisation="none",
                     axes=dict(y=dict(frequencies=list(frequencies), weights=None)))
        np.testing.assert_allclose(wave.waveforms["y"].amplitudes,
                                   1.0/(1.0 + (frequencies/4.0)**2))

    def test_rolloff_is_configurable(self):
        frequencies = np.array([1.0, 2.0])
        wave = build(normalisation="none",
                     axes=dict(y=dict(frequencies=list(frequencies), rolloff_hz=2.0)))
        np.testing.assert_allclose(wave.waveforms["y"].amplitudes,
                                   1.0/(1.0 + (frequencies/2.0)**2))


class LimitTest(unittest.TestCase):

    def peaks(self, wave):
        _, report = wave.check_limits(
            limits=dict(displacement=None, velocity=None, acceleration=None, jerk=None),
            on_exceed="warn", samples=40001)
        return report.peaks[wave.axes[0]]

    def test_error_refuses_to_build(self):
        with self.assertRaises(multisine.LimitError) as caught:
            multisine.Multisine.from_config(config(
                limits=dict(displacement=0.001), on_exceed="error"))
        self.assertIn("displacement", str(caught.exception))

    def test_error_is_the_default_on_exceed(self):
        with self.assertRaises(multisine.LimitError):
            multisine.Multisine.from_config(config(limits=dict(displacement=0.001)))

    def test_limit_grid_cannot_hide_an_eight_hertz_peak(self):
        settings = dict(duration=125, ramp_up=1, ramp_down=1, normalisation='none',
                        limit_samples=1017, axes=dict(x=dict(frequencies=[8.0],
                                                             weights=[0.020], phase=[0.0])),
                        limits=dict(displacement=0.010, velocity=None,
                                    acceleration=None, jerk=None))
        with self.assertRaisesRegex(multisine.LimitError, 'displacement'):
            multisine.Multisine.from_config(settings)
        wave, report = multisine.Multisine.from_config(settings, on_exceed='scale')
        self.assertLessEqual(report.scale['x'], 0.5)
        self.assertLessEqual(abs(wave(1.03125).position[0]), 0.010)

    def test_warn_runs_as_configured_and_reports(self):
        wave, report = multisine.Multisine.from_config(config(
            limits=dict(displacement=0.001), on_exceed="warn"))
        self.assertEqual(report.scale["y"], 1.0)
        self.assertTrue(any(name == "displacement" for _, name, _, _ in report.breaches))
        self.assertAlmostEqual(report.peaks["y"]["displacement"], 0.020, delta=1e-4)

    def test_scale_brings_every_quantity_inside(self):
        limits = dict(displacement=0.005, velocity=None, acceleration=None, jerk=None)
        wave, report = multisine.Multisine.from_config(config(
            limits=limits, on_exceed="scale"))
        self.assertEqual(report.breaches, [])
        self.assertAlmostEqual(report.scale["y"], 0.25, delta=1e-3)
        self.assertLessEqual(report.peaks["y"]["displacement"], 0.005 * (1.0 + 1e-6))

    def test_scale_uses_the_worst_of_the_four(self):
        """A tight jerk limit shrinks the axis, not just its jerk."""
        unlimited = self.peaks(build())
        limits = dict(displacement=None, velocity=None, acceleration=None,
                      jerk=unlimited["jerk"]/4.0)
        wave, report = multisine.Multisine.from_config(config(
            limits=limits, on_exceed="scale"))
        self.assertAlmostEqual(report.scale["y"], 0.25, delta=5e-3)
        self.assertAlmostEqual(report.peaks["y"]["displacement"], unlimited["displacement"]/4.0,
                               delta=1e-3*unlimited["displacement"])

    def test_scale_touches_only_the_offending_axis(self):
        axes = dict(x=dict(amplitude=0.002, frequencies=[1.0, 3.0]),
                    y=dict(amplitude=0.020, frequencies=[1.0, 2.5, 4.0]))
        wave, report = multisine.Multisine.from_config(config(
            axes=axes, limits=dict(displacement=0.005), on_exceed="scale"))
        self.assertEqual(report.scale["x"], 1.0)
        self.assertLess(report.scale["y"], 1.0)

    def test_null_switches_a_limit_off(self):
        wave, report = multisine.Multisine.from_config(config(
            limits=dict(displacement=None), on_exceed="error"))
        self.assertIsNone(report.limits["displacement"])
        self.assertEqual(report.breaches, [])

    def test_unset_limits_fall_back_to_the_defaults(self):
        wave, report = multisine.Multisine.from_config(config(limits={}))
        self.assertEqual(report.limits, multisine.DEFAULT_LIMITS)

    def test_peaks_cover_the_ramps(self):
        """A raised-cosine start can beat the steady part, and must be seen."""
        wave = build(envelope="raised_cosine", ramp_up=0.02, ramp_down=0.5)
        _, report = wave.check_limits(
            limits=dict(displacement=None, velocity=None, acceleration=None, jerk=None),
            on_exceed="warn", samples=40001)
        steady = np.linspace(wave.envelope.ramp_up, wave.envelope.steady_end, 40001)
        steady_peak = float(np.max(np.abs(wave(steady).acceleration[:, 1])))
        self.assertGreater(report.peaks["y"]["acceleration"], steady_peak)

    def test_norm_peaks_are_reported(self):
        axes = dict(x=dict(amplitude=0.02, frequencies=[1.0, 3.0]),
                    y=dict(amplitude=0.02, frequencies=[1.0, 2.5, 4.0]))
        _, report = multisine.Multisine.from_config(config(axes=axes))
        for name in multisine.LIMIT_NAMES:
            per_axis = max(report.peaks[axis][name] for axis in ("x", "y"))
            self.assertGreaterEqual(report.norm_peaks[name], per_axis - 1e-12)


class LimitDefaultsTest(unittest.TestCase):
    """DEFAULT_LIMITS has to admit the validated specification, any seed.

    The validated specification is docs/experiments/inertia_mapping_200hz's
    largest: 30 mm peak, 13 tones from 0.5 to 8 Hz, 4 s steady with 1 s ramps.
    The survey quoted in multisine.DEFAULT_LIMITS is this test with a wider
    range; 40 seeds is enough to fail if a default is cut below the family.
    """

    def test_thirty_millimetre_multisine_fits_the_defaults(self):
        worst = {name: 0.0 for name in multisine.LIMIT_NAMES}
        for seed in range(40):
            wave, report = multisine.Multisine.from_config(dict(
                duration=4.0, ramp_up=1.0, ramp_down=1.0, seed=seed,
                limit_samples=8001, on_exceed="error",
                axes=dict(y=dict(amplitude=0.030))))
            for name, peak in report.peaks["y"].items():
                worst[name] = max(worst[name], peak)
        for name, peak in worst.items():
            self.assertLessEqual(peak, multisine.DEFAULT_LIMITS[name],
                                 "%s: the validated 30 mm family reaches %.4g, "
                                 "over the default %.4g" % (name, peak,
                                                            multisine.DEFAULT_LIMITS[name]))


class LegacyWaveformTest(unittest.TestCase):
    """Reproduce the waveform the archived experiments were run with.

    pid_tuning.wave() plus bench.window() is the disturbance every result in
    docs/experiments/inertia_mapping_200hz and docs/inertial_feedforward_report
    .html was measured against. Reimplemented here from those two functions, so
    that a change to this generator that silently changed that waveform fails
    rather than quietly invalidating the comparison.
    """

    FREQUENCIES = np.array([0.5, 1, 1.5, 2, 2.5, 3, 3.5, 4, 4.5, 5, 6, 7, 8], dtype=float)

    @staticmethod
    def legacy_wave(seed, peak, duration):
        """pid_tuning.wave(np.random.default_rng(seed), FREQUENCIES, duration, peak)."""
        frequencies = LegacyWaveformTest.FREQUENCIES
        omega = 2*np.pi*frequencies
        phase = np.random.default_rng(seed).uniform(-np.pi, np.pi, len(omega))
        weights = 1/(1+(frequencies/4)**2)
        grid = np.linspace(0, duration, 8000)
        maximum = np.max(np.abs(np.sin(grid[:, None]*omega+phase) @ weights))
        return omega, phase, peak*weights/maximum

    @staticmethod
    def legacy_sample(omega, phase, amplitude, ramp, steady_end, t):
        """bench.window() and the x/v/a it is applied to, at one time."""
        if ramp <= t <= steady_end:
            env, d_env, dd_env = 1.0, 0.0, 0.0
        else:
            u = min(t, steady_end + ramp - t) / ramp
            direction = 1 if t < ramp else -1
            env = u**3 * (10 - 15*u + 6*u*u)
            d_env = direction * 30*u*u*(1-u)**2 / ramp
            dd_env = 60*u*(1-u)*(1-2*u) / ramp**2
        angles = omega*t + phase
        x = amplitude * np.sin(angles)
        v = amplitude*omega * np.cos(angles)
        a = -(omega**2)*x
        return (env*x.sum(),
                env*v.sum() + d_env*x.sum(),
                env*a.sum() + 2*d_env*v.sum() + dd_env*x.sum())

    def test_matches_for_both_validated_peaks(self):
        for seed, (peak, duration) in ((412195, (.020, 8.0)), (1021949, (.030, 4.0))):
            omega, phase, amplitude = self.legacy_wave(seed, peak, duration)
            wave, _ = multisine.Multisine.from_config(dict(
                duration=duration, ramp_up=1.0, ramp_down=1.0, envelope="quintic",
                normalisation="none", limit_samples=4001,
                limits=dict(displacement=None, velocity=None, acceleration=None, jerk=None),
                axes=dict(y=dict(frequencies=list(self.FREQUENCIES),
                                 weights=list(amplitude), phase=list(phase)))))
            self.assertAlmostEqual(wave.total, duration + 2.0)
            times = np.linspace(0.0, wave.total, 1201)
            sample = wave(times)
            expected = np.array([self.legacy_sample(omega, phase, amplitude, 1.0,
                                                    1.0 + duration, t) for t in times])
            np.testing.assert_allclose(sample.position[:, 1], expected[:, 0], atol=1e-12)
            np.testing.assert_allclose(sample.velocity[:, 1], expected[:, 1], atol=1e-11)
            np.testing.assert_allclose(sample.acceleration[:, 1], expected[:, 2], atol=1e-9)

    def test_peak_normalisation_reproduces_the_legacy_amplitudes(self):
        """`normalisation: peak` is pid_tuning.wave()'s own normalisation."""
        for seed, (peak, duration) in ((412195, (.020, 8.0)), (1021949, (.030, 4.0))):
            _, phase, amplitude = self.legacy_wave(seed, peak, duration)
            wave, _ = multisine.Multisine.from_config(dict(
                duration=duration, ramp_up=1.0, ramp_down=1.0, envelope="quintic",
                normalisation="peak", normalisation_samples=8000, limit_samples=4001,
                limits=dict(displacement=None, velocity=None, acceleration=None, jerk=None),
                axes=dict(y=dict(amplitude=peak, frequencies=list(self.FREQUENCIES),
                                 phase=list(phase)))))
            np.testing.assert_allclose(wave.waveforms["y"].amplitudes, amplitude, rtol=1e-12)


class ConfigErrorTest(unittest.TestCase):

    def assertRejected(self, fragment, **overrides):
        with self.assertRaises(multisine.ConfigError) as caught:
            multisine.Multisine.from_config(config(**overrides))
        self.assertIn(fragment, str(caught.exception))

    def test_unknown_top_level_key(self):
        self.assertRejected("unknown setting", amplitutde=0.02)

    def test_unknown_axis_key(self):
        self.assertRejected("unknown setting", axes=dict(y=dict(amplitude=0.02, freq=[1.0])))

    def test_unknown_axis(self):
        self.assertRejected("r_joint is rotational", axes=dict(r=dict(amplitude=0.02)))

    def test_unknown_limit(self):
        self.assertRejected("unknown limit", limits=dict(snap=1.0))

    def test_no_axis_enabled(self):
        self.assertRejected("no axis is enabled", axes={})
        self.assertRejected("no axis is enabled",
                            axes=dict(y=dict(amplitude=0.02, enabled=False)))

    def test_negative_and_zero_values(self):
        self.assertRejected("must be positive", duration=0.0)
        self.assertRejected("must be positive", rate=-1.0)
        self.assertRejected("must be positive", axes=dict(y=dict(amplitude=-0.02)))
        self.assertRejected("must be positive",
                            axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 0.0])))

    def test_zero_ramp_is_allowed(self):
        multisine.Multisine.from_config(config(ramp_up=0.0, ramp_down=0.0))

    def test_non_finite(self):
        self.assertRejected("finite", duration=float("nan"))
        self.assertRejected("finite", axes=dict(y=dict(amplitude=float("inf"))))

    def test_repeated_frequency(self):
        self.assertRejected("distinct", axes=dict(y=dict(amplitude=0.02,
                                                         frequencies=[1.0, 2.0, 1.0])))

    def test_frequency_at_or_above_nyquist(self):
        self.assertRejected("Nyquist", rate=10.0,
                            axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 5.0])))
        self.assertRejected("Nyquist", rate=10.0,
                            axes=dict(y=dict(amplitude=0.02, frequencies=[6.0])))
        multisine.Multisine.from_config(config(
            rate=10.0, axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 4.9]))))

    def test_wrong_number_of_weights_or_phases(self):
        self.assertRejected("one entry per frequency",
                            axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 2.0],
                                             weights=[1.0])))
        self.assertRejected("one entry per frequency",
                            axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 2.0],
                                             phase=[0.0, 1.0, 2.0])))

    def test_all_weights_zero(self):
        self.assertRejected("every weight is zero",
                            axes=dict(y=dict(amplitude=0.02, frequencies=[1.0, 2.0],
                                             weights=[0.0, 0.0])))

    def test_enabled_axis_needs_an_amplitude(self):
        self.assertRejected("needs an amplitude",
                            axes=dict(y=dict(frequencies=[1.0], enabled=True)))

    def test_bad_enumerations(self):
        self.assertRejected("envelope must be one of", envelope="cosine")
        self.assertRejected("normalisation must be one of", normalisation="max")
        self.assertRejected("on_exceed must be one of", on_exceed="shrug")

    def test_bad_seed(self):
        self.assertRejected("seed must be", seed=-1)
        self.assertRejected("seed must be", seed=1.5)

    def test_not_a_mapping(self):
        with self.assertRaises(multisine.ConfigError):
            multisine.Multisine.from_config([1, 2, 3])

    def test_single_frequency_scalar_is_accepted(self):
        wave = build(axes=dict(y=dict(amplitude=0.02, frequencies=2.0)))
        np.testing.assert_allclose(wave.waveforms["y"].frequencies, [2.0])

    def test_defaults_are_the_validated_band(self):
        wave = build(duration=8.0, axes=dict(y=dict(amplitude=0.020)))
        np.testing.assert_allclose(wave.waveforms["y"].frequencies,
                                   multisine.DEFAULT_FREQUENCIES)


class ShippedConfigTest(unittest.TestCase):
    """The configuration files in config/ have to load and stay inside limits."""

    def configs(self):
        return sorted((PACKAGE/"config").glob("gantry_multisine*.yaml"))

    def test_there_are_some(self):
        self.assertTrue(self.configs(), "no gantry_multisine*.yaml in config/")

    def test_each_loads_within_its_limits(self):
        for path in self.configs():
            for wave in multisine.run_waveforms(multisine.read_config(path)):
                if wave is None:
                    continue
                self.assertTrue(wave.axes, path.name)
                self.assertEqual(wave.report.breaches, [], path.name)
                self.assertTrue(all(factor == 1.0 for factor in wave.report.scale.values()), path.name)

    def test_each_is_reproducible(self):
        for path in self.configs():
            raw = multisine.read_config(path)
            for first, second in zip(multisine.run_waveforms(raw), multisine.run_waveforms(raw)):
                if first is not None:
                    times = np.linspace(0.0, first.total, 401)
                    np.testing.assert_array_equal(first(times).position, second(times).position,
                                                  err_msg=path.name)

    def test_the_xyz_config_drives_all_three(self):
        wave, _ = multisine.load(str(PACKAGE/"config"/"gantry_multisine_xyz.yaml"))
        self.assertEqual(wave.axes, ("x", "y", "z"))

    def test_rotation_only_and_mixed_share_same_rotational_samples(self):
        path = PACKAGE/'config'/'gantry_multisine_6dof.yaml'
        raw = multisine.read_config(path)
        linear, angular = multisine.run_waveforms(raw)
        self.assertEqual(angular.axes, ('roll', 'pitch', 'yaw'))
        self.assertEqual(linear.total, angular.total)
        del raw['axes']
        none, pure = multisine.run_waveforms(raw)
        self.assertIsNone(none)
        np.testing.assert_array_equal(angular(2.5).acceleration, pure(2.5).acceleration)


if __name__ == "__main__":
    unittest.main()
