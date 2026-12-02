"""Checks for the rigid-body model and the explicit feedforward built on it.

Three kinds, in order of how much they are worth:

1. **Against a hand calculation.** A two-degree-of-freedom fixture - one
   prismatic axis carrying one revolute link with a known point mass - has a
   mass matrix, a gravity term and a centripetal term that can be written down,
   so the Jacobian assembly, the Christoffel differentiation and the signs are
   checked against arithmetic rather than against themselves.

2. **Against an independent computation of the shipped description.** The joint
   PID gains in sim_bringup/config/gazebo_joint_pid_gains.yaml were sized from
   gravity torques and inertias measured with KDL on this URDF, and its comment
   records them. Reproducing those numbers from the URDF here says the parser,
   the frames and the payload all agree with a different library's answer on
   the same model.

3. **Against the online path.** The offline tables and the Gazebo group have to
   be the same filter, so stepping it sample by sample is checked against
   simulating a whole run.
"""

import tempfile
import unittest
from pathlib import Path

import numpy as np

import dynamics
import models
from dynamics_feedforward import DynamicsResponse, trapezoidal_filter

REPOSITORY = Path(__file__).resolve().parents[3]
ARM_URDF = REPOSITORY / "sim_planning/sim_moveit_config/config/gazebo_sim.urdf"
SRDF = REPOSITORY / "sim_planning/sim_moveit_config/config/sim.srdf"

# One prismatic axis along Y carrying a revolute link about Z, whose mass sits
# at RADIUS along the link's own X. The box inertia is written about the centre
# of mass, as the URDF convention has it.
MASS, CARRIAGE, RADIUS, SPIN = 3.0, 5.0, 0.25, 0.04
FIXTURE = """<?xml version="1.0"?>
<robot name="fixture">
  <link name="ground"/>
  <link name="carriage">
    <inertial><origin xyz="0 0 0"/><mass value="%(carriage)s"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/></inertial>
  </link>
  <link name="arm">
    <inertial><origin xyz="%(radius)s 0 0"/><mass value="%(mass)s"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="%(spin)s"/></inertial>
  </link>
  <joint name="y_axis" type="prismatic">
    <origin xyz="0 0 0.5"/><parent link="ground"/><child link="carriage"/>
    <axis xyz="0 1 0"/><limit effort="1500" velocity="10" lower="-1" upper="1"/>
  </joint>
  <joint name="hinge" type="revolute">
    <origin xyz="0 0 0.1"/><parent link="carriage"/><child link="arm"/>
    <axis xyz="0 0 1"/><limit effort="40" velocity="10" lower="-3" upper="3"/>
  </joint>
</robot>
""" % dict(carriage=CARRIAGE, mass=MASS, radius=RADIUS, spin=SPIN)


class FixtureTests(unittest.TestCase):
    """The two-body fixture, against arithmetic."""

    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        path = Path(cls.directory.name) / "fixture.urdf"
        path.write_text(FIXTURE, encoding="utf-8")
        cls.model = dynamics.Model.from_urdf(path, gravity=9.8)

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def test_translation_inertia_is_the_carried_mass(self):
        """A pure translation feels the whole mass above it, whatever the pose."""
        for angle in (-1.3, 0.0, 0.4, 2.0):
            matrix = self.model.inertia(self.model.configuration(dict(hinge=angle)))
            self.assertAlmostEqual(matrix[0, 0], CARRIAGE + MASS, places=10)
        self.assertAlmostEqual(self.model.carried_mass("y_axis"), CARRIAGE + MASS, places=10)

    def test_hinge_inertia_and_coupling(self):
        for angle in (-1.3, 0.0, 0.4, 2.0):
            matrix = self.model.inertia(self.model.configuration(dict(hinge=angle)))
            self.assertAlmostEqual(matrix[1, 1], SPIN + MASS * RADIUS ** 2, places=10)
            # d/dtheta of the mass' position, projected on the translation axis.
            self.assertAlmostEqual(matrix[0, 1], MASS * RADIUS * np.cos(angle), places=10)

    def test_gravity_holds_the_weight_and_the_hinge(self):
        q = self.model.configuration(dict(hinge=0.7))
        gravity = self.model.gravity_torque(q)
        # The translation is horizontal: gravity asks nothing of it.
        self.assertAlmostEqual(gravity[0], 0.0, places=10)
        # The hinge turns about the vertical: neither does it.
        self.assertAlmostEqual(gravity[1], 0.0, places=10)

    def test_vertical_axis_carries_the_weight(self):
        """The same fixture stood on its side: the axis holds the whole weight."""
        text = FIXTURE.replace('<axis xyz="0 1 0"/>', '<axis xyz="0 0 1"/>')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "vertical.urdf"
            path.write_text(text, encoding="utf-8")
            model = dynamics.Model.from_urdf(path, gravity=9.8)
            gravity = model.gravity_torque(model.configuration())
        self.assertAlmostEqual(gravity[0], 9.8 * (CARRIAGE + MASS), places=9)

    def test_centripetal_term_against_the_hand_calculation(self):
        """Spinning the hinge pulls the carriage: tau_y = -m r sin(theta) w^2."""
        for angle, rate in ((0.6, 2.0), (-1.1, 3.5)):
            q = self.model.configuration(dict(hinge=angle))
            qd = np.array([0.0, rate])
            expected = -MASS * RADIUS * np.sin(angle) * rate ** 2
            velocity = self.model.velocity_torque(q, qd)
            self.assertAlmostEqual(velocity[0], expected, places=5)

    def test_inverse_dynamics_is_its_three_terms(self):
        q = self.model.configuration(dict(hinge=0.3))
        qd = np.array([0.2, 1.7])
        qdd = np.array([0.9, -0.4])
        total = self.model.inverse_dynamics(q, qd, qdd)
        pieces = (self.model.inertia(q) @ qdd + self.model.velocity_torque(q, qd)
                  + self.model.gravity_torque(q))
        np.testing.assert_allclose(total, pieces, atol=1e-12)


@unittest.skipUnless(ARM_URDF.exists(), "the expanded arm URDF is not in this checkout")
class ShippedDescriptionTests(unittest.TestCase):
    """Against the KDL numbers recorded in gazebo_joint_pid_gains.yaml.

    That comment lists, for this URDF including the 0.767 kg of coupler, gripper
    and camera past `ee_link`, the gravity torque each joint holds and the
    largest inertia diagonal over the poses the arm works in. The gravity column
    is the sharper check of the two: it depends on every mass and every frame
    but not on which poses were swept, while the inertia column is a maximum
    over a pose set this test does not know.
    """

    @classmethod
    def setUpClass(cls):
        cls.model = dynamics.Model.from_urdf(ARM_URDF, gravity=9.81)

    def pose(self, name):
        return self.model.configuration(dynamics.srdf_pose(SRDF, name))

    def test_payload_past_the_wrist(self):
        past_ee = (self.model.carried_mass("ee_fixed_joint")
                   - self.model.links["ee_link"].mass)
        self.assertAlmostEqual(past_ee, 0.767, places=3)

    def test_gravity_matches_the_recorded_kdl_values(self):
        held = self.model.gravity_torque(self.pose("home1"))
        lift = held[self.model.index["shoulder_lift_joint"]]
        # 58.5 Nm in the comment; the arm is horizontal at home1, which is where
        # the maximum it was sized from sits.
        self.assertLess(abs(abs(lift) - 58.5) / 58.5, 0.05)
        folded = self.model.gravity_torque(self.pose("init"))
        elbow = folded[self.model.index["elbow_joint"]]
        self.assertLess(abs(abs(elbow) - 18.8) / 18.8, 0.10)
        wrist = folded[self.model.index["wrist_3_joint"]]
        self.assertLess(abs(abs(wrist) - 0.38), 0.05)
        # A joint whose axis is vertical at this pose holds nothing.
        self.assertAlmostEqual(held[self.model.index["shoulder_pan_joint"]], 0.0, places=9)

    def test_largest_inertia_diagonals_are_the_recorded_order(self):
        poses = ("init", "1st_reco_start", "2nd_reco_start", "home1", "back", "finale")
        diagonals = {}
        for name in poses:
            matrix = self.model.inertia(self.pose(name))
            for joint in ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint"):
                slot = self.model.index[joint]
                diagonals[joint] = max(diagonals.get(joint, 0.0), matrix[slot, slot])
        self.assertLess(abs(diagonals["shoulder_pan_joint"] - 3.98) / 3.98, 0.05)
        self.assertLess(abs(diagonals["shoulder_lift_joint"] - 3.73) / 3.73, 0.05)
        self.assertLess(abs(diagonals["elbow_joint"] - 0.81) / 0.81, 0.25)

    def test_inertia_is_positive_definite_everywhere_tested(self):
        for name in ("init", "1st_reco_start", "home1", "back"):
            matrix = self.model.inertia(self.pose(name))
            self.assertTrue(np.all(np.linalg.eigvalsh(matrix) > 0.0))
            np.testing.assert_allclose(matrix, matrix.T, atol=1e-12)


class FilterTests(unittest.TestCase):
    """The vectorised integrator against the one the shipped node runs."""

    def test_matches_the_shipped_recursion(self):
        rng = np.random.RandomState(0)
        command = np.concatenate(([0.0], rng.normal(size=2999)))
        step = 1.0 / 200.0
        for frequency, damping in ((21.0, 0.0), (20.61, 0.25), (35.0, 0.7)):
            omega = 2.0 * np.pi * frequency
            for delay in (0.0, 0.8):
                expected = models.simulate(command, omega, damping, step, 1.0, delay)
                np.testing.assert_allclose(
                    trapezoidal_filter(command, omega, damping, step, delay),
                    expected, atol=1e-9,
                    err_msg="%.2f Hz, damping %.2f, delay %.1f" % (frequency, damping, delay))

    def test_a_command_that_starts_at_rest_is_the_exact_case(self):
        """The one documented difference: the first sample of a moving start."""
        step = 1.0 / 200.0
        omega = 2.0 * np.pi * 21.0
        command = np.ones(50)
        fast = trapezoidal_filter(command, omega, 0.0, step)
        slow = models.simulate(command, omega, 0.0, step)
        self.assertGreater(abs(fast[0] - slow[0]), 0.0)
        self.assertAlmostEqual(slow[0], 0.0, places=12)


class FeedforwardTests(unittest.TestCase):
    """The explicit feedforward itself."""

    def model(self, **changes):
        settings = dict(moving_mass=42.86, resonance_hz=21.0, damping=0.0,
                        delay=0.0, force_limit=2000.0, load_mass_bounds=[4.0, 21.86],
                        output_low_pass_hz=None)
        settings.update(changes)
        return DynamicsResponse(**settings)

    def test_streaming_matches_the_whole_run(self):
        """With and without the output stage: the Gazebo group and the tables agree."""
        rate = 200.0
        time = np.arange(400) / rate
        command = 4.0 * np.sin(2 * np.pi * 3.0 * time)
        for stage in (None, 35.0):
            model = self.model(output_low_pass_hz=stage, output_gain=0.99)
            offline = model.simulate(command, 1.0 / rate)
            model.reset()
            online = np.array([model(value, 1.0 / rate) for value in command])
            np.testing.assert_allclose(online, offline, atol=1e-12)

    def test_output_stage_is_the_measured_path_s_low_pass(self):
        """Its corner and its arithmetic are the ones the measured input uses."""
        from train_acceleration import low_pass

        rate = 200.0
        trace = np.sin(2 * np.pi * 7.0 * np.arange(500) / rate)
        model = self.model(output_low_pass_hz=35.0)
        np.testing.assert_allclose(model.smooth(trace), low_pass(trace), atol=1e-12)

    def test_resonant_gain_follows_the_undamped_formula(self):
        """An undamped resonance at 21 Hz raises a 5 Hz tone by 1/(1 - r^2).

        Measured with a least-squares fit at the drive frequency, not as a peak:
        with no damping the start-up transient at the resonance never decays, so
        the two components have to be separated rather than bounded. The same
        separation is what `train.phasor` does to the measurements.
        """
        rate, frequency = 200.0, 5.0
        time = np.arange(3000) / rate
        command = np.sin(2 * np.pi * frequency * time)
        model = self.model()
        response = model.simulate(command, 1.0 / rate)
        omega = 2.0 * np.pi * frequency
        window = slice(1000, None)
        design = np.column_stack((np.ones(len(time[window])), time[window],
                                  np.cos(omega * time[window]),
                                  np.sin(omega * time[window])))
        fitted = np.linalg.lstsq(design, response[window], rcond=None)[0]
        ratio = abs(complex(fitted[2], -fitted[3]))
        expected = 1.0 / (1.0 - (frequency / model.resonance_hz) ** 2)
        # The trapezoidal integrator pre-warps the resonance by a few per cent,
        # which is the discretisation the shipped node has as well.
        self.assertLess(abs(ratio - expected) / expected, 0.02)

    def test_force_and_saturation_come_from_the_urdf(self):
        model = self.model()
        self.assertAlmostEqual(model.required_force(2.0), 85.72, places=6)
        self.assertAlmostEqual(model.acceleration_limit(), 2000.0 / 42.86, places=9)
        # A command past the limit is clipped, and the model says so.
        model.reset()
        for _ in range(5):
            model(500.0, 1 / 200.0)
        self.assertEqual(model.saturated, 5)
        # Inside the limit nothing is clipped.
        model.reset()
        for _ in range(5):
            model(4.0, 1 / 200.0)
        self.assertEqual(model.saturated, 0)

    def test_stiffness_bounds_follow_the_load_mass_bounds(self):
        model = self.model()
        low, high = model.stiffness_bounds
        self.assertAlmostEqual(low, 4.0 * model.omega ** 2, places=6)
        self.assertAlmostEqual(high, 21.86 * model.omega ** 2, places=6)
        self.assertLess(low, high)

    def test_unreasonable_parameters_are_refused(self):
        with self.assertRaises(AssertionError):
            self.model(resonance_hz=120.0)
        with self.assertRaises(AssertionError):
            self.model(delay=6.0)
        with self.assertRaises(AssertionError):
            self.model(moving_mass=0.0)

    def test_round_trip_through_json(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "model_dynamics.json"
            self.model(delay=0.8, output_low_pass_hz=35.0).write(path)
            restored = DynamicsResponse.load(path)
        self.assertAlmostEqual(restored.delay, 0.8)
        self.assertAlmostEqual(restored.resonance_hz, 21.0)
        self.assertAlmostEqual(restored.moving_mass, 42.86)
        self.assertEqual(restored.damping, 0.0)
        self.assertEqual(restored.output_low_pass_hz, 35.0)

    def test_calibration_folds_a_lag_into_the_input_shift(self):
        """One gain and one lag, and the lag is where the loop already applies one."""
        model = self.model(delay=0.4, output_low_pass_hz=35.0)
        tuned = model.calibrated(gain=0.98, delay_seconds=0.00325)
        self.assertAlmostEqual(tuned.output_gain, 0.98)
        self.assertAlmostEqual(tuned.delay, 0.4 + 0.00325 * 200.0)
        self.assertAlmostEqual(tuned.resonance_hz, model.resonance_hz)
        # Inside the band the catalogue drives, the extra lag appears as phase.
        rate, frequency = 200.0, 5.0
        time = np.arange(4000) / rate
        command = np.sin(2 * np.pi * frequency * time)
        omega = 2.0 * np.pi * frequency
        window = slice(1500, None)

        def tone(trace):
            design = np.column_stack((np.ones(len(time[window])), time[window],
                                      np.cos(omega * time[window]),
                                      np.sin(omega * time[window])))
            fitted = np.linalg.lstsq(design, trace[window], rcond=None)[0]
            return complex(fitted[2], -fitted[3])

        before = tone(model.simulate(command, 1.0 / rate))
        after = tone(tuned.simulate(command, 1.0 / rate))
        # Not exact: a fractional shift is interpolated, and interpolating by
        # 0.4 of a sample costs slightly more amplitude than by 1.05 of one.
        self.assertLess(abs(abs(after) / abs(before) - 0.98), 0.005)
        lag = np.degrees(np.angle(before) - np.angle(after))
        self.assertAlmostEqual(lag, np.degrees(omega * 0.00325), places=1)

    def test_delay_is_left_to_the_caller(self):
        """The loop shifts the command; the filter must not shift it again."""
        rate = 200.0
        command = np.zeros(200)
        command[100:] = 1.0
        model = self.model(delay=1.0)
        shifted = model.simulate(command, 1.0 / rate)
        unshifted = model.simulate(command, 1.0 / rate, delay=0.0)
        # One sample of delay moves the step response by exactly one sample.
        np.testing.assert_allclose(shifted[101:150], unshifted[100:149], atol=1e-12)


if __name__ == "__main__":
    unittest.main()
