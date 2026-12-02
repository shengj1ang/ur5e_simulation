#!/usr/bin/env python3
"""The explicit feedforward: what the description says the base will do.

The deployed feedforward estimates the base's acceleration by passing the
commanded acceleration through a second-order velocity loop at 20.61 Hz with
damping 0.25, both of which were fitted to measurements. This module replaces
that with the same quantity derived from the model instead:

  * **The mass is the URDF's.** `dynamics.py` sums the links the Y axis carries
    and gives the moving mass, so the force a commanded acceleration demands is
    a computed number rather than a fitted gain.

  * **The force limit is the URDF's.** `y_joint` may be driven to 2000 N, which
    is what Gazebo's joint motor will apply; above `force_limit / mass` the axis
    cannot follow its command, and the estimate saturates there instead of
    carrying on linearly. For the excitation catalogue this never binds, and
    that is a prediction of the model, recorded rather than assumed.

  * **There is no damping to fit.** Every joint in the description carries
    `damping="0.0" friction="0.0"`, no joint has a `<dynamics>` tag that says
    otherwise, and nothing in the bringup adds a velocity loop of its own to
    these axes. So the model's damping ratio is zero, not a free parameter, and
    its Coulomb friction is zero - which is testable, because Coulomb friction
    makes the response amplitude dependent and the measurements say it is not.

  * **One parameter is not in the description.** The measured link rides on the
    carriage through a constraint the solver makes finitely stiff, so the
    measured velocity overshoots the commanded velocity by a resonant factor.
    What the data identifies is the resonance `wn = sqrt(k / m_load)`; the split
    between the constraint stiffness `k` and the share of the load mass that is
    still rigid at that frequency is *not* identifiable from a single axis'
    response, and `train_dynamics.py` reports the bounds the URDF puts on it
    rather than picking one. The transport delay from publishing a command to
    the motor acting on it is the second identified number, and it is bounded to
    one command interval.

The resulting transfer function from commanded to actual acceleration is

    H(s) = wn^2 / (s^2 + 2 zeta wn s + wn^2),    zeta = 0,

integrated with the same trapezoidal scheme the shipped node uses, so that the
only differences from the deployed estimate are the ones above and not a change
of discretisation. `DynamicsResponse` has the same call signature as
`closed_loop.BaseResponse`, so the online path is a substitution, and
`simulate` is the same arithmetic over a whole run for the offline tables.

One stage after the plant is not plant at all. The `truth` group publishes the
base's measured acceleration through a one-pole low pass at 35 Hz, and the
offline labels are derived through the same filter, so an estimate that is meant
to stand in for that measurement passes through it too. It is a declared output
stage with its corner frequency taken from the measured path rather than fitted,
and `output_gain` with `delay` are the only places a calibration against data
can enter after the plant is identified. Both stages are linear, so a lag on the
output and the same lag on the input are the same signal up to how a fractional
sample is interpolated: `delay` is the input shift the caller applies and carries
whatever output lag a calibration asks for, which keeps the online path to one
shift instead of a second timestamped buffer.
"""

import json
from pathlib import Path

import numpy as np
from scipy import signal

import models

# The corner of the low pass on the acceleration the controller reads, in hertz.
# Not a choice made here: it is what ../inertia_mapping_200hz/acceleration_sources.py
# applies to the measured base acceleration and what the offline labels are
# derived through, so an estimate of that signal is filtered the same way.
OUTPUT_LOW_PASS_HZ = 35.0

# What the identification is allowed to return. Both bounds exist to make a bad
# fit fail loudly rather than ship: a resonance outside this band would not be
# the one the archived identification and this collection both see, and a delay
# outside this one would be longer than the interval between two commands.
RESONANCE_BOUNDS_HZ = (10.0, 40.0)
# The shift the caller applies: the identified alignment, which is a fraction of
# a command interval, plus whatever output lag a closed-loop calibration folds
# into it, which calibrate_dynamics.py searches up to 15 ms.
DELAY_BOUNDS_SAMPLES = (-0.5, 4.0)


def trapezoidal_filter(command, omega, damping, step, delay=0.0):
    """`models.simulate`'s recursion written as one IIR filter.

    The shipped integrator is a two-state linear recursion with constant
    coefficients, so it is a rational filter and `lfilter` can run it over a
    whole run at once. The identification evaluates this a few thousand times
    over forty-three runs, which is minutes in a Python loop and a moment this
    way. It is the same arithmetic to within round-off, and
    test_dynamics.py checks that against `models.simulate` directly.

    The one difference is the first sample: `models.simulate` returns zero there
    by construction, which this writes as `b0 * command[0]`. Every run in the
    catalogue starts from rest inside its pre-roll, so the two agree exactly on
    the data; on a command that starts away from zero they differ by that one
    product.
    """
    command = np.asarray(command, dtype=float)
    if delay:
        positions = np.arange(len(command)) - delay
        command = np.interp(positions, np.arange(len(command)), command,
                            left=command[0], right=command[-1])
    half = 0.5 * step
    stiffness = half * omega * omega
    decay = 2.0 * half * damping * omega
    determinant = 1.0 + decay + half * stiffness
    a11 = ((1.0 + decay) - half * stiffness) / determinant
    a12 = step / determinant
    a21 = -2.0 * stiffness / determinant
    a22 = (1.0 - decay - half * stiffness) / determinant
    b1 = half * stiffness / determinant
    b2 = stiffness / determinant
    tail = a12 * b2 - a22 * b1
    return signal.lfilter([b1, b1 + tail, tail],
                          [1.0, -(a11 + a22), a11 * a22 - a12 * a21], command)


class DynamicsResponse:
    """Commanded acceleration in, the base's predicted acceleration out.

    `delay` is in samples and is *not* applied here: the caller shifts the
    command, because that is what a transport delay does to a held command and
    because the online loop already has the waveform to interpolate.
    `closed_loop.BaseResponse` has the same contract.
    """

    def __init__(self, moving_mass, resonance_hz, damping=0.0, delay=0.0,
                 force_limit=None, load_mass_bounds=None, source=None, pose=None,
                 output_low_pass_hz=OUTPUT_LOW_PASS_HZ, output_gain=1.0, rate=200.0):
        assert moving_mass > 0.0, "the moving mass comes from the URDF and must be positive"
        assert RESONANCE_BOUNDS_HZ[0] <= resonance_hz <= RESONANCE_BOUNDS_HZ[1], resonance_hz
        assert DELAY_BOUNDS_SAMPLES[0] <= delay <= DELAY_BOUNDS_SAMPLES[1], delay
        assert 0.0 <= damping < 1.0, damping
        assert 0.5 <= output_gain <= 1.5, output_gain
        self.moving_mass = float(moving_mass)
        self.resonance_hz = float(resonance_hz)
        self.damping = float(damping)
        self.delay = float(delay)
        self.force_limit = None if force_limit is None else float(force_limit)
        self.load_mass_bounds = load_mass_bounds
        self.source = source
        self.pose = pose
        self.output_low_pass_hz = (None if not output_low_pass_hz
                                   else float(output_low_pass_hz))
        self.output_gain = float(output_gain)
        self.rate = float(rate)
        self.omega = 2.0 * np.pi * self.resonance_hz
        self.reset()

    @property
    def smoothing(self):
        """The one-pole's coefficient at this rate, or None if there is no pole."""
        if self.output_low_pass_hz is None:
            return None
        return -np.expm1(-2.0 * np.pi * self.output_low_pass_hz / self.rate)

    def calibrated(self, gain=1.0, delay_seconds=0.0):
        """A copy with one gain and one further lag, as a calibration returns them."""
        state = self.state()
        state["output_gain"] = self.output_gain * float(gain)
        state["delay_samples"] = self.delay + float(delay_seconds) * self.rate
        return self.__class__.from_state(state)

    # ------------------------------------------------------------------
    # the model's own statements, before any data
    # ------------------------------------------------------------------

    @property
    def stiffness_bounds(self):
        """The constraint stiffness the identified resonance implies, in N/m."""
        if not self.load_mass_bounds:
            return None
        return [float(mass) * self.omega ** 2 for mass in self.load_mass_bounds]

    def required_force(self, acceleration):
        """Newtons the axis must deliver for a commanded acceleration."""
        return self.moving_mass * np.asarray(acceleration, dtype=float)

    def acceleration_limit(self):
        """Where the actuator stops being able to follow, in m/s^2."""
        if self.force_limit is None:
            return np.inf
        return self.force_limit / self.moving_mass

    def clip(self, acceleration):
        limit = self.acceleration_limit()
        return np.clip(acceleration, -limit, limit)

    # ------------------------------------------------------------------
    # prediction
    # ------------------------------------------------------------------

    def __call__(self, acceleration, time_step):
        """One online step, matching BaseResponse.__call__ sample for sample."""
        limited = float(self.clip(acceleration))
        if limited != float(acceleration):
            self.saturated += 1
        self.samples += 1
        if self.last_input is None or time_step <= 0.0:
            self.last_input = limited
            return self.output_gain * self.smoothed
        self.output, self.output_rate = models.trapezoidal_step(
            self.output, self.output_rate, self.last_input, limited,
            self.omega, self.damping, time_step)
        self.last_input = limited
        alpha = self.smoothing
        self.smoothed = (self.output if alpha is None
                         else self.smoothed + alpha * (self.output - self.smoothed))
        return self.output_gain * self.smoothed

    def simulate(self, acceleration_command, step, delay=None):
        """The same chain over a whole run, with the transport delay applied."""
        delay = self.delay if delay is None else delay
        plant = trapezoidal_filter(self.clip(acceleration_command), self.omega,
                                   self.damping, step, delay=delay)
        return self.output_gain * self.smooth(plant)

    def smooth(self, trace):
        """The output low pass, as the measured path applies it: one pole, causal."""
        alpha = self.smoothing
        if alpha is None:
            return np.asarray(trace, dtype=float)
        return signal.lfilter([alpha], [1.0, alpha - 1.0], trace)

    def reset(self):
        self.output = 0.0
        self.output_rate = 0.0
        self.smoothed = 0.0
        self.last_input = None
        self.saturated = 0
        self.samples = 0
        return self

    # ------------------------------------------------------------------
    # on disk
    # ------------------------------------------------------------------

    def state(self):
        return dict(moving_mass_kg=self.moving_mass, resonance_hz=self.resonance_hz,
                    damping=self.damping, delay_samples=self.delay,
                    delay_ms=1000.0 * self.delay / self.rate,
                    force_limit_n=self.force_limit,
                    acceleration_limit_mps2=float(self.acceleration_limit()),
                    load_mass_bounds_kg=self.load_mass_bounds,
                    stiffness_bounds_n_per_m=self.stiffness_bounds,
                    output_low_pass_hz=self.output_low_pass_hz,
                    output_gain=self.output_gain, rate_hz=self.rate,
                    urdf=self.source, pose=self.pose)

    def write(self, path):
        Path(path).write_text(json.dumps(self.state(), indent=1), encoding="utf-8")
        return self

    @classmethod
    def from_state(cls, state):
        return cls(moving_mass=state["moving_mass_kg"],
                   resonance_hz=state["resonance_hz"],
                   damping=state.get("damping", 0.0),
                   delay=state.get("delay_samples", 0.0),
                   force_limit=state.get("force_limit_n"),
                   load_mass_bounds=state.get("load_mass_bounds_kg"),
                   source=state.get("urdf"), pose=state.get("pose"),
                   output_low_pass_hz=state.get("output_low_pass_hz",
                                                OUTPUT_LOW_PASS_HZ),
                   output_gain=state.get("output_gain", 1.0),
                   rate=state.get("rate_hz", 200.0))

    @classmethod
    def load(cls, path):
        with Path(path).open(encoding="utf-8") as stream:
            return cls.from_state(json.load(stream))
