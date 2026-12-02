#!/usr/bin/env python3
"""Random-phase multisine displacement for the gantry's three translation axes.

The gantry carries the arm's base. Driving it with a multisine - a sum of
sinusoids at distinct frequencies, each with its own amplitude and phase -
excites a whole band in one run instead of one tone at a time, which is what
the frequency-response work in docs/experiments/inertia_mapping_200hz needed
and what identification of the arm's reaction to its base needs next.

This module is the waveform only. It imports no ROS, so it can be unit tested
and plotted on its own; gantry_disturbance.py is the node that drives Gazebo
with it (see `--config`/`~config` there) and
sim/sim_bringup/config/gantry_multisine*.yaml are the shipped configurations.

Scope: translation. The gantry's fourth axis, r_joint, is rotational and is
left at zero here - see AXES.

================================================================================
What is generated
================================================================================

Per axis, the commanded *displacement* is

    p(t) = e(t) * s(t),        s(t) = sum_k a_k * sin(w_k * t + phi_k)

with e the shared start/stop envelope (Envelope below), w_k = 2*pi*f_k and the
sum running over that axis' own tones. Every axis shares one clock and one
envelope; everything else - frequencies, amplitudes, phases, seed - is per
axis. One axis', two axes' or three axes' excitation is therefore the same
thing with one, two or three axes enabled.

Position, velocity, acceleration and jerk all come from the product rule on
e*s, in closed form, never by differencing samples:

    p   = e s
    p'  = e' s  +   e s'
    p'' = e'' s + 2 e' s' +   e s''
    p'''= e'''s + 3 e'' s' + 3 e' s'' + e s'''

and s' , s'', s''' are the analytic derivatives of the sum,

    s'   = sum  a_k w_k   cos(.)
    s''  = sum -a_k w_k^2 sin(.)
    s''' = sum -a_k w_k^3 cos(.)

so each of the four is exact at any t, independent of the publish rate. See
Multisine.__call__.

================================================================================
Units
================================================================================

SI throughout, and the configuration files are read in the same units:

    frequencies         Hz
    amplitude, weights  m          (displacement, not velocity)
    phases              rad
    duration, ramps     s
    rate                Hz
    displacement limit  m
    velocity limit      m/s
    acceleration limit  m/s^2
    jerk limit          m/s^3

================================================================================
Amplitude normalisation
================================================================================

`weights` set the tones' amplitudes *relative to each other*; `amplitude` sets
the size of the result. `normalisation` says which measure of the sum
`amplitude` refers to, and one scalar per axis carries it:

  peak (default)
      a_k = amplitude * c_k / max_t |sum_k c_k sin(w_k t + phi_k)|,
      the maximum taken over `normalisation_samples` points evenly spaced on
      [0, duration]. `amplitude` is then the peak excursion of the steady part
      of the waveform, which is how the 20 mm and 30 mm disturbances in
      docs/experiments/inertia_mapping_200hz are specified. It is a grid
      maximum, so the true continuous peak can be a little higher - at the
      8000-point default and this band the gap is below 0.01 %, and the limit
      check below uses its own finer grid over the whole run, envelope
      included, so nothing depends on this grid being exact.

  rms
      a_k = amplitude * c_k / sqrt(sum_k c_k^2 / 2). `amplitude` is then the
      RMS of the steady part, exactly, for distinct frequencies. Useful when
      the point is to put a known amount of energy in, rather than to respect
      a stroke.

  none
      a_k = c_k. The weights are the per-tone amplitudes in metres and
      `amplitude` must be left out. Useful for replaying a waveform someone
      else specified tone by tone.

Normalisation scales one axis uniformly, so it never changes the waveform's
shape, the relative content of its tones, or any other axis.

The default weights are c_k = 1/(1 + (f_k/4)^2), a first-order roll-off at
4 Hz, carried over from the disturbances the inertia weights and the PID gains
were identified against (pid_tuning.wave). Flat weights would put nearly all
of the acceleration in the top of the band, since a tone's acceleration goes
as f^2 at fixed displacement.

================================================================================
Limits
================================================================================

`limits` bounds |p|, |p'|, |p''| and |p'''| for each enabled axis, including
ramps. `limit_samples` controls the resolution of the sample grid. Analytic
derivative bounds cover the intervals between points, including both sides
of each envelope knot. The sampled Euclidean norm is reported for information.

`on_exceed` says what happens when a limit is passed:

  error (default)  raise LimitError and generate nothing. The node then
                   refuses to start, so a mistyped amplitude cannot be
                   discovered halfway through a run.
  scale            scale the axis by the tightest ratio of limit to upper bound, so
                   every limit is met with the shape unchanged. The achieved
                   peak displacement is then *below* `amplitude`; the factor
                   is recorded in LimitReport.scale and logged by the node,
                   and anything comparing runs has to read it.
  warn             run as configured and report the breach.

Defaults are set from the largest disturbance this repository has actually
validated - the 30 mm, 0.5-8 Hz multisine of docs/experiments/
inertia_mapping_200hz. Rotation has separate limits in radians and their
time derivatives, with a shared simulation clock and independent seeds.
"""

import hashlib
import math
from numbers import Real

import numpy as np

# The gantry's translation axes, in the order the URDF declares the joints and
# the order gantry_velocity_controller.yaml commands them: x_joint, y_joint,
# z_joint (r_joint, rotational, is index 3 and not this module's business).
# Every joint between world and base_link has rpy 0 and the three prismatic
# axes are (1,0,0), (0,1,0) and (0,0,1), so an axis index here is also a world
# axis index - see sim/sim_description/urdf/xacro/main.xacro.
AXES = ('x', 'y', 'z')

# c_k = 1/(1 + (f_k/ROLLOFF_HZ)^2). Matches pid_tuning.wave().
DEFAULT_ROLLOFF_HZ = 4.0

# The validated band: 13 tones over 0.5 to 8 Hz, as in bench.PROFILES.
DEFAULT_FREQUENCIES = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 6.0, 7.0, 8.0)

# These bound a *mistyped configuration*, not the validated family: the
# largest disturbance this repository has measured with - 30 mm peak, the 13
# tones above, 4 s with 1 s ramps - has to pass whatever phases it draws, and
# a random-phase multisine's peak velocity, acceleration and jerk depend on
# the draw. Over 200 seeds of exactly that specification the peaks run
#
#     velocity      0.365 to 0.822 m/s     (median 0.523)
#     acceleration   10.8 to  27.9 m/s^2   (median 15.3)
#     jerk            402 to   851 m/s^3   (median 554)
#
# so the limits below are the maxima rounded up by roughly a tenth. The
# survey is reproduced by test_multisine.LimitDefaultsTest, which fails if a
# default drops under what the validated specification can ask for.
#
# Cross-checks that the mechanism can take them: x_joint, y_joint and z_joint
# carry effort 2000 N and velocity 100 m/s in the URDF, and the moving mass on
# y is the y and z axles, the plate and the arm, roughly 40 kg, so 2000 N is
# about 50 m/s^2 - 30 m/s^2 keeps a good 40 % of the effort in reserve. The
# stroke limits are +/-5 m on x and y and -0.5 to 5 m on z, far outside 40 mm.
# What actually bounds the useful amplitude is the published base
# acceleration: the gantry velocity loop's correction in
# gantry_disturbance.BaseResponse was identified over 0.5 to 8 Hz, so content
# far above that band is corrected by an extrapolation. Raise a limit in the
# configuration file, with a note on why, rather than editing this.
DEFAULT_LIMITS = {
    'displacement': 0.040,      # m
    'velocity': 0.90,           # m/s
    'acceleration': 30.0,       # m/s^2
    'jerk': 950.0,              # m/s^3
}

ENVELOPES = ('septic', 'quintic', 'raised_cosine')
NORMALISATIONS = ('peak', 'rms', 'none')
ON_EXCEED = ('error', 'scale', 'warn')

LIMIT_NAMES = ('displacement', 'velocity', 'acceleration', 'jerk')


class ConfigError(ValueError):
    """The configuration is not a waveform this module can generate."""


class LimitError(ValueError):
    """The waveform passes a limit and on_exceed is 'error'."""


class Envelope:
    """The shared start/stop window, as a value and three derivatives.

    e rises from 0 to 1 over `ramp_up`, holds 1 for `duration`, falls back to
    0 over `ramp_down`, and is 0 outside. On the rise u = t/ramp_up and on the
    fall u = (total - t)/ramp_down, so with w the shape function,

        e^(n)(t) = w^(n)(u) / ramp_up^n            on the rise
        e^(n)(t) = (-1)^n w^(n)(u) / ramp_down^n   on the fall

    Three shapes, differing only in how many derivatives vanish at u = 0 and
    u = 1 - that is, in which of the four published quantities is continuous
    at the start and the stop:

      septic (default)  w = 35u^4 - 84u^5 + 70u^6 - 20u^7.  w, w', w'' and
                        w''' all vanish at both ends, so position, velocity,
                        acceleration *and jerk* all start and stop at zero
                        with no step. This is the shape to use when jerk is
                        one of the limits, which here it is.
      quintic           w = 10u^3 - 15u^4 + 6u^5. w''' does not vanish
                        (w'''(0) = 60), so jerk steps by 60*s(0)/ramp^3 at the
                        start. This is the window bench.py and
                        pid_tuning.wave use, kept so their runs can be
                        reproduced exactly.
      raised_cosine     w = (1 - cos(pi u))/2. w'' does not vanish either
                        (w''(0) = pi^2/2), so *acceleration* steps. This is
                        the window gantry_disturbance.py's single-tone path
                        applies, there to the velocity rather than to the
                        displacement; kept for comparison, not recommended
                        when the acceleration is the signal being fed forward.

    A zero ramp is allowed and means no ramp on that side: e jumps to 1, and
    the position itself steps unless s happens to be zero there. Nothing but
    an explicit 0 selects that.
    """

    def __init__(self, shape, ramp_up, ramp_down, duration):
        if shape not in ENVELOPES:
            raise ConfigError('envelope must be one of %s, got %r' % (list(ENVELOPES), shape))
        self.shape = shape
        self.ramp_up = float(ramp_up)
        self.ramp_down = float(ramp_down)
        self.duration = float(duration)
        self.steady_end = self.ramp_up + self.duration
        self.total = self.steady_end + self.ramp_down

    @staticmethod
    def _shape(shape, u):
        """w and its first three derivatives in u, for u in [0, 1]."""
        u = np.asarray(u, dtype=float)
        if shape == 'septic':
            w = u**4 * (35.0 - 84.0*u + 70.0*u*u - 20.0*u**3)
            d1 = u**3 * (140.0 - 420.0*u + 420.0*u*u - 140.0*u**3)
            d2 = u*u * (420.0 - 1680.0*u + 2100.0*u*u - 840.0*u**3)
            d3 = u * (840.0 - 5040.0*u + 8400.0*u*u - 4200.0*u**3)
        elif shape == 'quintic':
            w = u**3 * (10.0 - 15.0*u + 6.0*u*u)
            d1 = 30.0 * u*u * (1.0-u)**2
            d2 = 60.0 * u * (1.0-u) * (1.0-2.0*u)
            d3 = 60.0 - 360.0*u + 360.0*u*u
        else:  # raised_cosine
            angle = math.pi * u
            w = 0.5 * (1.0 - np.cos(angle))
            d1 = 0.5 * math.pi * np.sin(angle)
            d2 = 0.5 * math.pi**2 * np.cos(angle)
            d3 = -0.5 * math.pi**3 * np.sin(angle)
        return w, d1, d2, d3

    def __call__(self, t):
        """e, e', e'' and e''' at t. Scalar or array in, same shape out."""
        t = np.asarray(t, dtype=float)
        value = np.zeros(t.shape)
        d1 = np.zeros(t.shape)
        d2 = np.zeros(t.shape)
        d3 = np.zeros(t.shape)

        # A zero ramp needs no special case: with ramp_up 0 this mask already
        # starts at t = 0, and with ramp_down 0 it already ends at total.
        steady = (t >= self.ramp_up) & (t <= self.steady_end)
        value[steady] = 1.0

        if self.ramp_up > 0.0:
            rising = (t > 0.0) & (t < self.ramp_up)
            if rising.any():
                w, a, b, c = self._shape(self.shape, t[rising] / self.ramp_up)
                value[rising] = w
                d1[rising] = a / self.ramp_up
                d2[rising] = b / self.ramp_up**2
                d3[rising] = c / self.ramp_up**3

        if self.ramp_down > 0.0:
            falling = (t > self.steady_end) & (t < self.total)
            if falling.any():
                u = (self.total - t[falling]) / self.ramp_down
                w, a, b, c = self._shape(self.shape, u)
                value[falling] = w
                # du/dt = -1/ramp_down, so odd derivatives change sign.
                d1[falling] = -a / self.ramp_down
                d2[falling] = b / self.ramp_down**2
                d3[falling] = -c / self.ramp_down**3

        return value, d1, d2, d3

    def derivative_bounds(self, ramp):
        """Absolute bounds through order five on one ramp."""
        if self.shape == 'raised_cosine':
            return [1.0] + [0.5 * (math.pi / ramp)**order for order in range(1, 6)]
        # Smoothstep in the Bernstein basis. Each derivative is bounded by
        # its largest control point because the basis is a partition of unity.
        degree = 7 if self.shape == 'septic' else 5
        points = np.repeat([0.0, 1.0], (degree + 1) // 2)
        bounds = [1.0]
        for order in range(1, 6):
            points = np.diff(points) * ((degree - order + 1) / ramp)
            bounds.append(float(np.max(np.abs(points))))
        return bounds


class AxisWaveform:
    """One axis' sum of sinusoids, s(t), and its three derivatives.

    frequencies are Hz, amplitudes metres, phases radians, one of each per
    tone. The amplitudes here are already normalised: see
    Multisine.from_config.
    """

    def __init__(self, frequencies, amplitudes, phases, weights=None, seed=None):
        self.frequencies = np.asarray(frequencies, dtype=float)
        self.amplitudes = np.asarray(amplitudes, dtype=float)
        self.phases = np.asarray(phases, dtype=float)
        if not (self.frequencies.shape == self.amplitudes.shape == self.phases.shape):
            raise ConfigError('frequencies, amplitudes and phases must have one entry per tone')
        self.omega = 2.0 * math.pi * self.frequencies
        # Kept for the record a run writes out, not used in the waveform.
        self.weights = None if weights is None else np.asarray(weights, dtype=float)
        self.seed = seed

    def scaled(self, factor):
        """The same waveform with every tone scaled, phases untouched."""
        return AxisWaveform(self.frequencies, self.amplitudes * factor, self.phases,
                            weights=self.weights, seed=self.seed)

    def __call__(self, t):
        """s, s', s'' and s''' at t. Scalar or array in, same shape out."""
        scalar = np.isscalar(t) or np.asarray(t).ndim == 0
        t = np.atleast_1d(np.asarray(t, dtype=float))
        angles = t[..., None] * self.omega + self.phases
        sin, cos = np.sin(angles), np.cos(angles)
        a = self.amplitudes
        w = self.omega
        out = (sin @ a,
               cos @ (a * w),
               sin @ (-a * w * w),
               cos @ (-a * w**3))
        return tuple(float(value[0]) for value in out) if scalar else out

    def peak_grid(self, duration, samples):
        """max |s| over `samples` points evenly spaced on [0, duration]."""
        grid = np.linspace(0.0, duration, int(samples))
        return float(np.max(np.abs(self(grid)[0])))

    def rms(self):
        """The exact RMS of s over a long window, for distinct frequencies."""
        return float(math.sqrt(0.5 * float(self.amplitudes @ self.amplitudes)))


class Sample(object):
    """Position, velocity, acceleration and jerk, one length-3 array each.

    The arrays are indexed by AXES and are in the world frame, which for the
    translation axes is also the gantry frame (see AXES).
    """

    __slots__ = ('t', 'position', 'velocity', 'acceleration', 'jerk')

    def __init__(self, t, position, velocity, acceleration, jerk):
        self.t = t
        self.position = position
        self.velocity = velocity
        self.acceleration = acceleration
        self.jerk = jerk

    def __repr__(self):
        return ('Sample(t=%.6f, position=%s, velocity=%s, acceleration=%s, jerk=%s)'
                % (self.t, self.position, self.velocity, self.acceleration, self.jerk))


class LimitReport(object):
    """What the limit check found, per axis and in total."""

    __slots__ = ('peaks', 'upper_bounds', 'limits', 'scale', 'breaches', 'norm_peaks')

    def __init__(self, peaks, upper_bounds, limits, scale, breaches, norm_peaks):
        self.peaks = peaks            # {axis: {quantity: peak}}
        self.upper_bounds = upper_bounds  # same shape, includes between-sample extrema
        self.limits = limits          # {quantity: limit or None}
        self.scale = scale            # {axis: factor applied, 1.0 if none}
        self.breaches = breaches      # [(axis, quantity, peak, limit)]
        self.norm_peaks = norm_peaks  # {quantity: peak of the 3-vector norm}

    def summary(self, unit='m'):
        lines = []
        for axis in sorted(self.peaks):
            peak = self.peaks[axis]
            lines.append('%s: %.4f %s, %.4f %s/s, %.3f %s/s^2, %.1f %s/s^3%s'
                         % (axis, peak['displacement'], unit, peak['velocity'], unit,
                            peak['acceleration'], unit, peak['jerk'], unit,
                            '' if self.scale[axis] == 1.0 else
                            ' (scaled by %.4f)' % self.scale[axis]))
        lines.append('norm: %.4f %s, %.4f %s/s, %.3f %s/s^2, %.1f %s/s^3'
                     % (self.norm_peaks['displacement'], unit, self.norm_peaks['velocity'], unit,
                        self.norm_peaks['acceleration'], unit, self.norm_peaks['jerk'], unit))
        for axis, quantity, peak, limit in self.breaches:
            lines.append('OVER: %s %s upper bound %.6g > %.6g' % (axis, quantity, peak, limit))
        return '; '.join(lines)


class Multisine(object):
    """Three axes, one envelope, one clock.

    Build it with from_config(); the constructor takes already-normalised
    waveforms and is what the tests use to pin individual pieces down.
    """

    axis_names = AXES
    default_limits = DEFAULT_LIMITS
    seed_offset = 0

    def __init__(self, waveforms, envelope, rate=200.0, limits=None, report=None,
                 config=None):
        self.waveforms = dict(waveforms)        # {axis: AxisWaveform}, enabled axes only
        for axis in self.waveforms:
            if axis not in self.axis_names:
                raise ConfigError('axis must be one of %s, got %r' % (list(self.axis_names), axis))
        self.envelope = envelope
        self.rate = float(rate)
        self.limits = dict(limits or {})
        self.report = report
        self.config = config

    # -- geometry of the run ------------------------------------------------

    @property
    def duration(self):
        """The steady part, excluding the ramps."""
        return self.envelope.duration

    @property
    def total(self):
        """ramp_up + duration + ramp_down: when the run is over."""
        return self.envelope.total

    @property
    def axes(self):
        """The enabled axes, in AXES order."""
        return tuple(axis for axis in self.axis_names if axis in self.waveforms)

    # -- the waveform itself ------------------------------------------------

    def __call__(self, t):
        """A Sample at t. Zero outside [0, total], and zero on disabled axes.

        t may be a scalar, in which case each field is a length-3 array, or an
        array of n times, in which case each field is (n, 3).
        """
        scalar = np.isscalar(t) or np.asarray(t).ndim == 0
        times = np.atleast_1d(np.asarray(t, dtype=float))
        sample = self._sample(times, self.envelope(times))
        if scalar:
            return Sample(float(times[0]), sample.position[0], sample.velocity[0],
                          sample.acceleration[0], sample.jerk[0])
        return sample

    def _sample(self, times, envelope):
        e, e1, e2, e3 = envelope
        shape = (len(times), len(self.axis_names))
        position = np.zeros(shape)
        velocity = np.zeros(shape)
        acceleration = np.zeros(shape)
        jerk = np.zeros(shape)
        for index, axis in enumerate(self.axis_names):
            waveform = self.waveforms.get(axis)
            if waveform is None:
                continue
            s, s1, s2, s3 = waveform(times)
            # The product rule on e*s, all four orders.
            position[:, index] = e*s
            velocity[:, index] = e1*s + e*s1
            acceleration[:, index] = e2*s + 2.0*e1*s1 + e*s2
            jerk[:, index] = e3*s + 3.0*e2*s1 + 3.0*e1*s2 + e*s3
        return Sample(times, position, velocity, acceleration, jerk)

    def finished(self, t):
        """Has the run passed its stop?"""
        return t > self.total

    # -- limits -------------------------------------------------------------

    def check_limits(self, limits=None, on_exceed='error', samples=20001):
        """Peak |p|, |p'|, |p''|, |p'''| per axis against `limits`.

        Returns (multisine, LimitReport). With on_exceed 'scale' the returned
        multisine is a new one with the offending axes scaled down; otherwise
        it is self.
        """
        if on_exceed not in ON_EXCEED:
            raise ConfigError('on_exceed must be one of %s, got %r'
                              % (list(ON_EXCEED), on_exceed))
        limits = dict(self.limits if limits is None else limits)

        def measurements(target):
            envelope = target.envelope
            segments = ((0.0, envelope.ramp_up, 1),
                        (envelope.ramp_up, envelope.steady_end, 0),
                        (envelope.steady_end, envelope.total, -1))
            peaks = np.zeros((4, len(self.axis_names)))
            upper = np.zeros_like(peaks)
            norms = np.zeros(4)
            tone_bounds = np.zeros((6, len(self.axis_names)))
            for index, axis in enumerate(self.axis_names):
                waveform = target.waveforms.get(axis)
                if waveform is not None:
                    tone_bounds[:, index] = [np.abs(waveform.amplitudes) @ waveform.omega**n
                                             for n in range(6)]

            for begin, end, direction in segments:
                duration = end - begin
                if duration <= 0.0:
                    continue
                intervals = math.ceil(duration / target.total * (samples - 1))
                if direction:
                    intervals = max(intervals, 128)
                u = np.linspace(0.0, 1.0, intervals + 1)
                times = begin + duration*u
                if direction:
                    shape = envelope._shape(envelope.shape, u if direction > 0 else 1.0-u)
                    window = [value * (direction / duration)**n for n, value in enumerate(shape)]
                    window_bounds = envelope.derivative_bounds(duration)
                else:
                    window = (1.0, 0.0, 0.0, 0.0)
                    window_bounds = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]

                # Sample both one-sided values at each knot. For each smooth
                # interval, linear interpolation has error at most h² max|f''|/8.
                sample = target._sample(times, window)
                values = [getattr(sample, name) for name in ('position', *LIMIT_NAMES[1:])]
                sampled = np.max(np.abs(values), axis=1)
                norms = np.maximum(norms, np.max(np.linalg.norm(values, axis=2), axis=1))
                bounds = np.array([
                    sum(math.comb(n, k) * window_bounds[k] * tone_bounds[n-k] for k in range(n+1))
                    for n in range(6)])
                h = np.max(np.diff(times))
                peaks = np.maximum(peaks, sampled)
                upper = np.maximum(upper, np.minimum(bounds[:4], sampled + h*h*bounds[2:]/8.0))

            def by_axis(values):
                return {axis: dict(zip(LIMIT_NAMES, values[:, index]))
                        for index, axis in enumerate(self.axis_names) if axis in target.waveforms}

            return by_axis(peaks), by_axis(np.maximum(peaks, upper)), dict(zip(LIMIT_NAMES, norms))

        per_axis, upper, norms = measurements(self)
        scale = {axis: 1.0 for axis in per_axis}
        breaches = [(axis, name, peak[name], limits[name])
                    for axis, peak in sorted(upper.items())
                    for name in LIMIT_NAMES
                    if limits.get(name) is not None and peak[name] > limits[name]]

        if not breaches or on_exceed == 'warn':
            return self, LimitReport(per_axis, upper, limits, scale, breaches, norms)
        if on_exceed == 'error':
            raise LimitError('; '.join(
                '%s %s upper bound %.6g exceeds limit %.6g' % (axis, name, peak, limit)
                for axis, name, peak, limit in breaches))

        # scale: one factor per axis, the worst ratio over the four
        # quantities. Every quantity is linear in the axis' amplitudes - the
        # envelope and the phases do not change, so the bounds scale together.
        for axis, name, peak, limit in breaches:
            scale[axis] = min(scale[axis], limit / peak)
        scaled = type(self)({axis: waveform.scaled(scale[axis])
                             for axis, waveform in self.waveforms.items()},
                            self.envelope, rate=self.rate, limits=limits,
                            config=self.config)
        per_axis, upper, norms = measurements(scaled)
        remaining = [(axis, name, peak[name], limits[name])
                     for axis, peak in sorted(upper.items())
                     for name in LIMIT_NAMES
                     if limits.get(name) is not None
                     and peak[name] > limits[name] * (1.0 + 1e-9)]
        if remaining:
            raise LimitError('scaled waveform could not be bounded within its limits')
        report = LimitReport(per_axis, upper, limits, scale, remaining, norms)
        scaled.report = report
        return scaled, report

    # -- configuration ------------------------------------------------------

    @classmethod
    def from_config(cls, config, on_exceed=None):
        """Build from a configuration dictionary; see module docstring.

        Returns (multisine, LimitReport). Raises ConfigError on anything the
        schema does not allow and LimitError when a limit is passed and
        on_exceed is 'error'.
        """
        config = validate(config, cls.axis_names, cls.default_limits)
        envelope = Envelope(config['envelope'], config['ramp_up'],
                            config['ramp_down'], config['duration'])
        waveforms = {}
        for index, axis in enumerate(cls.axis_names):
            setting = config['axes'][axis]
            if not setting['enabled']:
                continue
            frequencies = np.asarray(setting['frequencies'], dtype=float)
            weights = _weights(setting, frequencies)
            phases = _phases(setting, config, cls.seed_offset + index, len(frequencies))
            amplitudes = _normalise(config['normalisation'], setting, weights, frequencies,
                                    phases, config['duration'],
                                    config['normalisation_samples'], axis)
            waveforms[axis] = AxisWaveform(frequencies, amplitudes, phases,
                                           weights=weights, seed=setting.get('seed'))
        if not waveforms:
            raise ConfigError('no axis is enabled; enable at least one of %s' % (list(cls.axis_names),))
        multisine = cls(waveforms, envelope, rate=config['rate'],
                        limits=config['limits'], config=config)
        wave, report = multisine.check_limits(
            on_exceed=config['on_exceed'] if on_exceed is None else on_exceed,
            samples=config['limit_samples'])
        wave.report = report
        return wave, report


class RotationMultisine(Multisine):
    """The same waveform applied to intrinsic roll, pitch and yaw joint angles."""

    axis_names = ('roll', 'pitch', 'yaw')
    seed_offset = len(AXES)
    default_limits = dict(displacement=0.03, velocity=0.30, acceleration=3.0, jerk=36.0)


def run_waveforms(config, on_exceed=None):
    """Return (translation, rotation), with None for an unused group."""
    if not isinstance(config, dict) or 'rotation' not in config:
        return Multisine.from_config(config, on_exceed=on_exceed)[0], None
    linear_config = dict(config)
    rotation = linear_config.pop('rotation')
    if not isinstance(rotation, dict) or set(rotation) - {'axes', 'limits'}:
        raise ConfigError('rotation must contain axes and optional limits')
    angular_config = {key: value for key, value in linear_config.items()
                      if key not in ('axes', 'limits')}
    angular_config.update(rotation)
    angular = RotationMultisine.from_config(angular_config, on_exceed=on_exceed)[0]
    linear = validate(linear_config, allow_disabled=True)
    if any(setting['enabled'] for setting in linear['axes'].values()):
        return Multisine.from_config(linear_config, on_exceed=on_exceed)[0], angular
    return None, angular


def _weights(setting, frequencies):
    """The relative per-tone amplitudes: as given, or the 4 Hz roll-off."""
    weights = setting.get('weights')
    if weights is None:
        return 1.0 / (1.0 + (frequencies / setting['rolloff_hz'])**2)
    weights = np.asarray(weights, dtype=float)
    if weights.shape != frequencies.shape:
        raise ConfigError('weights must have one entry per frequency, got %d and %d'
                          % (len(weights), len(frequencies)))
    return weights


def axis_seed(seed, index):
    """A per-axis seed derived from one seed, the same on every numpy version.

    SeedSequence's `spawn_key` was the obvious tool for this and is not
    portable. Measured on the same configuration:

        call                                 numpy 1.17.4      numpy 1.26.4
        default_rng(412195)                  -0.754 0.088 ...  identical
        SeedSequence(entropy=412195)         -0.754 0.088 ...  identical
        SeedSequence(..., spawn_key=(0,))    -0.754 0.088 ...  -0.437 -0.673 ...
        SeedSequence(..., spawn_key=(2,))     0.883 -0.868 ...  -0.698 0.107 ...

    so a `spawn_key` of (0,) is ignored outright on 1.17 and every other key
    gives a different stream between the two, while **plain integer seeding is
    identical**. The same roll configuration therefore produced a commanded
    peak acceleration of 0.304984 rad/s^2 on one machine and 0.258091 on
    another, 18 % apart, from the phase draw alone - which makes a seed useless
    as the identity of a waveform, and that identity is what holding out seeds
    for evaluation depends on.

    So the axis index is folded into the integer seed instead of into the
    SeedSequence, with SHA-256, whose output is fixed for all time and does
    not vary with the Python version, the platform or PYTHONHASHSEED the way
    hash() does. Independence between axes is unchanged: distinct (seed, index)
    pairs give uncorrelated streams, and no axis consumes draws from another's.

    Changing this changed every multisine waveform once, so results recorded
    before it are not reproducible by re-running the command that produced
    them. See docs/experiments/multisine_xyz/six_dof.md.
    """
    digest = hashlib.sha256(('ur5e-multisine:%d:%d' % (seed, index)).encode()).digest()
    return int.from_bytes(digest[:8], 'little')


def _phases(setting, config, index, tones):
    """This axis' phases: as given, or drawn from this axis' own stream.

    Every axis draws from a stream of its own, derived from one `seed` and the
    axis index by axis_seed(). Two consequences, both of them wanted: the same
    configuration always gives the same waveform, on any machine, and changing
    one axis - its frequencies, amplitude, weights or whether it runs at all -
    cannot move another axis' phases, because no axis consumes draws from
    another's stream. A per-axis `seed` overrides the derivation for that axis
    alone, and is used as given.
    """
    phase = setting['phase']
    if phase != 'random':
        phases = np.asarray(phase, dtype=float)
        if phases.shape != (tones,):
            raise ConfigError('phase needs one entry per frequency, got %d for %d tones'
                              % (phases.size, tones))
        return phases
    seed = setting.get('seed')
    stream = seed if seed is not None else axis_seed(config['seed'], index)
    return np.random.default_rng(stream).uniform(-math.pi, math.pi, tones)


def _normalise(mode, setting, weights, frequencies, phases, duration, samples, axis):
    """Turn relative weights into metres. See the module docstring."""
    amplitude = setting.get('amplitude')
    if mode == 'none':
        if amplitude is not None:
            raise ConfigError("axis %s: normalisation 'none' takes the weights as metres, "
                              'so amplitude must be left out' % axis)
        return np.array(weights, dtype=float)
    if amplitude is None:
        raise ConfigError("axis %s: normalisation %r needs an amplitude" % (axis, mode))
    probe = AxisWaveform(frequencies, weights, phases)
    if mode == 'peak':
        divisor = probe.peak_grid(duration, samples)
    else:  # rms
        divisor = probe.rms()
    if not (divisor > 0.0) or not math.isfinite(divisor):
        raise ConfigError('axis %s: the weights sum to nothing to normalise' % axis)
    return amplitude * np.asarray(weights, dtype=float) / divisor


# ---------------------------------------------------------------------------
# Schema
# ---------------------------------------------------------------------------

TOP_LEVEL = {
    'type': 'multisine',
    'duration': 8.0,
    'ramp_up': 1.0,
    'ramp_down': 1.0,
    'rate': 200.0,
    'envelope': 'septic',
    'normalisation': 'peak',
    'normalisation_samples': 8000,
    'limit_samples': 20001,
    'seed': 412195,
    'on_exceed': 'error',
    'limits': None,     # filled from DEFAULT_LIMITS
    'axes': None,       # filled below
}

AXIS_LEVEL = {
    'enabled': None,            # defaults to "did you give this axis anything?"
    'amplitude': None,
    'frequencies': None,        # defaults to DEFAULT_FREQUENCIES
    'weights': None,
    'phase': 'random',
    'seed': None,
    'rolloff_hz': DEFAULT_ROLLOFF_HZ,
}


def validate(config, axis_names=AXES, default_limits=DEFAULT_LIMITS, allow_disabled=False):
    """Check a configuration and fill in defaults. Returns a new dict.

    Unknown keys are an error rather than a shrug: a typo in a configuration
    file would otherwise run a different experiment than the one written down.
    """
    if not isinstance(config, dict):
        raise ConfigError('the configuration must be a mapping, got %s' % type(config).__name__)
    unknown = sorted(set(config) - set(TOP_LEVEL))
    if unknown:
        raise ConfigError('unknown setting(s) %s; known are %s'
                          % (unknown, sorted(TOP_LEVEL)))

    out = {}
    for key, default in TOP_LEVEL.items():
        if key not in ('limits', 'axes'):
            out[key] = config.get(key, default)
    if out['type'] != 'multisine':
        raise ConfigError("type must be 'multisine' for this generator")

    for key in ('duration', 'ramp_up', 'ramp_down', 'rate'):
        out[key] = _positive(out[key], key, allow_zero=key in ('ramp_up', 'ramp_down'))
    for key in ('normalisation_samples', 'limit_samples'):
        value = out[key]
        if not isinstance(value, int) or isinstance(value, bool) or value < 2:
            raise ConfigError('%s must be an integer of at least 2, got %r' % (key, value))
    if out['normalisation'] not in NORMALISATIONS:
        raise ConfigError('normalisation must be one of %s, got %r'
                          % (list(NORMALISATIONS), out['normalisation']))
    if out['on_exceed'] not in ON_EXCEED:
        raise ConfigError('on_exceed must be one of %s, got %r'
                          % (list(ON_EXCEED), out['on_exceed']))
    if out['envelope'] not in ENVELOPES:
        raise ConfigError('envelope must be one of %s, got %r'
                          % (list(ENVELOPES), out['envelope']))
    if not isinstance(out['seed'], int) or isinstance(out['seed'], bool) or out['seed'] < 0:
        raise ConfigError('seed must be a non-negative integer, got %r' % (out['seed'],))

    limits = config.get('limits')
    if limits is None:
        limits = dict(default_limits)
    elif isinstance(limits, dict):
        unknown = sorted(set(limits) - set(LIMIT_NAMES))
        if unknown:
            raise ConfigError('unknown limit(s) %s; known are %s' % (unknown, list(LIMIT_NAMES)))
        merged = dict(default_limits)
        for name, value in limits.items():
            # null switches a limit off on purpose, which has to be written
            # down rather than achieved by leaving the key out.
            merged[name] = None if value is None else _positive(value, 'limits.' + name)
        limits = merged
    else:
        raise ConfigError('limits must be a mapping of %s' % (list(LIMIT_NAMES),))
    out['limits'] = limits

    axes = config.get('axes')
    if axes is None:
        axes = {}
    if not isinstance(axes, dict):
        raise ConfigError('axes must be a mapping keyed by %s' % (list(axis_names),))
    unknown = sorted(set(axes) - set(axis_names))
    if unknown:
        raise ConfigError('unknown axis/axes %s; this generator drives %s '
                          '(r_joint is rotational)' % (unknown, list(axis_names)))
    out['axes'] = {axis: _axis_settings(axis, axes.get(axis), out) for axis in axis_names}
    if not allow_disabled and not any(setting['enabled'] for setting in out['axes'].values()):
        raise ConfigError('no axis is enabled; give at least one of %s an amplitude'
                          % (list(axis_names),))
    return out


def _axis_settings(axis, setting, top):
    if setting is None:
        setting = {}
    if not isinstance(setting, dict):
        raise ConfigError('axes.%s must be a mapping, got %s' % (axis, type(setting).__name__))
    unknown = sorted(set(setting) - set(AXIS_LEVEL))
    if unknown:
        raise ConfigError('axes.%s: unknown setting(s) %s; known are %s'
                          % (axis, unknown, sorted(AXIS_LEVEL)))
    out = dict(AXIS_LEVEL)
    out.update(setting)

    # An axis runs if it was given something to run with, unless it says
    # otherwise. "enabled: false" with an amplitude is how a configuration
    # keeps an axis' settings while taking it out of the run.
    if out['enabled'] is None:
        out['enabled'] = bool(setting) and setting.get('enabled') is not False
    if not isinstance(out['enabled'], bool):
        raise ConfigError('axes.%s: enabled must be true or false, got %r' % (axis, out['enabled']))
    if not out['enabled']:
        return out

    if out['frequencies'] is None:
        out['frequencies'] = list(DEFAULT_FREQUENCIES)
    frequencies = out['frequencies']
    if isinstance(frequencies, Real) and not isinstance(frequencies, bool):
        frequencies = [frequencies]          # a single tone is a one-tone multisine
    if not isinstance(frequencies, (list, tuple)) or not frequencies:
        raise ConfigError('axes.%s: frequencies must be a non-empty list of Hz' % axis)
    frequencies = [_positive(value, 'axes.%s.frequencies' % axis) for value in frequencies]
    if len(set(frequencies)) != len(frequencies):
        raise ConfigError('axes.%s: frequencies must be distinct, got %s' % (axis, frequencies))
    nyquist = 0.5 * top['rate']
    over = [value for value in frequencies if value >= nyquist]
    if over:
        raise ConfigError('axes.%s: %s Hz is at or above the Nyquist frequency of the %g Hz '
                          'publish rate; raise rate or drop those tones'
                          % (axis, over, top['rate']))
    out['frequencies'] = frequencies

    if out['weights'] is not None:
        weights = out['weights']
        if isinstance(weights, Real) and not isinstance(weights, bool):
            weights = [weights] * len(frequencies)
        if not isinstance(weights, (list, tuple)):
            raise ConfigError('axes.%s: weights must be a list, one per frequency' % axis)
        out['weights'] = [_finite(value, 'axes.%s.weights' % axis) for value in weights]
        if all(value == 0.0 for value in out['weights']):
            raise ConfigError('axes.%s: every weight is zero' % axis)
    out['rolloff_hz'] = _positive(out['rolloff_hz'], 'axes.%s.rolloff_hz' % axis)

    if out['amplitude'] is not None:
        out['amplitude'] = _positive(out['amplitude'], 'axes.%s.amplitude' % axis)
    elif top['normalisation'] != 'none':
        raise ConfigError('axes.%s: an enabled axis needs an amplitude under normalisation %r'
                          % (axis, top['normalisation']))

    phase = out['phase']
    if phase != 'random':
        if isinstance(phase, Real) and not isinstance(phase, bool):
            phase = [phase] * len(frequencies)
        if not isinstance(phase, (list, tuple)):
            raise ConfigError("axes.%s: phase must be 'random', one number, or a list of "
                              'radians, one per frequency' % axis)
        out['phase'] = [_finite(value, 'axes.%s.phase' % axis) for value in phase]
    if out['seed'] is not None:
        seed = out['seed']
        if not isinstance(seed, int) or isinstance(seed, bool) or seed < 0:
            raise ConfigError('axes.%s: seed must be a non-negative integer, got %r' % (axis, seed))
    return out


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(float(value)):
        raise ConfigError('%s must be a finite number, got %r' % (name, value))
    return float(value)


def _positive(value, name, allow_zero=False):
    value = _finite(value, name)
    if value < 0.0 or (value == 0.0 and not allow_zero):
        raise ConfigError('%s must be %s, got %r'
                          % (name, 'zero or positive' if allow_zero else 'positive', value))
    return value


def read_config(path):
    import yaml
    with open(path) as stream:
        config = yaml.safe_load(stream)
    if config is None:
        raise ConfigError('%s is empty' % path)
    return config


def load(path):
    """Read a translation-only YAML, returning (multisine, LimitReport)."""
    return Multisine.from_config(read_config(path))


def describe(multisine, unit='m'):
    """One line per axis, for a log: what is actually going to be commanded."""
    lines = []
    for axis in multisine.axes:
        waveform = multisine.waveforms[axis]
        lines.append('%s: %d tones %.3g-%.3g Hz, seed %s, peak tone %.4f %s'
                     % (axis, len(waveform.frequencies), waveform.frequencies.min(),
                        waveform.frequencies.max(),
                        'derived' if waveform.seed is None else waveform.seed,
                        float(np.max(np.abs(waveform.amplitudes))), unit))
    lines.append('envelope %s, %.3g s up, %.3g s steady, %.3g s down, %.4g s total'
                 % (multisine.envelope.shape, multisine.envelope.ramp_up,
                    multisine.duration, multisine.envelope.ramp_down, multisine.total))
    return lines


if __name__ == '__main__':
    import argparse
    import sys

    parser = argparse.ArgumentParser(description='Print or dump a multisine from its YAML.')
    parser.add_argument('config')
    parser.add_argument('--csv', help='write t, and p/v/a/j per axis, at `rate`, here')
    parser.add_argument('--on-exceed', choices=ON_EXCEED,
                        help="override the file's on_exceed")
    arguments = parser.parse_args()
    try:
        linear, angular = run_waveforms(read_config(arguments.config), on_exceed=arguments.on_exceed)
    except (ConfigError, LimitError) as error:
        sys.exit('%s: %s' % (type(error).__name__, error))
    groups = [(wave, unit) for wave, unit in ((linear, 'm'), (angular, 'rad')) if wave is not None]
    for wave, unit in groups:
        for line in describe(wave, unit):
            print(line)
        print(wave.report.summary(unit))
    if arguments.csv:
        wave, _ = groups[0]
        times = np.arange(0.0, wave.total + 0.5/wave.rate, 1.0/wave.rate)
        header = ['t']
        columns = [times]
        for wave, _ in groups:
            sample = wave(times)
            for name in ('position', 'velocity', 'acceleration', 'jerk'):
                header.extend('%s_%s' % (axis, name) for axis in wave.axis_names)
                columns.append(getattr(sample, name))
        np.savetxt(arguments.csv, np.column_stack(columns), delimiter=',',
                   header=','.join(header), comments='')
        print('wrote %s, %d rows' % (arguments.csv, len(times)))
