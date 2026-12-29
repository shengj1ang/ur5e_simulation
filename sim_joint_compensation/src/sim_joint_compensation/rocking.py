"""The rocking of a tracked base while it turns, as a repeatable disturbance.

No ROS in here. Everything is in m, rad, s and Hz.

The chassis is a rigid body rocking about the point on the ground under its
centre, between the tracks. Roll, pitch and yaw are random processes; every
translation of the arm's base follows from them by that rigid rotation, so x
and z come out coherent with pitch, and y with roll, without being told to.

Frames. The motion is described by the arm's base (`base_link`) relative to
where it rests: three translations along the rest axes (x forward, y left, z
up) and intrinsic Z-Y-X angles, R = Rz(yaw) Ry(pitch) Rx(roll). Positive pitch
tips the front down, and moves an arm base that is above the pivot forward.
"""

import csv

import numpy as np

COLUMNS = ("t_s", "x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad")


def matrices(roll, pitch, yaw):
    """Rz(yaw) Ry(pitch) Rx(roll) for arrays of angles, shape (N, 3, 3)."""
    cr, sr, cp, sp, cy, sy = (f(np.asarray(a, dtype=float)) for a in (roll, pitch, yaw)
                              for f in (np.cos, np.sin))
    return np.stack((np.stack((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr), -1),
                     np.stack((sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr), -1),
                     np.stack((-sp, cp * sr, cp * cr), -1)), -2)


def soft_limit(value, limit, knee=0.7):
    """Identity up to knee * limit, then a smooth approach to +/- limit."""
    value = np.asarray(value, dtype=float)
    start = knee * limit
    room = limit - start
    over = np.maximum(np.abs(value) - start, 0.0)
    return np.where(over > 0, np.sign(value) * (start + room * np.tanh(over / room)), value)


def _resonator(drive, hz, damping, dt):
    """Response of a damped oscillator to `drive`, by exact zero-order hold."""
    w = 2 * np.pi * hz
    wd = w * np.sqrt(1.0 - damping ** 2)
    e, c, s = np.exp(-damping * w * dt), np.cos(wd * dt), np.sin(wd * dt)
    a11, a12 = e * (c + damping * w / wd * s), e * s / wd
    a21, a22 = -w * w * a12, e * (c - damping * w / wd * s)
    b1, b2 = (1.0 - a11) / (w * w), a12
    out = np.empty(len(drive))
    x = v = 0.0
    for i, u in enumerate(drive):
        x, v = a11 * x + a12 * v + b1 * u, a21 * x + a22 * v + b2 * u
        out[i] = x
    return out


def _band(signal, dt, low, high):
    """Keep low..high Hz, by zeroing the rest of the spectrum."""
    spectrum = np.fft.rfft(signal)
    hz = np.fft.rfftfreq(len(signal), dt)
    spectrum[(hz < low) | (hz > high)] = 0.0
    return np.fft.irfft(spectrum, len(signal))


def _unit(signal):
    signal = signal - signal.mean()
    return signal / signal.std()


def turn_rate(t, turn):
    """Yaw rate after a 0 -> rate step at t = 0 and back to 0 at duration_s.

    The tracks stick first (dead time), then the rate follows a second-order
    response that overshoots and rings.
    """
    zeta, w = float(turn["damping"]), 2 * np.pi * float(turn["ring_hz"])
    wn = w / np.sqrt(1.0 - zeta ** 2)

    def step(s):
        s = np.maximum(s, 0.0)
        return 1.0 - np.exp(-zeta * wn * s) * (np.cos(w * s) + zeta * wn / w * np.sin(w * s))
    dead = float(turn["dead_time_s"])
    return float(turn["rate_rad_s"]) * (step(t - dead) - step(t - dead - float(turn["duration_s"])))


class Motion:
    """A sampled trajectory of the arm's base; see the module docstring."""

    def __init__(self, t, delta):
        self.t = np.asarray(t, dtype=float)
        self.delta = np.asarray(delta, dtype=float)       # (N, 6): x y z roll pitch yaw
        if self.delta.shape != (len(self.t), 6) or not np.all(np.isfinite(self.delta)):
            raise ValueError("a motion needs one finite row of six values per time")
        if len(self.t) < 3 or np.any(np.diff(self.t) <= 0):
            raise ValueError("times must increase")

    @property
    def duration(self):
        return float(self.t[-1])

    def gantry(self, pivot_below_base):
        """What the six-axis gantry has to do: (translation, its velocity,
        [yaw, pitch, roll]). Its gimbal sits `pivot_below_base` m under
        base_link, so the tilt itself already moves the arm's base a little."""
        roll, pitch, yaw = self.delta[:, 3:].T
        lever = np.array([0.0, 0.0, float(pivot_below_base)])
        carried = matrices(roll, pitch, yaw) @ lever - lever
        position = self.delta[:, :3] - carried
        return position, np.gradient(position, self.t, axis=0), np.column_stack((yaw, pitch, roll))

    def write(self, path):
        with open(path, "w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(COLUMNS)
            for t, row in zip(self.t, self.delta):
                writer.writerow(["%.4f" % t] + ["%.7f" % v for v in row])


def replay(path, scale=1.0, angle_limit=0.14):
    """Read measured motion of the arm's base from CSV; see COLUMNS."""
    with open(path, newline="") as stream:
        reader = csv.DictReader(line for line in stream if not line.startswith("#"))
        if tuple(reader.fieldnames or ()) != COLUMNS:
            raise ValueError("%s: columns must be %s" % (path, ",".join(COLUMNS)))
        rows = np.array([[float(row[c]) for c in COLUMNS] for row in reader])
    delta = scale * rows[:, 1:]
    delta[:, 3:5] = soft_limit(delta[:, 3:5], angle_limit)
    return Motion(rows[:, 0] - rows[0, 0], delta)


def generate(config, scale=1.0, seed=None):
    """The synthetic rocking. The same config, scale and seed always give the
    same trajectory, and `scale` only multiplies it (before the limit)."""
    dt = 1.0 / float(config["sample_rate_hz"])
    duration = float(config["duration_s"])
    if duration * float(config["envelope"]["cutoff_hz"]) < 1.0:
        raise ValueError("duration_s is too short for one swell of the envelope")
    t = np.arange(int(round(duration / dt)) + 1) * dt
    n = len(t)
    random = np.random.RandomState(int(config["seed"] if seed is None else seed))
    # Drawn once in a fixed order, so changing one amplitude cannot reshuffle
    # the others.
    noise = random.standard_normal((9, n))
    pitch, roll, yaw = config["pitch"], config["roll"], config["yaw"]
    turn = config.get("turn")

    calm = float(config["envelope"]["spread"])
    bursts = np.exp(calm * _unit(_band(noise[0], dt, 0.5 / duration,
                                       float(config["envelope"]["cutoff_hz"]))))

    def narrow(drive, settings):
        return _resonator(drive, float(settings["centre_hz"]), float(settings["damping"]), dt)

    def rocking(drive, shake, settings):
        """Resonance plus vibration, under the shared envelope. The 0.5-4 Hz
        standard deviation of the resonance is set exactly."""
        band = bursts * _unit(narrow(drive, settings))
        band *= float(settings["band_std_rad"]) / _band(band, dt, 0.5, 4.0).std()
        vibration = bursts * _unit(_resonator(shake, float(settings["vibration_hz"]), 0.4, dt))
        return band + vibration * float(settings["vibration_std_rad"]) / vibration.std()

    def slow(drive, settings):
        return float(settings["slow_std_rad"]) * _unit(
            _band(drive, dt, 0.5 / duration, float(settings["slow_cutoff_hz"])))

    def mixed(own, share):
        return share * noise[1] + np.sqrt(1.0 - share ** 2) * own

    pitch_band = rocking(noise[1], noise[2], pitch)
    roll_band = rocking(mixed(noise[3], float(roll["pitch_correlation"])), noise[4], roll)
    yaw_band = bursts * _unit(narrow(mixed(noise[5], float(yaw["pitch_correlation"])), yaw))
    yaw_band *= float(yaw["std_rad"]) / yaw_band.std()
    pitch_slow, roll_slow = slow(noise[6], pitch), slow(noise[7], roll)

    # Rest at both ends, or only rock while the tracks are turning.
    if turn:
        start = float(turn["start_s"])
        rate = turn_rate(t - start, turn)
        gate = np.clip(np.abs(rate) / abs(float(turn["rate_rad_s"])), 0.0, 1.0)
        turned = np.concatenate(([0.0], np.cumsum(0.5 * (rate[1:] + rate[:-1]) * dt)))
    else:
        ramp = float(config["ramp_s"])
        gate = 0.5 - 0.5 * np.cos(np.pi * np.clip(np.minimum(t, t[-1] - t) / ramp, 0.0, 1.0))
        turned = np.zeros(n)

    limit = float(config["angle_limit_rad"])
    angle_roll = soft_limit(scale * gate * (roll_band + roll_slow), limit)
    angle_pitch = soft_limit(scale * gate * (pitch_band + pitch_slow), limit)
    angle_yaw = soft_limit(scale * gate * yaw_band, limit) + turned

    # Rigid rotation about the pivot; nothing else moves the arm's base.
    arm = np.array(config["arm_base_from_pivot_m"], dtype=float)
    position = matrices(angle_roll, angle_pitch, angle_yaw) @ arm - arm
    return Motion(t, np.column_stack((position, angle_roll, angle_pitch, angle_yaw)))


def load(config, scale=1.0, seed=None):
    """`replay_csv` in the config wins over the synthetic motion."""
    if config.get("replay_csv"):
        return replay(config["replay_csv"], scale, float(config["angle_limit_rad"]))
    return generate(config, scale, seed)
