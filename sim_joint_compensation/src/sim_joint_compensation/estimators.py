"""Turning an imperfect stream of base poses into a pose and a twist.

Classical filters only, nothing trained. No ROS in here; m, rad, s, Hz.

Every filter works on six separate channels: x, y, z and the intrinsic Z-Y-X
angles roll, pitch, yaw of the arm's base in world. The base tilts by little,
so the angles stay far from their singularity at pitch = +/-pi/2.
"""

import numpy as np

from sim_joint_compensation.compensator import BaseSample
from sim_joint_compensation.rocking import matrices


def euler(rotation):
    """Intrinsic Z-Y-X angles as [roll, pitch, yaw]."""
    return np.array([np.arctan2(rotation[2, 1], rotation[2, 2]),
                     -np.arcsin(np.clip(rotation[2, 0], -1.0, 1.0)),
                     np.arctan2(rotation[1, 0], rotation[0, 0])])


def angular_velocity(angles, rates):
    """World angular velocity from the angles' rates."""
    _, pitch, yaw = angles
    cp, sp, cy, sy = np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([cy * cp * rates[0] - sy * rates[1],
                     sy * cp * rates[0] + cy * rates[1],
                     -sp * rates[0] + rates[2]])


class SampleClock:
    """When a frame was really taken, from the times frames arrive.

    A camera system runs on a steady clock; the network adds a delay, jitter
    and bursts. This follows the arrivals with a slow phase lock at the known
    frame period and subtracts the known mean delay.
    """

    def __init__(self, period, delay, gain=0.02, resync=0.05):
        self.period, self.delay = float(period), float(delay)
        self.gain, self.resync = float(gain), float(resync)
        self.last = None

    def __call__(self, arrival):
        if self.last is None:
            self.last = arrival
        else:
            expected = self.last + self.period
            error = arrival - expected
            if abs(error) > self.resync:        # a gap: frames were lost
                expected += self.period * round(error / self.period)
                error = arrival - expected
            self.last = expected + self.gain * error
        return self.last - self.delay


class _Channels:
    """Keeps yaw continuous and packs a filter's state into a BaseSample."""

    def __init__(self):
        self.yaw = None
        self.stamp = None

    def measurement(self, position, rotation):
        angles = euler(rotation)
        if self.yaw is not None:
            angles[2] += 2 * np.pi * round((self.yaw - angles[2]) / (2 * np.pi))
        self.yaw = angles[2]
        return np.concatenate((position, angles))

    @staticmethod
    def sample(stamp, received, value, rate, model=None):
        return BaseSample(stamp, value[:3], matrices(*value[3:]), rate[:3],
                          angular_velocity(value[3:], rate[3:]), received, model)


class Butterworth(_Channels):
    """Second-order low pass on the pose, and the derivative of the result.

    Here for comparison. It is causal, so it delays: at 8 Hz about 28 ms at low
    frequency, 13 deg at 1.27 Hz.
    """

    def __init__(self, settings):
        super().__init__()
        self.w = 2 * np.pi * float(settings["cutoff_hz"])

    def update(self, stamp, received, position, rotation):
        y = self.measurement(position, rotation)
        if self.stamp is None or not 0.0 < stamp - self.stamp < 0.2:
            self.x = np.stack((y, np.zeros(6)))
        else:
            # Exact step for an input held over the interval.
            dt, w = stamp - self.stamp, self.w
            a = w / np.sqrt(2.0)
            e, c, s = np.exp(-a * dt), np.cos(a * dt), np.sin(a * dt)
            off, v = self.x[0] - y, self.x[1]
            self.x = np.stack((y + e * (off * (c + s) + v * s / a),
                               e * (v * (c - s) - 2 * a * off * s)))
        self.stamp = stamp
        return self.sample(stamp, received, self.x[0], self.x[1])


class _Kalman(_Channels):
    """Six scalar-measurement Kalman filters sharing one time step."""

    size = 0

    def __init__(self, settings):
        super().__init__()
        self.r = np.repeat([float(settings["noise_position_m"]),
                            float(settings["noise_angle_rad"])], 3) ** 2

    def update(self, stamp, received, position, rotation):
        y = self.measurement(position, rotation)
        if self.stamp is None or not 0.0 < stamp - self.stamp < 0.2:
            self.x = np.zeros((6, self.size))
            self.x[:, 0] = y
            self.p = np.tile(np.diag(self.start), (6, 1, 1))
        else:
            f, q = self.model(stamp - self.stamp)
            self.x = self.x @ f.T
            p = f @ self.p @ f.T + q
            ph = p @ self.h
            gain = ph / (ph @ self.h + self.r)[:, None]
            self.x = self.x + gain * (y - self.x @ self.h)[:, None]
            self.p = p - gain[:, :, None] * ph[:, None, :]
        self.stamp = stamp
        return self.sample(stamp, received, self.x @ self.h, self.x @ self.h_rate, self)


class ConstantAcceleration(_Kalman):
    """Position, velocity, acceleration; the jerk is the process noise."""

    size = 3
    h = np.array([1.0, 0.0, 0.0])
    h_rate = np.array([0.0, 1.0, 0.0])
    start = (1e-4, 1e-2, 1.0)

    def __init__(self, settings):
        super().__init__(settings)
        self.jerk = np.repeat([float(settings["jerk_position_m_s3"]),
                               float(settings["jerk_angle_rad_s3"])], 3) ** 2

    def model(self, dt):
        f = np.array([[1, dt, dt * dt / 2], [0, 1, dt], [0, 0, 1]])
        q = np.array([[dt ** 5 / 20, dt ** 4 / 8, dt ** 3 / 6],
                      [dt ** 4 / 8, dt ** 3 / 3, dt ** 2 / 2],
                      [dt ** 3 / 6, dt ** 2 / 2, dt]])
        return f, self.jerk[:, None, None] * q


class OscillatorModel(_Kalman):
    """A slow drift, a lightly damped oscillator and vibration, per channel.

    State: drift, drift rate, swing, swing rate, vibration. The oscillator's
    frequency and damping are those of the chassis on its tracks. Vibration is
    first-order coloured noise: part of where the base is now, forgotten within
    1 / (2 pi vibration_hz) seconds. Without it every fast shake would be taken
    for a swing and carried forward. The model is what predicts, so `ahead`
    gives a phase lead without differentiating noise.
    """

    size = 5
    h = np.array([1.0, 0.0, 1.0, 0.0, 1.0])
    h_rate = np.array([0.0, 1.0, 0.0, 1.0, 0.0])
    start = (1e-4, 1e-2, 1e-4, 1e-2, 1e-6)

    def __init__(self, settings):
        super().__init__(settings)
        self.w = 2 * np.pi * float(settings["swing_hz"])
        self.zeta = float(settings["swing_damping"])
        self.drift = np.repeat([float(settings["drift_position_m_s2"]),
                                float(settings["drift_angle_rad_s2"])], 3) ** 2
        # Yaw is the one angle that turning on the spot changes on purpose.
        self.drift[5] = float(settings.get("drift_yaw_rad_s2", settings["drift_angle_rad_s2"])) ** 2
        self.swing = np.repeat([float(settings["swing_position_m_s2"]),
                                float(settings["swing_angle_rad_s2"])], 3) ** 2
        self.corner = 2 * np.pi * float(settings["vibration_hz"])
        self.vibration = np.repeat([float(settings["vibration_position_m"]),
                                    float(settings["vibration_angle_rad"])], 3) ** 2

    def transition(self, dt):
        w, zeta = self.w, self.zeta
        wd = w * np.sqrt(1 - zeta ** 2)
        e, c, s = np.exp(-zeta * w * dt), np.cos(wd * dt), np.sin(wd * dt)
        f = np.zeros((5, 5))
        f[:2, :2] = [[1, dt], [0, 1]]
        f[2:4, 2:4] = [[e * (c + zeta * w / wd * s), e * s / wd],
                       [-w * w * e * s / wd, e * (c - zeta * w / wd * s)]]
        f[4, 4] = np.exp(-self.corner * dt)
        return f

    def model(self, dt):
        q = np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        noise = np.zeros((6, 5, 5))
        noise[:, :2, :2] = self.drift[:, None, None] * q
        noise[:, 2:4, 2:4] = self.swing[:, None, None] * q
        f = self.transition(dt)
        noise[:, 4, 4] = self.vibration * (1.0 - f[4, 4] ** 2)
        return f, noise

    def sample(self, stamp, received, value, rate, model=None):
        # A copy of the state travels with the sample, so a prediction made in
        # the control loop belongs to exactly this sample.
        state = self.x.copy()
        return _Channels.sample(stamp, received, value, rate,
                                lambda ahead: self.ahead(state, ahead))

    def ahead(self, state, seconds):
        """(position, rotation) `seconds` after the sample `state` came with."""
        value = state @ self.transition(seconds).T @ self.h
        return value[:3], matrices(*value[3:])


ESTIMATORS = {"butterworth": Butterworth, "kalman": ConstantAcceleration,
              "oscillator": OscillatorModel}


def mount(position, rotation, linear, angular, offset, mount_rotation):
    """The arm base's pose and twist from those of a chassis frame it is bolted
    to: `offset` (m) and `mount_rotation` are base_link in chassis axes. All
    twists are in world."""
    arm = rotation @ offset
    return (position + arm, rotation @ mount_rotation,
            linear + np.cross(angular, arm), angular)
