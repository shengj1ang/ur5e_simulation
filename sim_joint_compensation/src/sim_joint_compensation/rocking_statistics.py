"""The statistics the real base's rocking was described with, computed the same
way from any recorded base motion. No ROS in here; m, rad, s and Hz.
"""

import numpy as np
from scipy import signal

# From ten bags recorded on the real base on 2026-12-22. (low, high) is the
# range over the runs; a single number was reported as one.
REAL = {
    "pitch_peak_hz": (1.27, 1.27),
    "pitch_energy_0p5_2": (0.66, 0.84),
    "pitch_std_band_mrad": (3.3, 3.7),
    "pitch_std_full_mrad": (4.0, 5.2),
    "pitch_std_2s_min_mrad": (0.7, 0.7),
    "pitch_std_2s_max_mrad": (7.5, 7.5),
    "roll_std_band_mrad": (1.1, 1.1),
    "roll_std_full_mrad": (5.6, 7.3),
    "marker_heave_std_mm": (1.3, 1.7),
    "coherence_x_pitch": (0.55, 0.58),
    "coherence_z_pitch": (0.59, 0.82),
    "coherence_y_roll": (0.17, 0.21),
    "coherence_yaw_pitch": (0.24, 0.29),
    "hold_r2_50ms": (0.70, 0.76),
    "linear_r2_50ms": (0.86, 0.92),
    "hold_r2_100ms": (0.34, 0.37),
    "linear_r2_100ms": (0.70, 0.85),
}


def band(x, rate, low, high):
    sos = signal.butter(4, (low, high), "bandpass", fs=rate, output="sos")
    return signal.sosfiltfilt(sos, x - np.mean(x))


def _coherence(a, b, rate):
    hz, value = signal.coherence(a, b, fs=rate, nperseg=int(6 * rate))
    return float(np.mean(value[(hz >= 0.8) & (hz <= 2.5)]))


def predictability(x, rate, ahead, window=0.8, step=0.02):
    """R^2 of holding the newest value, and of a linear least-squares forecast
    from `window` seconds of history, scored on the second half."""
    stride = max(int(round(step * rate)), 1)
    x = np.asarray(x[::stride]) - np.mean(x)
    lead, taps = int(round(ahead / step)), int(round(window / step))
    rows = np.array([x[i - taps + 1:i + 1] for i in range(taps - 1, len(x) - lead)])
    target = x[taps - 1 + lead:]
    half = len(rows) // 2
    ridge = 1e-6 * np.trace(rows[:half].T @ rows[:half]) / taps * np.eye(taps)
    weights = np.linalg.solve(rows[:half].T @ rows[:half] + ridge, rows[:half].T @ target[:half])
    truth = target[half:]
    spread = np.mean((truth - truth.mean()) ** 2)

    def r2(guess):
        return float(1.0 - np.mean((truth - guess) ** 2) / spread)
    return r2(rows[half:, -1]), r2(rows[half:] @ weights)


def rocking(t, position, angles, marker_from_arm, rate=200.0):
    """`position` (N, 3) and `angles` (N, 3: roll pitch yaw) of the arm's base.

    `marker_from_arm` is the motion-capture body relative to the arm's base in
    chassis axes, so its heave can be compared with what was measured there.
    """
    from sim_joint_compensation.rocking import matrices
    grid = np.arange(t[0], t[-1], 1.0 / rate)
    x, y, z = (np.interp(grid, t, c) for c in np.asarray(position).T)
    roll, pitch, yaw = (np.interp(grid, t, c) for c in np.asarray(angles).T)
    marker = z + (matrices(roll, pitch, yaw) @ np.asarray(marker_from_arm))[:, 2]

    hz, power = signal.welch(pitch - pitch.mean(), fs=rate, nperseg=int(8 * rate),
                             nfft=int(64 * rate), detrend=False)
    inside = (hz > 0.5) & (hz < 4.0)
    whole = np.abs(np.fft.rfft(pitch - pitch.mean())) ** 2
    whole_hz = np.fft.rfftfreq(len(pitch), 1.0 / rate)
    size = int(2 * rate)
    pieces = [pitch[i:i + size].std() for i in range(0, len(pitch) - size + 1, size)]

    def acceleration(c):
        return np.gradient(np.gradient(signal.sosfiltfilt(
            signal.butter(4, 10.0, fs=rate, output="sos"), c), 1.0 / rate), 1.0 / rate)
    out = {
        "pitch_peak_hz": float(hz[inside][np.argmax(power[inside])]),
        "pitch_energy_0p5_2": float(whole[(whole_hz >= 0.5) & (whole_hz <= 2.0)].sum()
                                    / whole[1:].sum()),
        "pitch_std_band_mrad": 1e3 * band(pitch, rate, 0.5, 4.0).std(),
        "pitch_std_full_mrad": 1e3 * pitch.std(),
        "pitch_std_2s_min_mrad": 1e3 * min(pieces),
        "pitch_std_2s_max_mrad": 1e3 * max(pieces),
        "roll_std_band_mrad": 1e3 * band(roll, rate, 0.5, 4.0).std(),
        "roll_std_full_mrad": 1e3 * roll.std(),
        "marker_heave_std_mm": 1e3 * marker.std(),
        "arm_base_heave_std_mm": 1e3 * z.std(),
        "arm_base_marker_heave_correlation": float(np.corrcoef(z, marker)[0, 1]),
        "arm_base_x_std_mm": 1e3 * x.std(),
        "coherence_x_pitch": _coherence(acceleration(x), pitch, rate),
        "coherence_z_pitch": _coherence(acceleration(z), pitch, rate),
        "coherence_y_roll": _coherence(acceleration(y), roll, rate),
        "coherence_yaw_pitch": _coherence(np.gradient(yaw, 1.0 / rate), pitch, rate),
    }
    for ahead in (0.05, 0.10):
        key = "%dms" % round(1000 * ahead)
        out["hold_r2_" + key], out["linear_r2_" + key] = predictability(pitch, rate, ahead)
    return {k: float(v) for k, v in out.items()}


def turn_step(t, yaw, commanded, start, stop):
    """The yaw-rate step response: time to half, overshoot, ringing."""
    rate = 200.0
    grid = np.arange(t[0], t[-1], 1.0 / rate)
    speed = np.gradient(np.interp(grid, t, np.unwrap(yaw)), 1.0 / rate)
    speed = signal.sosfiltfilt(signal.butter(2, 8.0, fs=rate, output="sos"), speed)
    inside = (grid >= start) & (grid <= stop)
    grid, speed = grid[inside], speed[inside] / commanded
    ringing = speed[grid >= start + 1.5]
    hz, power = signal.periodogram(ringing - ringing.mean(), fs=rate, nfft=int(64 * rate))
    keep = (hz > 0.5) & (hz < 4.0)
    return {"time_to_half_s": float(grid[np.argmax(speed >= 0.5)] - start),
            "overshoot": float(speed[grid < start + 2.5].max()),
            "ring_hz": float(hz[keep][np.argmax(power[keep])])}
