"""A motion-capture relay as imperfect as the real one. No ROS; m, rad, s.

What it gets wrong, on purpose:
  * a fixed delay, jitter on top, and now and then several frames at once;
  * the stamp is when a frame is published, not when it was taken;
  * pose noise;
  * twist from the difference of two neighbouring frames, over the time between
    their arrivals. This is what makes the twist so noisy.
"""

from collections import deque

import numpy as np

from sim_joint_compensation.kinematics import rotation_exp, rotation_log


class Relay:
    def __init__(self, settings, seed=0):
        self.delay = float(settings["delay_s"])
        self.jitter = float(settings["jitter_s"])
        self.burst_chance = float(settings["burst_chance"])
        self.burst_frames = int(settings["burst_frames"])
        self.position_noise = float(settings["position_noise_m"])
        self.angle_noise = float(settings["angle_noise_rad"])
        self.min_interval = float(settings["min_interval_s"])
        # The frame reported: a chassis frame that carries base_link at
        # `mount_xyz_m` and `mount_rpy_rad` (intrinsic Z-Y-X). Zeros: base_link.
        roll, pitch, yaw = settings["mount_rpy_rad"]
        turn = (rotation_exp([0, 0, yaw]) @ rotation_exp([0, pitch, 0]) @ rotation_exp([roll, 0, 0]))
        self.unmount = turn.T
        self.mount_offset = np.array(settings["mount_xyz_m"], dtype=float)
        self.random = np.random.RandomState(seed)
        self.queue = deque()
        self.held = 0
        self.release = 0.0
        self.last = None

    def push(self, taken, position, rotation):
        """A true pose of base_link in world, taken at `taken`."""
        rotation = rotation @ self.unmount
        position = np.asarray(position) - rotation @ self.mount_offset
        position = position + self.position_noise * self.random.standard_normal(3)
        rotation = rotation_exp(self.angle_noise * self.random.standard_normal(3)) @ rotation
        due = taken + self.delay + self.jitter * abs(self.random.standard_normal())
        if self.held == 0 and self.random.uniform() < self.burst_chance:
            self.held = self.burst_frames
        if self.held > 0:                       # wait for the last of the burst
            self.held -= 1
            due += self.held * 0.005
        self.release = max(self.release, due)   # frames never overtake
        self.queue.append((self.release, position, rotation))

    def next_due(self):
        return self.queue[0][0] if self.queue else None

    def pop(self, now):
        """The frames that have arrived by `now`, as (stamp, position, rotation,
        linear, angular), all in world."""
        out = []
        while self.queue and self.queue[0][0] <= now:
            _, position, rotation = self.queue.popleft()
            linear = angular = np.zeros(3)
            if self.last is not None:
                dt = max(now - self.last[0], self.min_interval)
                linear = (position - self.last[1]) / dt
                angular = rotation_log(rotation @ self.last[2].T) / dt
            self.last = (now, position, rotation)
            out.append((now, position, rotation, linear, angular))
        return out
