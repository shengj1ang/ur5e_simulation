"""The guard's decisions. No ROS here."""

import numpy as np


class Fault(Exception):
    pass


class VelocityGuard:
    def __init__(self, chain, settings):
        self.chain = chain
        self.command_timeout = float(settings["command_timeout_s"])
        self.joint_timeout = float(settings["joint_state_timeout_s"])
        self.max_linear = float(settings["max_linear_speed"])
        self.max_angular = float(settings["max_angular_speed"])
        self.max_joint_speed = float(settings["max_joint_speed"])
        self.q_min = np.array(settings["joint_min"], dtype=float)
        self.q_max = np.array(settings["joint_max"], dtype=float)
        self.slowdown = float(settings["limit_slowdown_s"])
        if self.q_min.shape != (6,) or self.q_max.shape != (6,) or np.any(self.q_min >= self.q_max):
            raise ValueError("joint_min and joint_max need six values each, min below max")
        if min(self.command_timeout, self.joint_timeout, self.max_linear, self.max_angular,
               self.max_joint_speed, self.slowdown) <= 0:
            raise ValueError("timeouts and speed limits must be positive")

    def filter(self, twist, command_age, q, joint_age):
        """The twist to pass on. Limits shrink the whole twist, so its direction
        is kept. Raises Fault when the arm should stop instead."""
        if command_age > self.command_timeout:
            raise Fault("no velocity command for %.2f s" % command_age)
        if joint_age > self.joint_timeout:
            raise Fault("no joint state for %.2f s" % joint_age)
        twist, q = np.asarray(twist, dtype=float), np.asarray(q, dtype=float)
        if not np.all(np.isfinite(twist)):
            raise Fault("velocity command is not finite")
        outside = np.flatnonzero((q < self.q_min) | (q > self.q_max) | ~np.isfinite(q))
        if outside.size:
            raise Fault("joint %d at %.3f rad is outside its limits" % (outside[0], q[outside[0]]))

        scale = min(1.0,
                    self.max_linear / max(np.linalg.norm(twist[:3]), 1e-9),
                    self.max_angular / max(np.linalg.norm(twist[3:]), 1e-9))
        # The joint speeds the controller will ask for: it inverts the same
        # Jacobian without damping, so near a singularity these grow large.
        jacobian = self.chain.solve(q)[2]
        speed = np.linalg.pinv(jacobian, rcond=1e-5) @ twist
        # A joint may approach its limit no faster than would take it there in
        # `slowdown` seconds. Moving away from the limit is not restricted.
        room = np.where(speed > 0, self.q_max - q, q - self.q_min) / self.slowdown
        allowed = np.minimum(self.max_joint_speed, room)
        scale = min(scale, float(np.min(allowed / np.maximum(np.abs(speed), 1e-9))))
        return scale * twist, scale
