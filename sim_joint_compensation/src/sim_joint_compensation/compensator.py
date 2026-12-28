"""Hold the tool still in world by moving joint targets. No ROS in here."""

import numpy as np

from sim_joint_compensation.kinematics import rotation_exp, rotation_log
from sim_joint_compensation.predictors import Extrapolate, History


class Fault(Exception):
    """Compensation has to stop; the arm keeps its last joint target."""


class BaseSample:
    """Pose and twist of the arm's base, all in world."""

    def __init__(self, stamp, position, rotation, linear, angular):
        self.stamp = float(stamp)
        self.position = np.asarray(position, dtype=float)
        self.rotation = np.asarray(rotation, dtype=float)
        self.linear = np.asarray(linear, dtype=float)
        self.angular = np.asarray(angular, dtype=float)


class JointCompensator:
    def __init__(self, chain, predictor, settings):
        self.chain = chain
        self.predictor = predictor
        self.fallback = Extrapolate(predictor.rate_hz)
        self.history = History(predictor.window)
        self.period = 1.0 / predictor.rate_hz
        self.lead = float(settings["lead_s"])
        self.stale = float(settings["stale_s"])
        self.joint_min = np.array(settings["joint_min"], dtype=float)
        self.joint_max = np.array(settings["joint_max"], dtype=float)
        self.max_speed = float(settings["max_joint_speed"])
        self.max_residual = float(settings["max_joint_residual"])
        self.max_following_error = float(settings["max_following_error"])
        self.max_servo_offset = float(settings["max_servo_offset"])
        self.max_base_acceleration = float(settings["max_base_acceleration"])
        self.sigma_min = float(settings["sigma_min"])
        self.max_damping = float(settings["max_damping"])
        self.active = False
        self.fallbacks = 0

    def observe(self, base, q):
        """Feed every cycle, enabled or not, so the window is already full."""
        self.history.push(base, q)

    def enable(self, base, q_measured, q_commanded):
        """Latch the tool's present world pose as the target.

        `q_commanded` is what the trajectory controller is holding. A servo
        without integral action sits a little below its command, so the offset
        between the two is kept: starting from the measurement instead would
        lower the command by the sag and drop the arm by it a second time.
        """
        q_measured = np.array(q_measured, dtype=float)
        offset = np.asarray(q_commanded, dtype=float) - q_measured
        if np.max(np.abs(offset)) > self.max_servo_offset:
            raise Fault("commanded and measured joints differ by %.4f rad; is the arm still moving?"
                        % np.max(np.abs(offset)))
        if np.any(q_commanded < self.joint_min) or np.any(q_commanded > self.joint_max):
            raise Fault("the arm is outside joint_min/joint_max")
        rotation, position, jacobian = self.chain.solve(q_measured)
        if np.linalg.svd(jacobian, compute_uv=False)[-1] < self.sigma_min:
            raise Fault("the arm is too close to a singularity to hold the tool")
        self.target_rotation = base.rotation @ rotation
        self.target_position = base.position + base.rotation @ position
        self.servo_offset = offset
        self.q = q_measured.copy()              # nominal, before the residual
        self.residual = np.zeros(6)
        self.predictor.reset(q_measured.copy())
        self.fallbacks = 0
        self.active = True

    def disable(self):
        self.active = False

    def step(self, now, base, q_measured, q_stamp):
        """The joint command for this cycle. Raises Fault when it must stop."""
        for name, stamp in (("base", base.stamp), ("joint", q_stamp)):
            if not -self.period <= now - stamp <= self.stale:
                raise Fault("%s state is %.3f s old" % (name, now - stamp))
        following = np.max(np.abs(self.q + self.residual - q_measured))
        if following > self.max_following_error:
            raise Fault("a joint is %.3f rad away from its target" % following)

        # From the base sample's own time to when the arm will be there.
        lead = now - base.stamp + self.lead
        prediction = self._predict(lead)
        delta = prediction.base_delta
        base_rotation = rotation_exp(delta[3:]) @ base.rotation
        base_position = base.position + delta[:3]

        # One damped Newton step from the last target.
        rotation, position, jacobian = self.chain.solve(self.q)
        error = np.concatenate((
            base_rotation.T @ (self.target_position - base_position) - position,
            rotation_log(base_rotation.T @ self.target_rotation @ rotation.T)))
        u, sigma, vt = np.linalg.svd(jacobian)
        damping = 0.0
        if sigma[-1] < self.sigma_min:
            damping = self.max_damping * (1.0 - (sigma[-1] / self.sigma_min) ** 2)
        wanted = self.q + vt.T @ (sigma / (sigma ** 2 + damping ** 2) * (u.T @ error))

        residual = np.clip(prediction.joint_residual, -self.max_residual, self.max_residual)
        last = self.q + self.residual
        move = wanted + residual - last
        # Scale the whole step, so a limited move still points the right way.
        fastest = np.max(np.abs(move))
        limit = self.max_speed * self.period
        if fastest > limit:
            move *= limit / fastest
        command = np.clip(last + move + self.servo_offset, self.joint_min, self.joint_max)
        self.residual = residual
        self.q = command - self.servo_offset - residual
        return command

    def _predict(self, lead):
        extrapolated = self.fallback.step(self.history, lead)
        prediction = self.predictor.step(self.history, lead)
        # No base accelerating within its limit can be further than this from
        # where its present velocity would have taken it.
        reach = 0.5 * self.max_base_acceleration * lead ** 2
        if prediction.valid and np.linalg.norm(
                prediction.base_delta[:3] - extrapolated.base_delta[:3]) <= reach:
            return prediction
        self.fallbacks += 1
        return extrapolated
