"""Where a learned method plugs in.

A predictor sees the recent history of the base and the arm once per control
cycle and answers with a Prediction. It never touches ROS or a controller. To
add one, subclass Predictor and add it to PREDICTORS.
"""

import json

import numpy as np

from sim_joint_compensation.kinematics import rotation_log


class History:
    """The last `length` control cycles, newest at index 0."""

    def __init__(self, length):
        self.length = length
        self.clear()

    def clear(self):
        self.count = 0
        self.base = None                                 # the newest BaseSample
        self.position = np.zeros((self.length, 3))       # base, world, m
        self.velocity = np.zeros((self.length, 3))       # base, world, m/s
        self.angular_velocity = np.zeros((self.length, 3))   # base, world, rad/s
        self.q = np.zeros((self.length, 6))              # measured, rad

    def push(self, base, q):
        self.base = base
        for buffer, value in ((self.position, base.position),
                              (self.velocity, base.linear),
                              (self.angular_velocity, base.angular),
                              (self.q, q)):
            buffer[1:] = buffer[:-1].copy()
            buffer[0] = value
        self.count = min(self.count + 1, self.length)


class Prediction:
    def __init__(self, base_delta, joint_residual=None, valid=True):
        # World-frame translation (m) and rotation vector (rad) of the base
        # between its newest sample and `lead` seconds later.
        self.base_delta = np.asarray(base_delta, dtype=float)
        # Added to the joint target after the kinematics, rad.
        self.joint_residual = (np.zeros(6) if joint_residual is None
                               else np.asarray(joint_residual, dtype=float))
        self.valid = bool(valid and np.all(np.isfinite(self.base_delta))
                          and np.all(np.isfinite(self.joint_residual)))


class Predictor:
    window = 1              # history cycles needed

    def __init__(self, rate_hz, model_path=None):
        self.rate_hz = float(rate_hz)

    def reset(self, q_ref):
        """Called when compensation is enabled, with the held joint angles."""

    def step(self, history, lead):
        raise NotImplementedError


class Extrapolate(Predictor):
    """The base keeps its present velocity. No parameters; the baseline, and
    the fallback whenever another predictor is not valid."""

    def step(self, history, lead):
        return Prediction(lead * np.concatenate((history.velocity[0],
                                                 history.angular_velocity[0])))


class BaseForward(Predictor):
    """The Y-axis base forward model trained by
    docs/experiments/forward_model_y/train.py; other axes are extrapolated.

    Only history-only checkpoints are accepted. The `narx` ones also want the
    commands of the next 200 ms, which a real carriage does not announce.
    """

    AXIS = 1

    def __init__(self, rate_hz, model_path=None):
        super().__init__(rate_hz)
        with open(model_path) as stream:
            state = json.load(stream)
        if state.get("rate_hz") != self.rate_hz:
            raise ValueError("%s was trained at %s Hz, the node runs at %g Hz"
                             % (model_path, state.get("rate_hz"), self.rate_hz))
        if state["commands"] or state.get("arm", "none") != "none":
            raise ValueError("%s needs commands or arm features; only "
                             "history-only checkpoints are supported" % model_path)
        span = int(round(state["window_s"] * self.rate_hz))
        self.lags = np.unique(np.round(np.linspace(0, span, state["taps"])).astype(int))
        self.window = span + 1
        self.times = np.concatenate(([0.0], np.array(state["horizons"]) / self.rate_hz))
        self.layers = [(np.array(w), np.array(b)) for w, b in state["layers"]]
        self.x_mean, self.x_scale = (np.array(state["x_scaler"][k]) for k in ("mean", "scale"))
        self.y_mean, self.y_scale = (np.array(state["y_scaler"][k]) for k in ("mean", "scale"))
        self.fallback = Extrapolate(rate_hz)

    def _network(self, history):
        """Displacement and velocity at every horizon, in pairs."""
        y = history.position[:, self.AXIS]
        value = np.concatenate((y[self.lags[1:]] - y[0],
                                history.velocity[self.lags, self.AXIS]))
        value = (value - self.x_mean) / self.x_scale
        for index, (weight, bias) in enumerate(self.layers):
            value = value @ weight + bias
            if index < len(self.layers) - 1:
                value = np.tanh(value)
        return value * self.y_scale + self.y_mean

    def step(self, history, lead):
        prediction = self.fallback.step(history, lead)
        if history.count < self.window or not 0.0 <= lead <= self.times[-1]:
            prediction.valid = False
            return prediction
        outputs = self._network(history)
        travel = np.concatenate(([0.0], outputs[0::2]))
        speed = np.concatenate(([history.velocity[0, self.AXIS]], outputs[1::2]))
        # Cubic Hermite between the two horizons either side of the lead.
        i = min(max(int(np.searchsorted(self.times, lead)) - 1, 0), len(self.times) - 2)
        h = self.times[i + 1] - self.times[i]
        s = (lead - self.times[i]) / h
        delta = ((1 + 2 * s) * (1 - s) ** 2 * travel[i] + s * (1 - s) ** 2 * h * speed[i]
                 + s * s * (3 - 2 * s) * travel[i + 1] - s * s * (1 - s) * h * speed[i + 1])
        base_delta = prediction.base_delta.copy()
        base_delta[self.AXIS] = delta
        return Prediction(base_delta)


class Oscillator(Predictor):
    """Lets the chassis swing on: the base goes where the oscillator model that
    filtered its pose expects it. Needs `estimator: oscillator`."""

    def step(self, history, lead):
        base = history.base
        if base is None or base.ahead is None:
            return Prediction(np.zeros(6), valid=False)
        position, rotation = base.ahead(lead)
        return Prediction(np.concatenate((position - base.position,
                                          rotation_log(rotation @ base.rotation.T))))


PREDICTORS = {"extrapolate": Extrapolate, "base_forward": BaseForward, "oscillator": Oscillator}
