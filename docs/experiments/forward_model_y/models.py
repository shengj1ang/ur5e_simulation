#!/usr/bin/env python3
"""Every model that competes on the Y-axis forward-model task.

They all answer the same question - given what is known at sample k, what will
the base's y position increment and y velocity be h steps later - and they all
return the same 2 x len(horizons) block, so the scoring code does not know
which kind it is holding.

Two prediction tasks, and which models may enter each:

  history only    the base's own recent motion, nothing about the command.
                  constant velocity, linear AR, MLP (NAR).
  known command   the same, plus the commands already scheduled ahead.
                  linear ARX, both second-order variants, MLP (NARX).

The second-order model is the one already deployed: a velocity loop at 20.61 Hz
and damping 0.25, identified in docs/experiments/inertia_mapping_200hz and
integrated here with the same trapezoidal scheme the running controller uses, so
that "the existing maths model" means the arithmetic that actually ships and not
a re-derivation of it. It appears twice, because there are two honest ways to
ask it for a prediction and they measure different things:

  open loop   driven by the commands from the start of the run, never told what
              the base is doing. This is what the controller has.
  anchored    its state reset at every k from the measured velocity and the
              measured velocity's slope, then driven forward over the horizon.
              This is the fair comparison against the learned models, which
              also see the measurements.

Any window model can also be told the arm's configuration, through
`dataset.ARM_INPUTS`. That is a third axis of the comparison and not a fourth
task: the prediction question and the command visibility are unchanged, and the
variants carry the same name with a suffix (`_q` for the joint angles, `_phys`
for the feedforward's own quantities), so a pose-blind result and a pose-aware
one sit in the same table under names that say which is which.

Nothing here uses a deep-learning framework. The MLP is a few thousand
parameters; writing the gradients out keeps the experiment runnable with the
numpy that is already in the simulation VM, and makes the training loop
something that can be read.
"""

import numpy as np

import dataset

# The deployed gantry velocity loop, from sim_bringup/scripts/gantry_disturbance.py.
DEPLOYED_FREQUENCY = 20.61
DEPLOYED_DAMPING = 0.25


# --------------------------------------------------------------------------
# baselines that need no fitting
# --------------------------------------------------------------------------

class ConstantVelocity:
    """The base keeps doing what it is doing. The floor every model must beat."""

    name = "const_velocity"
    task = "history"
    trainable = False

    def __init__(self, horizons=dataset.HORIZONS, rate=dataset.RATE):
        self.horizons, self.rate = horizons, rate

    def predict(self, aligned, index):
        vy = aligned["vy"][np.asarray(index)]
        columns = []
        for h in self.horizons:
            columns.append(vy * h / self.rate)
            columns.append(vy)
        return np.column_stack(columns)


class Stationary:
    """The base is where it is and stops there. A sanity floor, not a rival."""

    name = "stationary"
    task = "history"
    trainable = False

    def __init__(self, horizons=dataset.HORIZONS, rate=dataset.RATE):
        self.horizons = horizons

    def predict(self, aligned, index):
        return np.zeros((len(np.asarray(index)), 2 * len(self.horizons)))


# --------------------------------------------------------------------------
# the second-order velocity loop
# --------------------------------------------------------------------------

# The rate the deployed filter is integrated at, whatever the analysis grid is.
#
# This is not a free choice. At a 50 Hz grid one step is 20 ms, and for the
# 20.61 Hz loop omega_n * step is then 2.59, where the trapezoidal scheme warps
# the resonance badly - the grid's Nyquist, 25 Hz, is barely above the
# resonance itself. The shipped controller does not take steps that large. So
# the filter is sub-stepped to at least this rate and sampled onto whatever
# grid the rest of the experiment uses, which keeps this baseline the
# arithmetic that actually ships instead of a coarse-grid caricature of it.
FILTER_RATE = 200.0


def filter_substeps(step, rate=FILTER_RATE):
    """How many inner steps one grid step of `step` seconds needs."""
    return max(1, int(np.ceil(step * rate - 1e-9)))


def trapezoidal_step(output, rate_of_output, previous_input, new_input,
                     omega, damping, step):
    """One step of the deployed second-order filter, vectorised over samples.

    Transcribed from BaseResponse.__call__ in
    sim/sim_bringup/scripts/gantry_disturbance.py, which integrates the output
    and its rate trapezoidally so that a varying time step stays meaningful and
    the filter adds no delay of its own.
    """
    half = 0.5 * step
    stiffness = half * omega * omega
    decay = 2.0 * half * damping * omega
    determinant = 1.0 + decay + half * stiffness
    first = output + half * rate_of_output
    second = (-stiffness * output + (1.0 - decay) * rate_of_output
              + stiffness * (previous_input + new_input))
    return (((1.0 + decay) * first + half * second) / determinant,
            (-stiffness * first + second) / determinant)


def simulate(command, omega, damping, step, gain=1.0, delay=0.0, substeps=None):
    """The whole run's velocity response to the whole run's command.

    `delay` is in samples and may be fractional; it is applied by resampling
    the command, which is what a transport delay does to a held command.

    The filter advances `substeps` times per grid step, so that the grid can be
    coarser than the filter without changing what the filter is.

    Within a grid step the command is HELD at the value that started the step,
    because that is what the axis receives: the controller keeps the last
    command until the next one arrives. The deployed BaseResponse averages the
    previous and the new input over each of its own ticks, but its ticks are
    far shorter than a command interval, so almost every one of them sees two
    equal inputs - a hold - and this is the same arithmetic at a coarser grid.
    Interpolating linearly between grid samples instead turns the staircase
    into ramps and moves the command half a grid step early: negligible at
    200 Hz, 10 ms at 50 Hz. Measured over the 143-run 50 Hz pose collection
    with the deployed parameters, open-loop velocity RMSE was 0.00782 m/s
    interpolated and 0.00675 m/s held.
    """
    if delay:
        positions = np.arange(len(command)) - delay
        command = np.interp(positions, np.arange(len(command)), command,
                            left=command[0], right=command[-1])
    driven = gain * command
    out = np.zeros(len(driven))
    rate = 0.0
    value = 0.0
    substeps = filter_substeps(step) if substeps is None else substeps
    inner = step / substeps
    for k in range(1, len(driven)):
        held = driven[k - 1]
        for _ in range(substeps):
            value, rate = trapezoidal_step(value, rate, held, held,
                                           omega, damping, inner)
        out[k] = value
    return out


class SecondOrderOpenLoop:
    """Command in, velocity out, never corrected by a measurement."""

    task = "command"
    trainable = False

    def __init__(self, frequency=DEPLOYED_FREQUENCY, damping=DEPLOYED_DAMPING,
                 gain=1.0, delay=0.0, horizons=dataset.HORIZONS,
                 rate=dataset.RATE, name="second_order_open_loop"):
        self.frequency, self.damping = frequency, damping
        self.gain, self.delay = gain, delay
        self.horizons, self.rate, self.name = horizons, rate, name

    @property
    def omega(self):
        return 2.0 * np.pi * self.frequency

    def velocity(self, aligned):
        return simulate(aligned["u"], self.omega, self.damping, 1.0 / self.rate,
                        self.gain, self.delay)

    def predict(self, aligned, index):
        index = np.asarray(index)
        v = self.velocity(aligned)
        step = 1.0 / self.rate
        # Position increment is the trapezoidal integral of the predicted
        # velocity from k to k+h, started from the measured position, so the
        # two outputs come from one consistent trajectory.
        cumulative = np.concatenate(([0.0], np.cumsum(0.5 * step * (v[1:] + v[:-1]))))
        columns = []
        for h in self.horizons:
            columns.append(cumulative[index + h] - cumulative[index])
            columns.append(v[index + h])
        return np.column_stack(columns)


class SecondOrderAnchored(SecondOrderOpenLoop):
    """The same filter, re-initialised at every k from the measurement."""

    def __init__(self, *args, **kwargs):
        kwargs.setdefault("name", "second_order_anchored")
        super().__init__(*args, **kwargs)

    def predict(self, aligned, index):
        index = np.asarray(index)
        u, vy = aligned["u"], aligned["vy"]
        step = 1.0 / self.rate
        # The filter's state is its output and the output's rate. Both are
        # taken from the measurement, the rate by a causal second-order
        # backward difference so that no future sample is used.
        value = vy[index].astype(float)
        rate = (3.0 * vy[index] - 4.0 * vy[index - 1] + vy[index - 2]) / (2.0 * step)
        shift = self.delay
        driven = (self.gain * np.interp(np.arange(len(u)) - shift,
                                        np.arange(len(u)), u,
                                        left=u[0], right=u[-1])
                  if shift else self.gain * u)
        travel = np.zeros(len(index))
        wanted = {h: slot for slot, h in enumerate(self.horizons)}
        columns = [None] * (2 * len(self.horizons))
        substeps = filter_substeps(step)
        inner = step / substeps
        for h in range(1, max(self.horizons) + 1):
            held = driven[index + h - 1]
            for _ in range(substeps):
                previous = value
                value, rate = trapezoidal_step(value, rate, held, held,
                                               self.omega, self.damping, inner)
                travel = travel + 0.5 * inner * (previous + value)
            if h in wanted:
                columns[2 * wanted[h]] = travel.copy()
                columns[2 * wanted[h] + 1] = value.copy()
        return np.column_stack(columns)


PARAMETER_NAMES = ("gain", "frequency", "damping", "delay")
PARAMETER_BOUNDS = ((0.2, 3.0), (1.0, 90.0), (0.02, 3.0), (-4.0, 10.0))


def refit_second_order(runs, rate=dataset.RATE, anchored=False, report=None,
                       free=PARAMETER_NAMES, name=None):
    """Re-identify the velocity loop from the data, over whole training runs.

    The objective is the open-loop velocity error, which is the
    system-identification question rather than the horizon-by-horizon one, so
    the refit stands for "the same model form, calibrated on this data" and not
    for a model tuned against the scoring metric.

    `free` chooses which of gain, frequency, damping and delay may move; the
    rest stay at the deployed values. Fitting the delay alone is the useful
    special case. The command record and the ground-truth record are both on
    /clock, but the command is logged when it is published while the controller
    picks it up on its next update and Gazebo then integrates it, so the offset
    between the two records is a few milliseconds and is not known a priori.
    Four milliseconds is only 1.4 degrees of phase at 1 Hz, and it is
    indistinguishable from a slightly different damping unless it is given its
    own parameter. Letting it move on its own says how much of any
    disagreement with the deployed fit is alignment rather than dynamics.
    """
    from scipy.optimize import minimize

    pieces = [(run["u"], run["vy"]) for run in runs
              if np.max(np.abs(run["u"])) > 1e-9]
    assert pieces, "nothing moved in these runs"
    step = 1.0 / rate
    deployed = dict(gain=1.0, frequency=DEPLOYED_FREQUENCY,
                    damping=DEPLOYED_DAMPING, delay=0.0)
    free = tuple(free)
    assert set(free) <= set(PARAMETER_NAMES), free

    def expand(values):
        full = dict(deployed)
        full.update(zip(free, values))
        return full

    def cost(values):
        full = expand(values)
        for key, (low, high) in zip(PARAMETER_NAMES, PARAMETER_BOUNDS):
            if not low <= full[key] <= high:
                return 1e6
        omega = 2.0 * np.pi * full["frequency"]
        total, count = 0.0, 0
        for command, measured in pieces:
            predicted = simulate(command, omega, full["damping"], step,
                                 full["gain"], full["delay"])
            total += float(np.sum((predicted - measured) ** 2))
            count += len(measured)
        return np.sqrt(total / count)

    start = np.array([deployed[key] for key in free])
    result = minimize(cost, start, method="Nelder-Mead",
                      options=dict(xatol=1e-4, fatol=1e-9, maxiter=4000))
    full = expand(result.x)
    if report is not None:
        report.update({key: float(full[key]) for key in PARAMETER_NAMES})
        report.update(free=list(free), frequency_hz=float(full["frequency"]),
                      delay_samples=float(full["delay"]),
                      delay_ms=float(1000.0 * full["delay"] / rate),
                      velocity_rmse=float(result.fun),
                      deployed_velocity_rmse=float(cost(start * 0 + np.array(
                          [deployed[key] for key in free]))),
                      iterations=int(result.nit), success=bool(result.success))
    kind = SecondOrderAnchored if anchored else SecondOrderOpenLoop
    if name is None:
        name = "second_order_refit" + ("_anchored" if anchored else "")
    return kind(frequency=full["frequency"], damping=full["damping"],
                gain=full["gain"], delay=full["delay"], rate=rate, name=name)


# --------------------------------------------------------------------------
# models that read the feature window
# --------------------------------------------------------------------------

class WindowModel:
    """Shared plumbing: build the same features at fit time and predict time."""

    trainable = True

    # What each arm input adds to a model's name. The pose-blind variant keeps
    # the bare name, so a table from a single-pose collection and the first
    # column of a pose table are the same model under the same label.
    ARM_SUFFIX = dict(none="", joints="_q", joints_live="_qlive",
                      physical="_phys")

    def __init__(self, window=dataset.DEFAULT_WINDOW, taps=dataset.DEFAULT_TAPS,
                 horizons=dataset.HORIZONS, commands=True, rate=dataset.RATE,
                 arm="none"):
        self.window, self.taps = window, taps
        self.horizons, self.commands, self.rate = horizons, commands, rate
        self.arm = arm
        self.task = "command" if commands else "history"

    def arm_suffix(self):
        assert self.arm in self.ARM_SUFFIX, "unknown arm input %r" % (self.arm,)
        return self.ARM_SUFFIX[self.arm]

    def features(self, aligned, index):
        return dataset.features(aligned, index, self.window, self.taps,
                                self.horizons, self.commands, self.rate,
                                self.arm)[0]

    def settings(self):
        return dict(window_s=self.window, taps=self.taps,
                    commands=self.commands, arm=self.arm,
                    horizons=list(self.horizons))


class Linear(WindowModel):
    """Ridge least squares on the same window. AR without commands, ARX with."""

    def __init__(self, *args, penalty=1e-6, **kwargs):
        super().__init__(*args, **kwargs)
        self.penalty = penalty
        self.name = ("linear_arx" if self.commands else "linear_ar") + self.arm_suffix()
        self.weights = None

    def fit(self, x, y):
        self.x_scaler = dataset.Scaler(x)
        self.y_scaler = dataset.Scaler(y)
        design = np.column_stack((self.x_scaler(x), np.ones(len(x))))
        gram = design.T @ design
        gram[np.diag_indices_from(gram)] += self.penalty * len(x)
        self.weights = np.linalg.solve(gram, design.T @ self.y_scaler(y))
        return self

    def apply(self, x):
        design = np.column_stack((self.x_scaler(x), np.ones(len(x))))
        return self.y_scaler.invert(design @ self.weights)

    def predict(self, aligned, index):
        return self.apply(self.features(aligned, index))

    def state(self):
        return dict(weights=self.weights.tolist(), penalty=self.penalty,
                    x_scaler=self.x_scaler.state(), y_scaler=self.y_scaler.state(),
                    **self.settings())


class MLP(WindowModel):
    """A small fully connected network, trained with Adam, written out longhand.

    The loss is the mean squared error on *standardised* targets, which is the
    only sensible way to add a position increment in metres to a velocity in
    metres per second: every target contributes in units of its own training
    standard deviation, so no horizon and neither quantity is implicitly
    weighted above the others. The error tables undo the standardisation and
    report millimetres and metres per second.
    """

    def __init__(self, *args, hidden=(64, 64), seed=0, **kwargs):
        super().__init__(*args, **kwargs)
        self.hidden, self.seed = tuple(hidden), seed
        self.name = ("mlp_narx" if self.commands else "mlp_nar") + self.arm_suffix()
        self.layers = None
        self.history = []

    def _initialise(self, inputs, outputs):
        random = np.random.RandomState(self.seed)
        widths = (inputs,) + self.hidden + (outputs,)
        self.layers = []
        for a, b in zip(widths[:-1], widths[1:]):
            # Xavier, which is the right scale for tanh units.
            limit = np.sqrt(6.0 / (a + b))
            self.layers.append([random.uniform(-limit, limit, (a, b)),
                                np.zeros(b)])

    def _forward(self, x):
        activations = [x]
        for index, (weight, bias) in enumerate(self.layers):
            z = activations[-1] @ weight + bias
            activations.append(z if index == len(self.layers) - 1 else np.tanh(z))
        return activations

    def apply(self, x):
        return self.y_scaler.invert(self._forward(self.x_scaler(x))[-1])

    def predict(self, aligned, index):
        return self.apply(self.features(aligned, index))

    def fit(self, x, y, validation=None, epochs=200, batch=256, learning_rate=1e-3,
            patience=25, weight_decay=0.0, verbose=True):
        self.x_scaler = dataset.Scaler(x)
        self.y_scaler = dataset.Scaler(y)
        inputs, targets = self.x_scaler(x), self.y_scaler(y)
        if validation is not None:
            validation = (self.x_scaler(validation[0]), self.y_scaler(validation[1]))
        self._initialise(inputs.shape[1], targets.shape[1])

        moment = [[np.zeros_like(w), np.zeros_like(b)] for w, b in self.layers]
        velocity = [[np.zeros_like(w), np.zeros_like(b)] for w, b in self.layers]
        beta1, beta2, epsilon = 0.9, 0.999, 1e-8
        random = np.random.RandomState(self.seed + 1)
        step = 0
        best = (np.inf, None, -1)
        self.history = []

        for epoch in range(epochs):
            order = random.permutation(len(inputs))
            for begin in range(0, len(order), batch):
                rows = order[begin:begin + batch]
                activations = self._forward(inputs[rows])
                error = (activations[-1] - targets[rows]) * (2.0 / len(rows))
                step += 1
                for layer in reversed(range(len(self.layers))):
                    weight, _ = self.layers[layer]
                    gradients = [activations[layer].T @ error, error.sum(axis=0)]
                    if layer:
                        error = (error @ weight.T) * (1.0 - activations[layer] ** 2)
                    for slot, gradient in enumerate(gradients):
                        if weight_decay and slot == 0:
                            gradient = gradient + weight_decay * self.layers[layer][slot]
                        moment[layer][slot] = (beta1 * moment[layer][slot]
                                               + (1 - beta1) * gradient)
                        velocity[layer][slot] = (beta2 * velocity[layer][slot]
                                                 + (1 - beta2) * gradient ** 2)
                        corrected = moment[layer][slot] / (1 - beta1 ** step)
                        scaled = velocity[layer][slot] / (1 - beta2 ** step)
                        self.layers[layer][slot] -= (learning_rate * corrected
                                                     / (np.sqrt(scaled) + epsilon))

            train_loss = float(np.mean((self._forward(inputs)[-1] - targets) ** 2))
            entry = dict(epoch=epoch + 1, train_loss=train_loss)
            if validation is not None:
                entry["val_loss"] = float(np.mean(
                    (self._forward(validation[0])[-1] - validation[1]) ** 2))
                if entry["val_loss"] < best[0]:
                    best = (entry["val_loss"],
                            [[w.copy(), b.copy()] for w, b in self.layers],
                            epoch + 1)
            self.history.append(entry)
            if verbose and (epoch % 10 == 0 or epoch == epochs - 1):
                print("    epoch %4d  train %.6f%s" % (
                    epoch + 1, train_loss,
                    "  val %.6f" % entry["val_loss"] if validation is not None else ""))
            if validation is not None and epoch + 1 - best[2] >= patience:
                if verbose:
                    print("    no validation improvement for %d epochs, stopping"
                          % patience)
                break

        self.checkpoint = best[2] if best[1] is not None else len(self.history)
        if best[1] is not None:
            self.layers = best[1]
        return self

    def parameters(self):
        return int(sum(w.size + b.size for w, b in self.layers))

    def state(self):
        return dict(hidden=list(self.hidden), seed=self.seed,
                    parameters=self.parameters(), checkpoint=self.checkpoint,
                    layers=[[w.tolist(), b.tolist()] for w, b in self.layers],
                    x_scaler=self.x_scaler.state(), y_scaler=self.y_scaler.state(),
                    **self.settings())
