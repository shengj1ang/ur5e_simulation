#!/usr/bin/env python3
"""Identify the explicit gantry model and score it beside the fitted and learned ones.

Stage 4 of ../../FORWARD_MODEL.zh-CN.md: the same held-out runs, scored for the
explicit route, the learned route and explicit-plus-residual.

What is taken from the description and what is identified here is kept apart on
purpose, because the whole point of the explicit route is that most of it is not
fitted:

  from the URDF      the moving mass of the Y axis, the axis' force limit, and
                     that no joint on the path carries damping or friction
  from the data      the resonance of the measured link on the carriage, and the
                     transport delay from publishing a command to the motor
                     acting on it - two numbers, identified on the training runs
                     only, against open-loop velocity error over whole runs

The objective for the identification is velocity error, which is the
system-identification question, and *not* the acceleration RMSE the models are
then compared on. Fitting on the scoring metric would make the comparison with
the learned residual meaningless, since that is what the learned residual
optimises.

Three checks go with it, each one a prediction the description makes that the
data can refuse:

  * **Damping.** Let the damping ratio move as a third free parameter. The
    description says it should come out at zero.
  * **Friction.** Coulomb friction would make the gain depend on the amplitude.
    Every tone in the catalogue was driven at two amplitudes, so the gains can
    be compared directly.
  * **Saturation.** The force limit says where the axis stops following its
    command. The largest force the catalogue demands is reported against it.

Usage:

    python3 train_dynamics.py RAW OUT --urdf expanded.urdf \
        [--pose init] [--learned results/acceleration_v2/model_accel_timed.json]

`expanded.urdf` is the shipped description, expanded:

    rosrun xacro xacro $(rospack find sim_description)/urdf/xacro/main.xacro \
        > expanded.urdf
"""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

import dataset
import dynamics
import models
from acceleration_model import RATE, SPAN, TAPS, features
from dynamics_feedforward import (OUTPUT_LOW_PASS_HZ, DynamicsResponse,
                                  trapezoidal_filter)
from inference import LinearModel   # noqa: F401  (the residual's online reader)
from train import phasor
from train_acceleration import (DT, LOW_PASS_HZ, fit_filtered_baseline, objective_data,
                                shift_filtered, write_csv)

AXIS_JOINT = "y_joint"
MEASURED_LINK = "base_link"
# The fixed joint between the carriage and the link the ground truth reports.
# Everything past it is what could still be riding on the solver's constraint at
# the resonance; `base_link` alone is the least it can be.
MEASURED_JOINT = "associate_joint"
STRIDE = 4          # every fourth sample for fitting, as train_acceleration.py uses
PENALTIES = (1e-5, 3e-4, 1e-2, 0.10)


# ----------------------------------------------------------------------
# the description's side
# ----------------------------------------------------------------------

def from_urdf(path, pose_name, srdf, gravity=dynamics.GRAVITY):
    """Moving mass, force limit and load-mass bounds for the Y axis."""
    model = dynamics.Model.from_urdf(path, gravity=gravity)
    pose = dynamics.srdf_pose(srdf, pose_name) if pose_name != "zero" else {}
    q = model.configuration(pose)
    block = model.gantry_inertia(q)
    slot = dynamics.GANTRY_JOINTS.index(AXIS_JOINT)
    carried = model.carried_mass(AXIS_JOINT)
    # A pure translation's inertia is the carried mass: the first thing the
    # rigid-body code has to get right, and it is checked here on the real
    # description rather than only in the unit tests.
    assert abs(block[slot, slot] - carried) < 1e-6 * max(1.0, carried), (
        "the Y axis' mass matrix entry and its carried mass disagree: %.6f vs %.6f"
        % (block[slot, slot], carried))
    return dict(
        moving_mass=float(carried),
        force_limit=float(model.joints[AXIS_JOINT].effort),
        load_mass_bounds=[float(model.links[MEASURED_LINK].mass),
                          float(model.carried_mass(MEASURED_JOINT))],
        gantry_matrix=block.tolist(),
        gravity_on_axis=float(model.gravity_torque(q)[model.index[AXIS_JOINT]]),
        cross_terms={name: float(block[slot, other])
                     for other, name in enumerate(dynamics.GANTRY_JOINTS)
                     if other != slot},
        urdf=str(path), pose=pose_name)


# ----------------------------------------------------------------------
# the data's side
# ----------------------------------------------------------------------

def measured_velocity(root, run, timeline):
    """The base's Y velocity on the example's own grid, interpolated.

    objective_data derives its label from the same interpolation; the held
    version it keeps for the model's *input* is up to one sample old, which is
    half a sample of bias in a fit whose other parameter is a delay.
    """
    _, base = dataset.read_csv(Path(root) / "runs" / run["run"] / "base.csv")
    stamps = np.round(run["command_start"] + timeline, 8)
    return np.interp(stamps, base[:, 0], base[:, 9])


def velocity_cost(pieces, frequency, damping, delay):
    """Pooled RMS open-loop velocity error over whole runs.

    The same filter the shipped node integrates, run as one IIR pass so that a
    Nelder-Mead over forty-three whole runs finishes in seconds.
    """
    omega = 2.0 * np.pi * frequency
    total, count = 0.0, 0
    for command, measured in pieces:
        predicted = trapezoidal_filter(command, omega, damping, DT, delay)
        total += float(np.sum((predicted - measured) ** 2))
        count += len(measured)
    return float(np.sqrt(total / count))


def identify(pieces, free=("frequency", "delay"), start=None):
    """Nelder-Mead on the pooled velocity error, with damping fixed at zero."""
    fixed = dict(frequency=models.DEPLOYED_FREQUENCY, damping=0.0, delay=0.0)
    free = tuple(free)

    def expand(values):
        full = dict(fixed)
        full.update(zip(free, values))
        return full

    def cost(values):
        full = expand(values)
        if not 1.0 <= full["frequency"] <= 90.0 or not -0.5 <= full["damping"] <= 0.95:
            return 1e6
        if not -4.0 <= full["delay"] <= 10.0:
            return 1e6
        return velocity_cost(pieces, full["frequency"], full["damping"], full["delay"])

    begin = np.array([fixed[key] for key in free] if start is None else start, dtype=float)
    result = minimize(cost, begin, method="Nelder-Mead",
                      options=dict(xatol=1e-5, fatol=1e-10, maxiter=4000))
    full = expand(result.x)
    full.update(velocity_rmse=float(result.fun), free=list(free),
                iterations=int(result.nit), success=bool(result.success),
                delay_ms=float(1000.0 * full["delay"] / RATE))
    return full


def tone_response(examples, model, splits=("train", "val", "test")):
    """Gain and phase from command to base velocity, tone by tone, model by model."""
    rows = []
    for example in examples:
        run = example["run"]
        if run["family"] != "single" or run["split"] not in splits:
            continue
        frequency = run["parameters"]["frequency"]
        t = example["aligned"]["t"]
        inside = (t >= 1.5) & (t <= t[-1] - 2.6)
        if inside.sum() < 400:
            continue
        command = phasor(t[inside], example["aligned"]["u"][inside], frequency)
        if abs(command) < 1e-4:
            continue
        measured = phasor(t[inside], example["velocity"][inside], frequency) / command
        omega = 2.0 * np.pi * frequency
        s = 1j * omega
        deployed_omega = 2.0 * np.pi * models.DEPLOYED_FREQUENCY
        deployed = deployed_omega ** 2 / (s * s + 2 * models.DEPLOYED_DAMPING
                                          * deployed_omega * s + deployed_omega ** 2)
        explicit = (model.omega ** 2 / (s * s + 2 * model.damping * model.omega * s
                                        + model.omega ** 2)) * np.exp(-s * model.delay * DT)
        rows.append(dict(
            run=run["run"], split=run["split"], frequency_hz=frequency,
            command_peak=float(abs(command)),
            measured_gain=float(abs(measured)),
            measured_phase_deg=float(np.degrees(np.angle(measured))),
            deployed_gain=float(abs(deployed)),
            deployed_phase_deg=float(np.degrees(np.angle(deployed))),
            dynamics_gain=float(abs(explicit)),
            dynamics_phase_deg=float(np.degrees(np.angle(explicit)))))
    return sorted(rows, key=lambda row: (row["frequency_hz"], row["command_peak"]))


def gain_only_family(rows, pieces, damping_values=np.arange(0.0, 0.45, 0.05)):
    """Why the steady-state gains alone cannot pick the damping.

    For each damping ratio, the resonance that best fits the measured tone gains,
    and what that pair then costs on whole runs. The gain column is nearly flat
    along this family - a resonance and a damping trade off against each other
    with the same amplitude curve - so the tones identify one combination and
    not two numbers. The transients in the whole-run objective are what break
    the tie, which is the identifiable range the plan asks to establish.
    """
    frequency = np.array([row["frequency_hz"] for row in rows], dtype=float)
    measured = np.array([row["measured_gain"] for row in rows], dtype=float)
    out = []
    for damping in damping_values:
        candidates = np.arange(12.0, 32.0, 0.01)
        ratio = frequency[None, :] / candidates[:, None]
        gain = 1.0 / np.sqrt((1.0 - ratio ** 2) ** 2 + (2.0 * damping * ratio) ** 2)
        errors = np.sqrt(np.mean((gain - measured[None, :]) ** 2, axis=1))
        best = int(np.argmin(errors))
        resonance = float(candidates[best])
        s = 2j * np.pi * 8.0
        omega = 2.0 * np.pi * resonance
        at_eight = omega ** 2 / (s * s + 2 * damping * omega * s + omega ** 2)
        out.append(dict(damping=float(damping), resonance_hz=resonance,
                        gain_rms_error=float(errors[best]),
                        phase_at_8hz_deg=float(np.degrees(np.angle(at_eight))),
                        whole_run_velocity_rmse=velocity_cost(pieces, resonance,
                                                              float(damping), 0.0)))
    return out


def amplitude_independence(rows):
    """Coulomb friction would show up here. The URDF says there is none."""
    worst = []
    by_frequency = {}
    for row in rows:
        by_frequency.setdefault(row["frequency_hz"], []).append(row)
    for frequency, members in sorted(by_frequency.items()):
        if len(members) < 2:
            continue
        low, high = members[0], members[-1]
        worst.append(dict(frequency_hz=frequency,
                          low_command=low["command_peak"], high_command=high["command_peak"],
                          low_gain=low["measured_gain"], high_gain=high["measured_gain"],
                          difference=abs(high["measured_gain"] - low["measured_gain"])))
    return worst


# ----------------------------------------------------------------------
# the residual on top of the explicit model
# ----------------------------------------------------------------------

def residual_inputs(example, nominal):
    history = example["index"][:, None] - np.arange(SPAN)
    return features(nominal[history], example["aligned"]["u"][history],
                    example["aligned"]["vy"][history])


def fit_residual(examples, split, key):
    rows = [row for row in examples if row["run"]["split"] == split]
    x = np.concatenate([row[key][::STRIDE] for row in rows])
    y = np.concatenate([(row["target"] - row["dynamics"])[::STRIDE] for row in rows])
    return x, y[:, None]


def learned_prediction(example, checkpoint):
    """The committed learned model, run offline the way AccelerationModel runs it."""
    state = checkpoint["residual"]
    assert "weights" in state, "only the ridge residual is replayed offline"
    # Row by row through the same reader the Gazebo group loads, rather than a
    # second copy of the arithmetic written out in matrix form here.
    reader = LinearModel(state)
    corrected = example["base"] + np.array([float(reader(row)[0])
                                            for row in example["x"]])
    delay = float(checkpoint.get("output_delay_s", 0.0))
    gain = float(checkpoint.get("output_gain", 1.0))
    if delay:
        corrected = np.interp(example["t"] - delay, example["t"], corrected)
    return gain * corrected


# ----------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("collection", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--srdf", type=Path,
                        default=Path(__file__).resolve().parents[3]
                        / "sim_planning/sim_moveit_config/config/sim.srdf")
    parser.add_argument("--pose", default="init",
                        help="the arm pose the collection was driven at")
    parser.add_argument("--learned", type=Path, nargs="+", default=(),
                        help="committed acceleration residuals to score beside this one")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    description = from_urdf(args.urdf, args.pose, args.srdf)
    print("Y axis from the URDF: moving mass %.4f kg, force limit %.0f N, "
          "load mass between %.3f and %.3f kg"
          % (description["moving_mass"], description["force_limit"],
             *description["load_mass_bounds"]), flush=True)

    runs = dataset.read_manifest(args.collection)
    examples = []
    for run in runs:
        example = objective_data(args.collection, run)
        example["velocity"] = measured_velocity(args.collection, run,
                                                example["aligned"]["t"])
        example["command_acceleration"] = np.gradient(example["aligned"]["u"], DT)
        examples.append(example)
    print("%d runs loaded" % len(examples), flush=True)

    def pieces(split):
        return [(ex["aligned"]["u"], ex["velocity"]) for ex in examples
                if ex["run"]["split"] == split and np.max(np.abs(ex["aligned"]["u"])) > 1e-9]

    moving, held_back = pieces("train"), pieces("val")
    assert moving and held_back, "identification needs training and validation runs"

    fits = dict(
        deployed=dict(frequency=models.DEPLOYED_FREQUENCY, damping=models.DEPLOYED_DAMPING,
                      delay=0.0, delay_ms=0.0, free=[],
                      velocity_rmse=velocity_cost(moving, models.DEPLOYED_FREQUENCY,
                                                  models.DEPLOYED_DAMPING, 0.0)),
        undamped=identify(moving, free=("frequency",)),
        undamped_delayed=identify(moving, free=("frequency", "delay")),
        damped_delayed=identify(moving, free=("frequency", "damping", "delay"),
                                start=(models.DEPLOYED_FREQUENCY, 0.0, 0.0)))
    # Identified on the training runs, chosen on the validation runs. The damped
    # variant is in the comparison so that "the description says zero damping"
    # is a claim the data can refuse rather than a parameter nobody tried.
    for name, fit in fits.items():
        fit["validation_velocity_rmse"] = velocity_cost(
            held_back, fit["frequency"], fit["damping"], fit["delay"])
        print("%-18s f=%7.3f Hz  zeta=%7.4f  delay=%+6.3f samples (%+.2f ms)  "
              "velocity RMSE train %.6f  validation %.6f m/s"
              % (name, fit["frequency"], fit["damping"], fit["delay"], fit["delay_ms"],
                 fit["velocity_rmse"], fit["validation_velocity_rmse"]), flush=True)
    selected = min((name for name in fits if name != "deployed"),
                   key=lambda name: fits[name]["validation_velocity_rmse"])
    chosen = fits[selected]
    print("the validation runs choose %s" % selected, flush=True)

    plant = DynamicsResponse(
        moving_mass=description["moving_mass"], resonance_hz=chosen["frequency"],
        damping=chosen["damping"], delay=chosen["delay"],
        force_limit=description["force_limit"],
        load_mass_bounds=description["load_mass_bounds"],
        source=description["urdf"], pose=description["pose"],
        output_low_pass_hz=None)
    # The deliverable is the plant plus the output stage the measured input is
    # read through; the bare plant stays in the table beside the deployed
    # estimate, which has no output stage either.
    model = DynamicsResponse.from_state(dict(plant.state(),
                                             output_low_pass_hz=OUTPUT_LOW_PASS_HZ))
    model.write(args.output / "model_dynamics.json")
    print("explicit model: %.3f Hz, zeta %.4f, delay %+.2f ms, %.1f kg, "
          "stiffness between %.3g and %.3g N/m"
          % (model.resonance_hz, model.damping, 1000.0 * model.delay / RATE,
             model.moving_mass, *model.stiffness_bounds), flush=True)

    saturation = 0.0
    for example in examples:
        command = example["command_acceleration"]
        bare = plant.simulate(command, DT)
        nominal = model.simulate(command, DT)
        example["dynamics_raw"] = bare[example["index"]]
        example["dynamics_full"] = nominal
        example["dynamics"] = nominal[example["index"]]
        example["dynamics_features"] = residual_inputs(example, nominal)
        saturation = max(saturation,
                         float(np.max(np.abs(model.required_force(command)))))

    train = fit_residual(examples, "train", "dynamics_features")
    validation = fit_residual(examples, "val", "dynamics_features")

    def rmse(fitted):
        return float(np.sqrt(np.mean((fitted.apply(validation[0]) - validation[1]) ** 2)))

    ridge = min((models.Linear(penalty=penalty).fit(*train) for penalty in PENALTIES),
                key=rmse)
    # The same checkpoint shape AccelerationModel reads, so the online group is
    # the deployed residual path with this model's estimate underneath it.
    (args.output / "model_dynamics_ridge.json").write_text(
        json.dumps(dict(rate_hz=RATE, feature_taps=TAPS.tolist(),
                        target_low_pass_hz=LOW_PASS_HZ,
                        validation_rmse_mps2=rmse(ridge),
                        nominal="dynamics", residual=ridge.state())), encoding="utf-8")
    print("residual on the explicit model: validation %.4f m/s^2 (penalty %g)"
          % (rmse(ridge), ridge.penalty), flush=True)

    delay, gain = fit_filtered_baseline(examples)
    # The same one-gain, one-delay calibration the fitted baseline gets, applied
    # to this model on the same training runs, so the two are comparable as
    # procedures and differ only in what is underneath them.
    tuned_delay, tuned_gain = fit_filtered_baseline(
        [dict(example, filtered=example["dynamics_full"][example["index"]])
         for example in examples])
    tuned = model.calibrated(gain=tuned_gain, delay_seconds=tuned_delay)
    tuned.write(args.output / "model_dynamics_calibrated.json")
    print("output calibration on the explicit model: gain %.4f, delay %+.2f ms"
          % (tuned_gain, 1000.0 * tuned_delay), flush=True)

    # Keep the names the committed checkpoints go by, so the tables and the
    # figures line up with the ones the learned route published.
    learned = {}
    for path in args.learned:
        with path.open(encoding="utf-8") as stream:
            learned[path.stem.replace("model_", "")] = json.load(stream)

    rows = []
    for example in examples:
        run = example["run"]
        if run["split"] == "train":
            continue
        shifted = np.interp(example["t"] - tuned_delay, example["t"],
                            example["dynamics"])
        estimates = {
            "deployed": example["base"],
            "filtered_second_order": gain * shift_filtered(example, delay),
            "dynamics_plant": example["dynamics_raw"],
            "dynamics": example["dynamics"],
            "dynamics_calibrated": tuned_gain * shifted,
            "dynamics_ridge": example["dynamics"] + ridge.apply(
                example["dynamics_features"])[:, 0]}
        for name, checkpoint in learned.items():
            estimates[name] = learned_prediction(example, checkpoint)
        for name, estimate in estimates.items():
            error = estimate - example["target"]
            rows.append(dict(run=run["run"], split=run["split"], family=run["family"],
                             holdout=run["holdout"], model=name, samples=len(error),
                             rmse=float(np.sqrt(np.mean(error ** 2))),
                             p95=float(np.percentile(np.abs(error), 95))))
    write_csv(args.output / "dynamics-errors.csv", rows)

    def pooled(name, selector):
        chosen_rows = [row for row in rows if row["model"] == name and selector(row)]
        if not chosen_rows:
            return float("nan")
        return float(np.sqrt(np.average([row["rmse"] ** 2 for row in chosen_rows],
                                        weights=[row["samples"] for row in chosen_rows])))

    groups = {"all 18 test runs": lambda row: row["split"] == "test",
              "13 without the repeat": lambda row: (row["split"] == "test"
                                                    and row["holdout"] != "repeat"),
              "4 held-out chirps": lambda row: (row["split"] == "test"
                                                and row["holdout"] == "waveform")}
    names = list(dict.fromkeys(row["model"] for row in rows))
    print("\n%-24s %18s %18s %18s" % ("model", *groups), flush=True)
    summary = {}
    for name in names:
        summary[name] = {label: pooled(name, selector)
                         for label, selector in groups.items()}
        print("%-24s %18.4f %18.4f %18.4f"
              % (name, *summary[name].values()), flush=True)

    # A window of two held-out runs, so the figures can show the estimates
    # against the measurement rather than only their pooled errors.
    traces = []
    for family in ("single", "chirp"):
        chosen_runs = [ex for ex in examples
                       if ex["run"]["split"] == "test" and ex["run"]["family"] == family]
        if not chosen_runs:
            continue
        example = chosen_runs[0]
        series = dict(measured=example["target"], deployed=example["base"],
                      dynamics=example["dynamics"],
                      dynamics_ridge=(example["dynamics"]
                                      + ridge.apply(example["dynamics_features"])[:, 0]))
        for name, checkpoint in learned.items():
            series[name] = learned_prediction(example, checkpoint)
        middle = len(example["t"]) // 2
        for slot in range(max(0, middle - 150), min(len(example["t"]), middle + 150)):
            traces.append(dict(run=example["run"]["run"], family=family,
                               holdout=example["run"]["holdout"],
                               t=float(example["t"][slot]),
                               **{name: float(values[slot])
                                  for name, values in series.items()}))
    if traces:
        write_csv(args.output / "dynamics-traces.csv", traces)

    response = tone_response(examples, model)
    write_csv(args.output / "dynamics-frequency-response.csv", response)
    amplitude = amplitude_independence([row for row in response
                                        if row["split"] != "test"])
    family = gain_only_family([row for row in response if row["split"] != "test"], moving)
    write_csv(args.output / "dynamics-gain-only-family.csv", family)
    print("\nthe tone gains alone cannot separate the resonance from the damping:")
    print("%8s %12s %14s %14s %16s"
          % ("damping", "resonance", "gain RMS err", "phase at 8 Hz", "whole-run RMSE"))
    for row in family:
        print("%8.2f %10.2f Hz %14.5f %12.2f deg %16.6f"
              % (row["damping"], row["resonance_hz"], row["gain_rms_error"],
                 row["phase_at_8hz_deg"], row["whole_run_velocity_rmse"]), flush=True)

    report = dict(
        description=description,
        fits=fits, chosen=selected,
        model=model.state(), calibrated=tuned.state(),
        residual=dict(penalty=ridge.penalty, validation_rmse_mps2=rmse(ridge)),
        filtered_baseline=dict(delay_s=delay, gain=gain, low_pass_hz=LOW_PASS_HZ),
        pooled_acceleration_rmse=summary,
        checks=dict(
            peak_required_force_n=saturation,
            force_limit_n=description["force_limit"],
            saturation_margin=description["force_limit"] / saturation,
            amplitude_independence=amplitude,
            gain_only_family=family,
            worst_gain_difference=max((row["difference"] for row in amplitude),
                                      default=float("nan")),
            damping_when_free=fits["damped_delayed"]["damping"]))
    (args.output / "dynamics-identification.json").write_text(
        json.dumps(report, indent=1), encoding="utf-8")
    print("\npeak force the catalogue demands %.1f N against a %.0f N limit (%.1fx margin)"
          % (saturation, description["force_limit"],
             report["checks"]["saturation_margin"]), flush=True)
    print("worst gain difference between the two amplitudes of a tone: %.5f"
          % report["checks"]["worst_gain_difference"], flush=True)
    print("damping when it is allowed to move: %.5f" % fits["damped_delayed"]["damping"],
          flush=True)


if __name__ == "__main__":
    main()
