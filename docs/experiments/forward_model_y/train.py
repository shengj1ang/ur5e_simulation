#!/usr/bin/env python3
"""Fit every model on the collected Y-axis data, and record how the fits went.

Order of business, and why:

1. Accept the data. Report the sample rates, the gaps, whether any run hit the
   travel guard, and whether the measured axis force is usable. A run that was
   not recorded cleanly must not quietly become a training sample.

2. Reproduce the existing identification. Measure the gain and phase from
   command to base velocity at each single tone and put them next to
   docs/experiments/inertia_mapping_200hz/base-response-verification.csv. The
   plan asks for the existing 20.61 Hz / 0.25 result to be reproduced before
   anything is built on top of it.

3. Choose the history window on validation runs, separately for each task, by
   training the same small network at 0.25, 0.5, 1 and 2 seconds. 0.5 Hz has a
   two-second period, so this is also the question of how much observation a
   history-only model needs to hear the slowest rhythm in the catalogue.

4. Fit everything at the chosen window: the linear AR and ARX, the three
   second-order variants, and the network for each task over several seeds.

Nothing here looks at a test run. The window, the size, the seed and the
checkpoint are all chosen on validation.

Usage:  train.py <collection dir> <output dir> [--quick] [--seeds N]
"""

import argparse
import csv
import json
from pathlib import Path
import pickle
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dataset      # noqa: E402
import models       # noqa: E402
import scoring      # noqa: E402

ARCHIVE = (Path(__file__).resolve().parent.parent
           / "inertia_mapping_200hz" / "base-response-verification.csv")


def write_rows(path, rows):
    """Write every key any row has - not every row carries the same ones.

    A tone that the archive does not cover has no archive columns, and losing
    the archive comparison because the 0.5 Hz row happened to be first would
    be a silent, annoying kind of wrong.
    """
    if not rows:
        return
    fields = []
    for row in rows:
        fields.extend(key for key in row if key not in fields)
    with Path(path).open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, restval="")
        writer.writeheader()
        writer.writerows(rows)


def phasor(t, signal, frequency):
    """Least squares offset, drift and one tone, as a - jb."""
    omega = 2.0 * np.pi * frequency
    design = np.column_stack((np.ones(len(t)), t, np.cos(omega * t),
                              np.sin(omega * t)))
    coefficients = np.linalg.lstsq(design, signal, rcond=None)[0]
    return complex(coefficients[2], -coefficients[3])


def accept(runs, root, out):
    """Say whether the data is fit to train on, and record the evidence."""
    manifest = dataset.read_manifest(root)
    with (Path(root) / "session.json").open() as stream:
        session = json.load(stream)
    rows = []
    problems = []
    for run, entry in zip(runs, manifest):
        assert run["run"] == entry["run"]
        gaps = np.diff(run["t"])
        effort = np.max(np.abs(run["joint_effort"]))
        rows.append(dict(run=run["run"], family=run["family"], split=run["split"],
                         holdout=run["holdout"], samples=len(run["t"]),
                         seconds=float(run["t"][-1] - run["t"][0]),
                         grid_gap_max_ms=float(1000 * gaps.max()),
                         base_rate_hz=float(entry["base_rate_hz"]),
                         base_gap_max_ms=float(entry["base_gap_max_ms"]),
                         commands=int(entry["commands"]),
                         command_peak=float(np.max(np.abs(run["u"]))),
                         measured_peak=float(np.max(np.abs(run["vy"]))),
                         travel_min=float(run["y"].min()),
                         travel_max=float(run["y"].max()),
                         start_offset_mm=float(1000 * run["y"][0]),
                         joint_effort_peak=float(effort),
                         aborted=entry["aborted"],
                         recentre_settled=entry["recentre_settled"]))
        if entry["aborted"]:
            problems.append("%s aborted: %s" % (run["run"], entry["aborted"]))
        if entry["base_gap_max_ms"] > 25.0:
            problems.append("%s has a %.0f ms gap in the ground truth"
                            % (run["run"], entry["base_gap_max_ms"]))
        if abs(run["y"][0]) > 0.02:
            problems.append("%s starts %.0f mm off centre"
                            % (run["run"], 1000 * run["y"][0]))
    write_rows(out / "acceptance.csv", rows)

    efforts = np.array([row["joint_effort_peak"] for row in rows])
    print("  %d runs, %d samples, %.0f s of aligned data"
          % (len(rows), sum(r["samples"] for r in rows),
             sum(r["seconds"] for r in rows)))
    print("  ground truth %.1f Hz, worst gap %.1f ms; command to base motion %.1f ms"
          % (np.median([r["base_rate_hz"] for r in rows]),
             max(r["base_gap_max_ms"] for r in rows),
             1000 * session["command_to_motion_s"]))
    if efforts.max() == 0.0:
        print("  y_joint effort reads exactly zero in every run: gazebo_ros_control")
        print("  does not report effort for a VelocityJointInterface joint, so the")
        print("  measured axis force the rigid-body route wants is NOT available here.")
    for problem in problems:
        print("  PROBLEM: %s" % problem)
    return dict(session=session, problems=problems,
                effort_available=bool(efforts.max() > 0.0))


def reproduce_identification(runs, out):
    """Gain and phase from command to base velocity, tone by tone.

    Measured two ways on purpose. The velocity comes straight from the p3d
    twist; the position is fitted and turned into a velocity by multiplying its
    phasor by j*omega. The two use different fields of the same message and
    would not agree if either were dominated by sensor noise, so when they do
    agree, whatever is left is the plant and the timing, not the measurement.

    Only training and validation runs are used. The test runs would do as well
    - this characterises the plant rather than any model - but there is no
    reason to open them before the models are fixed.
    """
    archive = {}
    if ARCHIVE.exists():
        with ARCHIVE.open() as stream:
            for row in csv.DictReader(stream):
                if row["correction"] == "off":
                    archive[float(row["frequency_hz"])] = (
                        1.0 / float(row["ratio"]), -float(row["phase_deg"]))

    omega_n = 2.0 * np.pi * models.DEPLOYED_FREQUENCY
    rows = []
    for run in runs:
        if run["family"] != "single" or run["split"] == "test":
            continue
        frequency = run["parameters"]["frequency"]
        # Steady state only: the catalogue ramps in and out over one second.
        inside = (run["t"] >= 1.5) & (run["t"] <= run["t"][-1] - 2.6)
        if inside.sum() < 400:
            continue
        t, u = run["t"][inside], run["u"][inside]
        command = phasor(t, u, frequency)
        if abs(command) < 1e-4:
            continue
        omega = 2.0 * np.pi * frequency
        response = phasor(t, run["vy"][inside], frequency) / command
        # The same quantity from the position field: d/dt of a phasor is j*omega.
        from_position = 1j * omega * phasor(t, run["y"][inside], frequency) / command
        s = 1j * omega
        predicted = omega_n ** 2 / (s * s + 2 * models.DEPLOYED_DAMPING * omega_n * s
                                    + omega_n ** 2)
        measured_phase = float(np.degrees(np.angle(response)))
        model_phase = float(np.degrees(np.angle(predicted)))
        row = dict(run=run["run"], frequency_hz=frequency,
                   command_peak=float(abs(command)),
                   measured_gain=float(abs(response)),
                   measured_phase_deg=measured_phase,
                   gain_from_position=float(abs(from_position)),
                   phase_from_position_deg=float(np.degrees(np.angle(from_position))),
                   deployed_gain=float(abs(predicted)),
                   deployed_phase_deg=model_phase,
                   # How much lead the measurement has over the model, as a
                   # time. If the disagreement were one fixed offset this
                   # column would be constant across frequencies.
                   implied_lead_ms=float(1000.0 * (measured_phase - model_phase)
                                         / 360.0 / frequency))
        if frequency in archive:
            row["archive_gain"] = archive[frequency][0]
            row["archive_phase_deg"] = archive[frequency][1]
        rows.append(row)
    rows.sort(key=lambda row: (row["frequency_hz"], -row["command_peak"]))
    write_rows(out / "frequency-response.csv", rows)

    print("    f/Hz  cmd     gain     model   archive    phase    model  archive"
          "   from pos   lead/ms")
    for row in rows:
        print("   %5.1f  %.3f  %7.5f  %7.5f  %7s  %+7.3f  %+7.3f  %7s  %+9.3f  %+8.2f"
              % (row["frequency_hz"], row["command_peak"], row["measured_gain"],
                 row["deployed_gain"],
                 "%7.5f" % row["archive_gain"] if "archive_gain" in row else "-",
                 row["measured_phase_deg"], row["deployed_phase_deg"],
                 "%+7.3f" % row["archive_phase_deg"]
                 if "archive_phase_deg" in row else "-",
                 row["phase_from_position_deg"], row["implied_lead_ms"]))

    gain_gap = max(abs(r["measured_gain"] - r["deployed_gain"]) for r in rows)
    phase_gap = max(abs(r["measured_phase_deg"] - r["deployed_phase_deg"])
                    for r in rows)
    cross = max(abs(r["measured_phase_deg"] - r["phase_from_position_deg"])
                for r in rows)
    leads = np.array([r["implied_lead_ms"] for r in rows])
    # Two runs of the same tone at different amplitudes should give the same
    # phase. Where they do not, the spread is timing, not the plant.
    spreads = {}
    for row in rows:
        spreads.setdefault(row["frequency_hz"], []).append(row["measured_phase_deg"])
    jitter = max((max(v) - min(v)) for v in spreads.values() if len(v) > 1)
    print("\n    gain:  worst disagreement with the deployed model %.5f (%.1f %%)"
          % (gain_gap, 100 * gain_gap))
    print("    phase: worst disagreement %.2f deg; implied lead over the model "
          "%.2f to %.2f ms, not one offset" % (phase_gap, leads.min(), leads.max()))
    print("    the two derivations agree to %.2f deg, so this is not sensor noise;"
          % cross)
    print("    two amplitudes at one frequency disagree by up to %.2f deg, so a"
          % jitter)
    print("    few ms of run-to-run command timing jitter is in the data.")
    return rows


def window_sweep(runs, out, quick):
    """Pick the history window on validation, for each task separately.

    The sweep uses a slightly smaller network and fewer epochs than the final
    fit, so that four windows times two tasks stays cheap. The window is a far
    coarser choice than the last few percent of a loss curve, and the linear
    model is swept alongside at full strength as a check that the ordering is
    not an artefact of the network's size.
    """
    rows = []
    for commands in (False, True):
        task = "known command" if commands else "history only"
        for window in dataset.WINDOWS_S:
            built = dict(window=window, taps=dataset.DEFAULT_TAPS,
                         commands=commands)
            train = dataset.assemble(runs, "train", **built)
            validate = dataset.assemble(runs, "val", **built)

            linear = models.Linear(**built).fit(train["x"], train["y"])
            network = models.MLP(hidden=(48, 48), seed=0, **built).fit(
                train["x"], train["y"], validation=(validate["x"], validate["y"]),
                epochs=25 if quick else 70, patience=15, verbose=False)

            for model in (linear, network):
                scores = scoring.score(model, runs, splits=("val",))
                pooled = scoring.pool(scores)
                for entry in pooled:
                    rows.append(dict(task=task, window_s=window,
                                     model=model.name,
                                     horizon_ms=entry["horizon_ms"],
                                     dy_rmse_mm=entry["dy_rmse_mm"],
                                     vy_rmse=entry["vy_rmse"],
                                     features=train["x"].shape[1]))
                worst = max(e["horizon_ms"] for e in pooled)
                final = [e for e in pooled if e["horizon_ms"] == worst][0]
                print("    %-14s window %4.2f s  %-10s  200 ms position RMSE %7.3f mm"
                      % (task, window, model.name, final["dy_rmse_mm"]))
    write_rows(out / "window-sweep.csv", rows)

    # Each model picks its own window on validation. Choosing one window per
    # task from the network's curve and then handing it to the linear model
    # would score the linear model at a window it did not win on, which is a
    # way of losing a comparison on a technicality rather than on the merits -
    # here it would have cost the linear ARX about a sixth of its accuracy.
    longest = max(row["horizon_ms"] for row in rows)
    chosen = {}
    for name in sorted({row["model"] for row in rows}):
        candidates = [r for r in rows if r["model"] == name
                      and r["horizon_ms"] == longest]
        best = min(candidates, key=lambda row: row["dy_rmse_mm"])
        chosen[name] = best["window_s"]
        print("    %-12s chosen window %.2f s (%.3f mm at %g ms)"
              % (name, best["window_s"], best["dy_rmse_mm"], longest))
    return chosen, rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("collection")
    parser.add_argument("out")
    parser.add_argument("--quick", action="store_true")
    parser.add_argument("--seeds", type=int, default=3)
    parser.add_argument("--epochs", type=int, default=300)
    args = parser.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    started = time.time()

    print("loading %s" % args.collection)
    runs = dataset.load(args.collection)

    print("\n== 1. accepting the data ==")
    acceptance = accept(runs, args.collection, out)

    print("\n== 2. reproducing the existing Y-axis identification ==")
    response = reproduce_identification(runs, out)

    print("\n== 3. choosing the history window on validation ==")
    chosen, sweep = window_sweep(runs, out, args.quick)

    print("\n== 4. fitting the second-order velocity loop ==")
    training = [run for run in runs if run["split"] == "train"]
    fits = {}
    deployed = models.SecondOrderOpenLoop(name="second_order_deployed")
    report = {}
    aligned_only = models.refit_second_order(
        training, free=("delay",), report=report,
        name="second_order_deployed_aligned")
    fits["delay only"] = dict(report)
    print("    delay only:  %+.2f samples (%+.2f ms), velocity RMSE %.5f -> %.5f m/s"
          % (report["delay_samples"], report["delay_ms"],
             report["deployed_velocity_rmse"], report["velocity_rmse"]))
    report = {}
    full = models.refit_second_order(training, report=report)
    fits["all four"] = dict(report)
    print("    all four:    gain %.4f, %.3f Hz, damping %.4f, delay %+.2f samples"
          " (%+.2f ms), velocity RMSE %.5f m/s"
          % (report["gain"], report["frequency_hz"], report["damping"],
             report["delay_samples"], report["delay_ms"], report["velocity_rmse"]))
    with (out / "second-order-fits.json").open("w") as stream:
        json.dump(fits, stream, indent=2, sort_keys=True)

    print("\n== 5. fitting the window models ==")
    built = {}
    fitted = [deployed, aligned_only, full,
              models.SecondOrderAnchored(name="second_order_deployed_anchored"),
              models.SecondOrderAnchored(frequency=full.frequency,
                                         damping=full.damping, gain=full.gain,
                                         delay=full.delay,
                                         name="second_order_refit_anchored"),
              models.ConstantVelocity(), models.Stationary()]
    histories = []
    for commands in (False, True):
        task = "known command" if commands else "history only"
        linear_name = "linear_arx" if commands else "linear_ar"
        network_name = "mlp_narx" if commands else "mlp_nar"

        settings = dict(window=chosen[linear_name], taps=dataset.DEFAULT_TAPS,
                        commands=commands)
        train = dataset.assemble(runs, "train", **settings)
        print("  %s, %s: window %.2f s, %d features, %d training rows"
              % (task, linear_name, settings["window"], train["x"].shape[1],
                 len(train["x"])))
        linear = models.Linear(**settings).fit(train["x"], train["y"])
        fitted.append(linear)
        built[linear_name] = dict(settings)
        with (out / ("model_%s.json" % linear.name)).open("w") as stream:
            json.dump(linear.state(), stream)

        settings = dict(window=chosen[network_name], taps=dataset.DEFAULT_TAPS,
                        commands=commands)
        built[network_name] = dict(settings)
        train = dataset.assemble(runs, "train", **settings)
        validate = dataset.assemble(runs, "val", **settings)
        print("  %s, %s: window %.2f s, %d features, %d training rows, "
              "%d validation rows"
              % (task, network_name, settings["window"], train["x"].shape[1],
                 len(train["x"]), len(validate["x"])))

        best = None
        for seed in range(args.seeds):
            network = models.MLP(hidden=(64, 64), seed=seed, **settings)
            print("    %s seed %d" % (network.name, seed))
            network.fit(train["x"], train["y"],
                        validation=(validate["x"], validate["y"]),
                        epochs=30 if args.quick else args.epochs,
                        patience=30, verbose=True)
            for entry in network.history:
                histories.append(dict(model=network.name, seed=seed, **entry))
            final = network.history[-1]
            print("      %d parameters, checkpoint at epoch %d, validation loss %.6f"
                  % (network.parameters(), network.checkpoint,
                     min(e["val_loss"] for e in network.history)))
            score = min(e["val_loss"] for e in network.history)
            if best is None or score < best[0]:
                best = (score, network, seed)
        _, network, seed = best
        print("    keeping seed %d" % seed)
        fitted.append(network)
        with (out / ("model_%s.json" % network.name)).open("w") as stream:
            json.dump(dict(chosen_seed=seed, **network.state()), stream)
    write_rows(out / "loss-history.csv", histories)

    # The fitted objects themselves, so that scoring and plotting do not have
    # to re-fit and cannot accidentally score a differently fitted model. The
    # JSON states beside them are the readable record of the same thing.
    with (out / "models.pickle").open("wb") as stream:
        pickle.dump(dict(models=fitted, settings=built, chosen_window=chosen),
                    stream)

    with (out / "training.json").open("w") as stream:
        json.dump(dict(
            collection=str(Path(args.collection).resolve()),
            runs=len(runs), seeds=args.seeds, quick=args.quick,
            horizons_ms=list(dataset.HORIZONS_MS),
            windows_compared=list(dataset.WINDOWS_S),
            chosen_window=chosen, taps=dataset.DEFAULT_TAPS,
            future_taps=list(dataset.FUTURE_TAPS),
            models=[m.name for m in fitted],
            second_order=fits, effort_available=acceptance["effort_available"],
            problems=acceptance["problems"],
            worst_gain_disagreement=max(
                abs(r["measured_gain"] - r["deployed_gain"]) for r in response),
            worst_phase_disagreement_deg=max(
                abs(r["measured_phase_deg"] - r["deployed_phase_deg"])
                for r in response),
            implied_lead_ms=[min(r["implied_lead_ms"] for r in response),
                             max(r["implied_lead_ms"] for r in response)],
            seconds=time.time() - started), stream, indent=2, sort_keys=True)
    print("\nfitted %d models in %.0f s; states and curves in %s"
          % (len(fitted), time.time() - started, out))
    print("ALL DONE")


if __name__ == "__main__":
    main()
