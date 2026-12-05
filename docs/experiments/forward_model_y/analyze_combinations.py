#!/usr/bin/env python3
"""Check and score a complete paired feedforward grid."""

import argparse
import csv
import itertools
import json
import math
from pathlib import Path
from statistics import mean


MODES = ("legacy", "six_dof")
CASES = ("translation_1", "mixed_1", "translation_2", "mixed_2")
ESTIMATORS = ("second_order", "explicit")
RESIDUALS = ("none", "ridge", "mlp128", "mlp256")
QUIET_LIMIT_MM = 3.0


def write(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def apply_rechecks(index, sessions, directory):
    attempts = []
    for key, original in index.items():
        if float(original["pre_roll_rms_mm"]) <= QUIET_LIMIT_MM:
            continue
        mode, case, estimator, residual = key
        cell = directory / "__".join(key)
        for path in sorted(cell.glob(f"*/{mode}/trials.csv")):
            with path.open(newline="", encoding="utf-8") as stream:
                trial, = csv.DictReader(stream)
            actual_key = (trial["mode"], trial["case"], trial["estimator"], trial["residual"])
            session = json.loads(path.with_name("session.json").read_text(encoding="utf-8"))
            expected = sessions[mode]
            if (actual_key != key or trial["phase_seed"] != original["phase_seed"] or
                    session["pose"] != expected["pose"] or session["cases"][case] != expected["cases"][case] or
                    session.get("reference_pd") != expected.get("reference_pd")):
                raise ValueError(f"mismatched recheck {path}")
            trial["measurement"] = "fresh_world_" + path.parent.parent.name
            attempts.append(trial)
            if float(trial["pre_roll_rms_mm"]) <= QUIET_LIMIT_MM:
                index[key] = trial
                break
    return attempts


def read_mode(roots, mode):
    rows, cases = [], {}
    protocol = None
    for root in roots:
        session = json.loads((root / "session.json").read_text(encoding="utf-8"))
        settings = dict(pose=session["pose"], reference_pd=session.get("reference_pd"))
        if session["mode"] != mode or (protocol is not None and settings != protocol):
            raise ValueError(f"mismatched session settings in {root}")
        if cases.keys() & session["cases"].keys():
            raise ValueError(f"duplicate case configuration in {root}")
        protocol = settings
        cases.update(session["cases"])
        with (root / "trials.csv").open(newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                if row["mode"] != mode or row["case"] not in session["cases"]:
                    raise ValueError(f"trial outside its session settings in {root}")
                rows.append(row)
    if set(cases) != set(CASES):
        raise ValueError(f"incomplete case configurations for {mode}")
    return rows, dict(**protocol, cases=cases)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("closed_loop", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--rechecks", type=Path,
                        help="fresh-world attempts to replace cells that started while unsettled")
    parser.add_argument("--seed-split", action="store_true",
                        help="read independent seed_1 and seed_2 sessions under the input directory")
    args = parser.parse_args()
    trials, sessions = [], {}
    for mode in MODES:
        roots = ([args.closed_loop / f"seed_{seed}" / mode for seed in (1, 2)]
                 if args.seed_split else [args.closed_loop / mode])
        rows, sessions[mode] = read_mode(roots, mode)
        trials.extend(rows)
    left, right = (sessions[mode] for mode in MODES)
    if left != right:
        raise ValueError("the two modes did not use the same cases, pose and reference PD settings")
    index = {(row["mode"], row["case"], row["estimator"], row["residual"]): row for row in trials}
    expected = set(itertools.product(MODES, CASES, ESTIMATORS, RESIDUALS))
    if set(index) != expected or len(trials) != len(expected):
        raise ValueError("incomplete or duplicated matrix cells")
    for row in trials:
        row["measurement"] = "initial"
    attempts = apply_rechecks(index, sessions, args.rechecks) if args.rechecks else []
    final_trials = list(index.values())
    fields = ("position_rms_mm", "orientation_rms_deg", "position_peak_mm",
              "base_velocity_rms", "base_omega_rms", "start_offset_mm",
              "pre_roll_rms_mm", "rotation_active")
    if not all(math.isfinite(float(row[field])) for row in final_trials for field in fields):
        raise ValueError("the matrix contains invalid measurements")
    result = []
    for mode, estimator, residual in itertools.product(MODES, ESTIMATORS, RESIDUALS):
        rows = [index[mode, case, estimator, residual] for case in CASES]
        errors = [float(row["position_rms_mm"]) for row in rows]
        comparator = [float(index[mode, case, "second_order", "none"]["position_rms_mm"])
                      for case in CASES]
        result.append(dict(mode=mode, estimator=estimator, residual=residual,
                           position_rms_mm=mean(errors),
                           translation_rms_mm=mean(errors[::2]), mixed_rms_mm=mean(errors[1::2]),
                           orientation_rms_deg=mean(float(row["orientation_rms_deg"]) for row in rows),
                           worst_peak_mm=max(float(row["position_peak_mm"]) for row in rows),
                           max_pre_roll_rms_mm=max(float(row["pre_roll_rms_mm"]) for row in rows),
                           quiet_trials=sum(float(row["pre_roll_rms_mm"]) <= QUIET_LIMIT_MM for row in rows),
                           mean_delta_vs_second_order_mm=mean(x-y for x,y in zip(errors, comparator)),
                           wins_vs_second_order=sum(x < y for x,y in zip(errors, comparator)),
                           rotation_active_in_mixed=mean(float(row["rotation_active"]) for row in rows[1::2])))
    args.output.mkdir(parents=True, exist_ok=True)
    write(args.output / "summaries.csv", sorted(result, key=lambda row: row["position_rms_mm"]))
    write(args.output / "trials.csv", final_trials)
    if attempts:
        write(args.output / "initial-trials.csv", trials)
        write(args.output / "recheck-trials.csv", attempts)


if __name__ == "__main__":
    main()
