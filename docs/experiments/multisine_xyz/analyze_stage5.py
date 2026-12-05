#!/usr/bin/env python3
"""Pair the Stage 5 blocks and say which conditions each law helps or hurts.

Reads a sweep root written by `run_stage5_sweep.sh` and produces three files:

  stage5-integrity.csv  one row per mode run: did the three modes of a block
                        actually get the same stimulus and the same target,
                        and did the law run where it was supposed to.
  stage5-paired.csv     one row per (seed, case): every featured metric for
                        all three modes side by side, with the two paired
                        differences. This is the long-form evidence.
  stage5-summary.csv    one row per (case, metric): the across-seed means, the
                        mean paired difference, its scatter, how many seeds
                        agreed on the sign, and a verdict.

INTEGRITY BEFORE STATISTICS

A paired comparison is only paired if the pairs are real. Before anything is
averaged, every (seed, case) triple is checked: the three modes must report
the same `config_sha256` for the stimulus, the same `seed`, the same scored
window length, and and the same `target_source`, so a run that held its own
handover pose is never paired against one that held another's. A triple that
fails is dropped from the pairing and listed, rather than averaged anyway
with a footnote.

`settle_spread_mm` reports how far apart the three modes of a triple settled
before latching. It is reported rather than enforced: holding one shared pose
across three Gazebo instances was measured to add a standing error far larger
than the effects here, and THE TARGET in verify_stage5_batch.py has the
numbers.

THE VERDICT COLUMN, AND WHY IT IS CAUTIOUS

Stage 4 reported mixed-motion position RMS of 9.34 mm for legacy against
9.91 mm for six_dof from one run each, and could not say whether 0.57 mm was
the law or the draw. Three seeds cannot say it with authority either, but they
can say how big the draw is, which one run cannot.

For each case and metric, d_i is six_dof minus legacy on seed i. Reported are
mean(d), the standard error of that mean over the seeds, and `agree`, the
number of seeds whose d_i has the sign of the mean. The verdict is

  improved / degraded   |mean(d)| > `--factor` standard errors (default 2)
                        and every seed agrees on the sign
  leaning               the sign is unanimous but the margin is smaller
  unresolved            the seeds do not agree on the sign

With three seeds a standard error is itself a noisy estimate, so this is a
screening rule and not a test: `unresolved` means this sweep cannot tell, and
`improved` means it is worth a longer run, not that the matter is settled.
The per-seed differences are all in stage5-paired.csv; read them before
quoting a verdict. `zero_reference` carries the same metric from the
no-disturbance case of that seed, which is the floor any of these numbers can
mean anything against.
"""
import argparse
import csv
from pathlib import Path
import sys

import numpy as np

# The variants a block may contain, in reporting order. `off`, `legacy` and
# `six_dof` are controller modes and their own variant; `six_dof_gated` and
# `six_dof_tuned` are mode six_dof at the commanded gate, the second at a
# retuned rotation weight. Overridable from the command line, which is how a
# gain sweep reuses this file: its points are variants too, and it reads the
# per-variant means rather than the pairwise columns.
MODES = ('off', 'legacy', 'six_dof', 'six_dof_gated', 'six_dof_tuned')

# (column label, column prefix, minuend, subtrahend). The first two are the
# Stage 4 and Stage 5 comparisons under their original names, so the archived
# summaries stay readable against a new one. The next two are the point of
# this block: `gate_fix` is the gate change alone, at the shipped weight, and
# `gain_tune` is the weight change alone, on top of the fixed gate. Keeping
# them apart is the whole reason six_dof_gated is run at gain 1.0. The last
# two put each new variant against the archived translation-only law.
#
# A comparison whose two sides are not both present is skipped, so a block
# that ran three variants produces the Stage 5 columns and nothing emptier.
COMPARISONS = (
    ('six_dof_minus_legacy', 'sd_vs_leg',   'six_dof',       'legacy'),
    ('legacy_minus_off',     'leg_vs_off',  'legacy',        'off'),
    ('gated_minus_six_dof',  'gate_fix',    'six_dof_gated', 'six_dof'),
    ('tuned_minus_gated',    'gain_tune',   'six_dof_tuned', 'six_dof_gated'),
    ('gated_minus_legacy',   'gated_vs_leg', 'six_dof_gated', 'legacy'),
    ('tuned_minus_legacy',   'tuned_vs_leg', 'six_dof_tuned', 'legacy'),
)

# The metrics the Stage 5 brief asks to be reported, in reporting order. The
# first two are Stage 4's columns under Stage 4's names, so its table can be
# read straight against this one.
RECOVERY_METRICS = ('recover_s', 'recover_entered_s', 'recover_residual_mm')
RECOVERY_SETTINGS = ('recover_tolerance_mm', 'recover_hold_s', 'recover_window_s')

FEATURED = (
    'xyz_rms_mm', 'xyz_peak_mm',
    'x_rms_mm', 'y_rms_mm', 'z_rms_mm',
    'orientation_rms_mrad', 'orientation_peak_mrad',
    'rx_rms_mrad', 'ry_rms_mrad', 'rz_rms_mrad',
    'cross_translation_rms_mm', 'cross_translation_peak_mm',
    'cross_orientation_rms_mrad', 'cross_orientation_peak_mrad',
    'tip_speed_rms_mm_s', 'tip_speed_peak_mm_s',
    'tip_rate_rms_mrad_s', 'joint_speed_rms_rad_s',
    'applied_rms_nm', 'applied_peak_nm', 'offset_rms_mrad', 'offset_peak_mrad',
    'joint_effort_rms_nm', 'command_rate_rms_rad_s',
    # A non-recovery or missing measurement stays blank rather than becoming
    # a zero-second recovery. The paired rows retain the per-variant status.
    *RECOVERY_METRICS,
)

# Must agree across the three modes of a block for the triple to be a pair.
SHARED = ('config_sha256', 'seed', 'waveform_seed', 'translation_axes', 'rotation_axes')

CONTEXT = ('family', 'band', 'kind', 'holdout', 'translation_axes', 'rotation_axes')


def number(text):
    """A CSV cell as a float, or None for a blank - a blank is not a zero."""
    if text is None or text == '':
        return None
    try:
        return float(text)
    except ValueError:
        return None


def read_runs(root, variants=MODES):
    """Every variant run under the sweep root, as {(seed, variant): {case: row}}.

    The variant is read from the rows, which is where the runner records what
    was actually launched, and only falls back to the directory name for a
    block written before that column existed. A directory whose variant is not
    being reported is skipped rather than guessed at.
    """
    runs, seen = {}, []
    for summary in sorted(Path(root).glob('block-*/*/stage5-checks.csv')):
        with summary.open() as stream:
            rows = list(csv.DictReader(stream))
        if not rows:
            continue
        variant = rows[0].get('variant') or summary.parent.name
        if variant not in variants:
            continue
        labels = {row.get('variant') or variant for row in rows}
        assert len(labels) == 1, (
            '%s mixes variants %s in one run' % (summary, sorted(labels)))
        seed = int(rows[0]['seed'])
        runs[(seed, variant)] = {row['case']: row for row in rows}
        seen.append((seed, variant, summary.parent, len(rows)))
    return runs, seen


def integrity(runs, seen, out):
    """One row per mode run, and the list of triples that are not pairs."""
    rows = []
    for seed, mode, directory, count in seen:
        cases = runs[(seed, mode)]
        gated = [name for name, row in cases.items()
                 if number(row['ik_singular_pct']) or number(row['velocity_limited_pct'])
                 or number(row['solver_error_pct'])]
        rotation_cases = [row for row in cases.values() if row['rotation_axes']]
        rows.append(dict(
            seed=seed, mode=mode, directory=str(directory), cases=count,
            target_source=cases[next(iter(cases))]['target_source'],
            arm_pin_offset_mm=max(number(r['arm_pin_offset_mm']) or 0 for r in cases.values()),
            arm_pin_offset_mrad=max(number(r['arm_pin_offset_mrad']) or 0 for r in cases.values()),
            initial_joint_delta_rad=max(number(r['initial_joint_delta_rad']) or 0
                                        for r in cases.values()),
            min_active_pct=min(number(r['active_pct']) or 0 for r in cases.values()),
            min_attitude_fresh_pct=min(number(r['attitude_fresh_pct']) or 0
                                       for r in cases.values()),
            min_rotation_active_pct=(min(number(r['rotation_active_pct']) or 0
                                         for r in rotation_cases) if rotation_cases else ''),
            min_window_s=min(number(r['duration_s']) or 0 for r in cases.values()),
            max_window_s=max(number(r['duration_s']) or 0 for r in cases.values()),
            # How far the gantry had walked from its start pose by the worst
            # case of the block. The cases run in one simulator, in order, so
            # this grows if a waveform does not return the base to where it
            # began; a large value means the tail of the block was run at a
            # base pose the head of it was not.
            max_base_drift_mm=max(number(r.get('base_drift_mm')) or 0 for r in cases.values()),
            last_case_base_drift_mm=(number(list(cases.values())[-1].get('base_drift_mm')) or 0),
            gated_cases=' '.join(sorted(gated)),
        ))
    write(out, rows)
    return rows


def pair(runs, variants=MODES):
    """One row per (seed, case) over the variants present, plus the differences."""
    rows, dropped = [], []
    seeds = sorted({seed for seed, _ in runs})
    for seed in seeds:
        present = [mode for mode in MODES if (seed, mode) in runs]
        if len(present) < 2:
            dropped.append('seed %d has only %s' % (seed, present or 'nothing'))
            continue
        names = [name for name in runs[(seed, present[0])]
                 if all(name in runs[(seed, mode)] for mode in present)]
        for mode in present:
            missing = set(runs[(seed, mode)]) - set(names)
            for name in sorted(missing):
                dropped.append('seed %d case %s is not in every mode' % (seed, name))
        for name in names:
            cells = {mode: runs[(seed, mode)][name] for mode in present}
            reference = cells[present[0]]
            disagree = [key for key in SHARED
                        if len({cells[mode][key] for mode in present}) > 1]
            if disagree:
                dropped.append('seed %d case %s: %s differ across modes'
                               % (seed, name, ', '.join(disagree)))
                continue
            # The window is computed, not copied, so it is checked as a number
            # rather than as a string: same score_start and score_duration on
            # the same waveform has to come out the same length everywhere.
            windows = [number(cells[mode]['duration_s']) for mode in present]
            if max(windows) - min(windows) > 1e-6:
                dropped.append('seed %d case %s: scored windows differ, %s s'
                               % (seed, name, ' '.join('%.6f' % w for w in windows)))
                continue
            # Every mode must have latched the same way. Mixing a run that
            # held its own pose with one that held another's is not a pair:
            # the second carries a standing offset the first does not.
            sources = {cells[mode]['target_source'] for mode in present}
            if len(sources) > 1:
                dropped.append('seed %d case %s: mixed target sources %s'
                               % (seed, name, sorted(sources)))
                continue
            row = dict(seed=seed, case=name,
                       **{key: reference[key] for key in CONTEXT})
            row['modes'] = ' '.join(present)
            row['target_source'] = sorted(sources)[0]
            # How far apart the three modes settled. Reported, not enforced:
            # see THE TARGET in verify_stage5_batch.py for why forcing it is
            # worse than measuring it.
            offsets = [number(cells[mode].get('arm_ref_offset_mm')) or 0.0 for mode in present]
            row['settle_spread_mm'] = max(offsets)
            row['pin_offset_mm'] = max(number(cells[mode].get('arm_pin_offset_mm')) or 0.0
                                       for mode in present)
            # Whether every mode of this condition passed the harness's own
            # per-case gate, and the worst pre-case base rate and decay across
            # the three. Carried here because the gate is per run and the
            # pairing is per condition: a difference taken across modes that
            # began in different states is not attributable to the law, and
            # without these columns a reader of this file cannot tell. They
            # are reported, not enforced - the summary below still includes
            # every condition - so filtering is the reader's choice. Empty for
            # sweeps that predate the columns.
            flags = [cells[mode].get('case_clean') for mode in present]
            row['all_modes_clean'] = ('' if any(f is None for f in flags)
                                      else int(all(str(f) == '1' for f in flags)))
            rates = [number(cells[mode].get('unrest_rate_mrad_s')) for mode in present]
            held = [number(cells[mode].get('rehome_settled_mrad_s')) for mode in present]
            decays = [number(cells[mode].get('unrest_decay')) for mode in present]
            row['unrest_spread_mrad_s'] = ('' if any(r is None for r in rates)
                                           else max(rates) - min(rates))
            row['held_spread_mrad_s'] = ('' if any(h is None for h in held)
                                         else max(held) - min(held))
            row['max_unrest_decay'] = ('' if any(d is None for d in decays)
                                       else max(decays))
            recovery_settings = {
                mode: tuple(number(cells[mode].get(key)) for key in RECOVERY_SETTINGS)
                for mode in present
            }
            for mode in variants:
                row['recover_status_' + mode] = cells.get(mode, {}).get('recover_status', '')
            for index, key in enumerate(RECOVERY_SETTINGS):
                values = {settings[index] for settings in recovery_settings.values()}
                value = next(iter(values)) if len(values) == 1 else None
                row[key] = '' if value is None else value
            for metric in FEATURED:
                values = {mode: number(cells[mode].get(metric)) for mode in present}
                for mode in variants:
                    row['%s_%s' % (metric, mode)] = (
                        '' if values.get(mode) is None else values[mode])
                for label, _, a, b in COMPARISONS:
                    if a not in variants or b not in variants:
                        continue
                    first, second = values.get(a), values.get(b)
                    comparable = (metric not in RECOVERY_METRICS
                                  or recovery_settings.get(a) == recovery_settings.get(b))
                    row['%s_%s' % (metric, label)] = (first - second if comparable
                                                      and first is not None and second is not None
                                                      else '')
            rows.append(row)
    return rows, dropped


def summarise(paired, factor, variants=MODES):
    """Across seeds, per case and metric: the means, the difference, a verdict."""
    rows = []
    by_case = {}
    for row in paired:
        by_case.setdefault(row['case'], []).append(row)
    zero = {row['seed']: row for row in paired if row['case'] == 'zero'}

    for case, entries in by_case.items():
        context = {key: entries[0][key] for key in CONTEXT}
        for metric in FEATURED:
            means = {}
            for mode in variants:
                values = [row['%s_%s' % (metric, mode)] for row in entries]
                values = [value for value in values if value != '']
                means[mode] = float(np.mean(values)) if values else ''
            out = dict(case=case, metric=metric, seeds=len(entries), **context)
            out.update({'mean_' + mode: means[mode] for mode in variants})
            # The quiet floor, so every case has the no-disturbance value of
            # the same metric beside it. One column per variant now: the gate
            # change is expected to move this floor, so collapsing it to one
            # variant's value would hide the thing being measured.
            for mode in variants:
                floor = [zero[row['seed']]['%s_%s' % (metric, mode)] for row in entries
                         if row['seed'] in zero]
                floor = [value for value in floor if value != '']
                out['zero_' + mode] = float(np.mean(floor)) if floor else ''

            for label, prefix, _, baseline_mode in COMPARISONS:
                delta_key = '%s_%s' % (metric, label)
                if delta_key not in entries[0]:
                    continue
                comparisons = [row for row in entries if row[delta_key] != '']
                deltas = [row[delta_key] for row in comparisons]
                if not deltas:
                    out.update({prefix + '_mean': '', prefix + '_pct': '',
                                prefix + '_sem': '', prefix + '_agree': '',
                                prefix + '_verdict': 'no data'})
                    continue
                deltas = np.asarray(deltas, dtype=float)
                mean = float(np.mean(deltas))
                sem = (float(np.std(deltas, ddof=1)/np.sqrt(len(deltas)))
                       if len(deltas) > 1 else float('nan'))
                baseline = means.get(baseline_mode, '')
                if metric in RECOVERY_METRICS:
                    baseline = float(np.mean([row['%s_%s' % (metric, baseline_mode)]
                                              for row in comparisons]))
                agree = int(np.sum(np.sign(deltas) == np.sign(mean))) if mean else len(deltas)
                if agree < len(deltas):
                    verdict = 'unresolved'
                elif len(deltas) > 1 and np.isfinite(sem) and sem > 0 and abs(mean) > factor*sem:
                    verdict = 'improved' if mean < 0 else 'degraded'
                elif len(deltas) == 1:
                    verdict = 'single run'
                else:
                    verdict = 'leaning better' if mean < 0 else 'leaning worse'
                out.update({
                    prefix + '_mean': mean,
                    prefix + '_pct': (100*mean/baseline
                                      if isinstance(baseline, float) and baseline else ''),
                    prefix + '_sem': '' if not np.isfinite(sem) else sem,
                    prefix + '_agree': '%d/%d' % (agree, len(deltas)),
                    prefix + '_verdict': verdict,
                    prefix + '_deltas': ' '.join('%.4g' % value for value in deltas)})
            rows.append(out)
    order = {name: index for index, name in enumerate(FEATURED)}
    rows.sort(key=lambda row: (row['case'], order[row['metric']]))
    return rows


def write(path, rows):
    if not rows:
        return
    with Path(path).open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def cell(value, template='%9.3f'):
    """A mean that may be blank. A blank is not a zero, and is not shown as one."""
    return template % value if isinstance(value, float) else '%9s' % '-'


def report(summary, metric, factor, comparison):
    """The headline table for one metric and one comparison, worst first."""
    label, prefix, a, b = comparison
    rows = [row for row in summary if row['metric'] == metric
            and row.get(prefix + '_mean') not in (None, '')]
    if not rows:
        return
    rows.sort(key=lambda row: -row[prefix + '_mean'])
    print(chr(10) + '%s: %s against %s, %d seeds, verdict at %g standard errors'
          % (metric, a, b, max(row['seeds'] for row in rows), factor))
    print('%-17s %9s %9s %9s %8s %6s  %s'
          % ('case', b[:9], a[:9], 'delta', 'pct', 'agree', 'verdict'))
    for row in rows:
        print('%-17s %s %s %+9.3f %7s%% %6s  %s'
              % (row['case'], cell(row.get('mean_' + b)), cell(row.get('mean_' + a)),
                 row[prefix + '_mean'],
                 ('%+.1f' % row[prefix + '_pct']) if row[prefix + '_pct'] != '' else '-',
                 row[prefix + '_agree'], row[prefix + '_verdict']))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('root', type=Path, help='the sweep root holding block-* directories')
    parser.add_argument('--out', type=Path, help='where to write the CSVs; default the root')
    parser.add_argument('--factor', type=float, default=2.0,
                        help='standard errors a mean difference must clear for a verdict')
    parser.add_argument('--report', nargs='+',
                        default=['xyz_rms_mm', 'xyz_peak_mm', 'orientation_rms_mrad',
                                 'command_rate_rms_rad_s', 'recover_s',
                                 'cross_translation_rms_mm', 'applied_rms_nm'])
    parser.add_argument('--variants', nargs='+', default=list(MODES),
                        help='which variants to report, in order; default all five')
    parser.add_argument('--compare', nargs='+',
                        default=['gate_fix', 'gain_tune', 'sd_vs_leg'],
                        help='comparison prefixes to print; see COMPARISONS')
    arguments = parser.parse_args()
    unknown = [name for name in arguments.variants if name not in MODES]
    assert not unknown, 'not a known variant: %s' % unknown
    chosen = [entry for entry in COMPARISONS if entry[1] in arguments.compare]
    missing = set(arguments.compare) - {entry[1] for entry in chosen}
    assert not missing, 'not a known comparison prefix: %s' % sorted(missing)
    out = (arguments.out or arguments.root).resolve()
    out.mkdir(parents=True, exist_ok=True)

    runs, seen = read_runs(arguments.root, arguments.variants)
    if not runs:
        raise SystemExit('no block-*/<variant>/stage5-checks.csv under %s' % arguments.root)
    integrity(runs, seen, out/'stage5-integrity.csv')
    paired, dropped = pair(runs, arguments.variants)
    write(out/'stage5-paired.csv', paired)
    summary = summarise(paired, arguments.factor, arguments.variants)
    write(out/'stage5-summary.csv', summary)

    print('%d variant runs, %d paired (seed, case) rows, %d cases'
          % (len(seen), len(paired), len({row['case'] for row in paired})))
    for seed, mode, directory, count in seen:
        print('  seed %-9d %-8s %2d cases  %s' % (seed, mode, count, directory))
    if dropped:
        print('\nnot paired (%d):' % len(dropped))
        for line in dropped:
            print('  ' + line)
    for metric in arguments.report:
        for comparison in chosen:
            report(summary, metric, arguments.factor, comparison)
    print('\nwrote stage5-integrity.csv, stage5-paired.csv and stage5-summary.csv into %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main() or 0)
