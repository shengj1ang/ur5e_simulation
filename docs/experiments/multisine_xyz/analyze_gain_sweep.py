#!/usr/bin/env python3
"""Tabulate a rotation-weight scan written by `run_gain_sweep.sh`.

The scan is one variant at many weights, so it is not a paired comparison and
`analyze_stage5.py` is the wrong tool for it: that file pairs variants against
each other and would be asked to pair six readings of the same one. What a
scan needs is the metric against the weight, per case, with the weight the
block was actually launched at read back from the run rather than from the
directory name.

Each point's weight is taken from `run.json`'s `inertia_rotation_gain`, which
`verify_stage5_batch.py` reads off the running controller. A point whose
recorded weight disagrees with its directory is reported and dropped: that
means the launch did not take, and a scan that silently mislabels its own x
axis is worse than a scan that stops.

SELECTING A WEIGHT

The scan is read, not optimised. `--objective` names the case whose metric is
to be minimised and `--guard` the cases that must not get worse than they are
at the reference weight, which defaults to 1.0 - the shipped weight, and the
one the gate fix was measured at. The selected weight is the best objective
among the points that pass every guard, and the table prints every point so
the choice can be disagreed with.

A single seed cannot resolve a difference smaller than its own scatter, and
this scan runs one seed on purpose - it is for choosing, not for concluding.
Whatever it selects has to be re-measured on the held-out seeds before it is
reported as a benefit; see run_stage5_sweep.sh.

    python3 analyze_gain_sweep.py <sweep root> [--metric xyz_rms_mm]
        [--objective pulse_trans] [--guard mixed zero] [--reference 1.0]
"""

import argparse
import csv
import json
from pathlib import Path


def number(text):
    if text is None or text == '':
        return None
    try:
        return float(text)
    except ValueError:
        return None


def read_points(root):
    """[(weight, directory, {case: row})], ascending by weight."""
    points, bad = [], []
    for run in sorted(Path(root).glob('gain-*/block-*/*/run.json')):
        state = json.loads(run.read_text())
        summary = run.parent/'stage5-checks.csv'
        if not summary.exists():
            bad.append('%s has no stage5-checks.csv' % run.parent)
            continue
        with summary.open() as stream:
            rows = list(csv.DictReader(stream))
        if not rows:
            bad.append('%s wrote no rows' % run.parent)
            continue
        # gain-0.75/... -> 0.75. Compared against what the controller reported,
        # so a point that did not take its weight is dropped, not plotted.
        label = run.parent.parent.parent.name
        asked = number(label.split('gain-')[-1])
        got = number(str(state.get('inertia_rotation_gain')))
        if asked is None or got is None or abs(asked - got) > 1e-9:
            bad.append('%s is in directory %s but ran at weight %r'
                       % (run.parent, label, state.get('inertia_rotation_gain')))
            continue
        gate = state.get('rotation_gate')
        if gate != 'commanded':
            bad.append('%s ran at the %r gate, not commanded' % (run.parent, gate))
            continue
        points.append((asked, run.parent, {row['case']: row for row in rows}))
    points.sort(key=lambda point: point[0])
    return points, bad


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('root', type=Path)
    parser.add_argument('--metric', default='xyz_rms_mm')
    parser.add_argument('--objective', default='mixed',
                        help='the case whose metric is minimised. It has to be a '
                             'case that opens the commanded gate, or the weight '
                             'has nothing to act on - see run_gain_sweep.sh.')
    parser.add_argument('--guard', nargs='*', default=['rpy', 'pulse_rot'],
                        help='cases that must not worsen against --reference')
    parser.add_argument('--reference', type=float, default=1.0,
                        help='the weight the guards are judged against')
    parser.add_argument('--tolerance', type=float, default=0.0,
                        help='how much a guard may worsen, in the metric units')
    parser.add_argument('--out', type=Path, help='write the table here as CSV')
    arguments = parser.parse_args()

    points, bad = read_points(arguments.root)
    for line in bad:
        print('dropped: ' + line)
    if not points:
        raise SystemExit('no usable points under %s' % arguments.root)

    cases = []
    for _, _, rows in points:
        for case in rows:
            if case not in cases:
                cases.append(case)

    print('\n%s against the rotation weight, at the commanded gate, %d points'
          % (arguments.metric, len(points)))
    print('%-8s ' % 'weight' + ' '.join('%12s' % case for case in cases))
    table = []
    for weight, directory, rows in points:
        values = {case: number(rows.get(case, {}).get(arguments.metric)) for case in cases}
        print('%-8g ' % weight
              + ' '.join(('%12.4f' % values[case]) if values[case] is not None
                         else '%12s' % '-' for case in cases))
        table.append(dict(weight=weight, directory=str(directory),
                          **{case: ('' if values[case] is None else values[case])
                             for case in cases}))

    reference = next((row for row in table if abs(row['weight'] - arguments.reference) < 1e-9),
                     None)
    if reference is None:
        print('\nno point at the reference weight %g, so no guard can be judged'
              % arguments.reference)
        return
    print('\nguards judged against weight %g, tolerance %g'
          % (arguments.reference, arguments.tolerance))
    eligible = []
    for row in table:
        verdicts = []
        passes = True
        for case in arguments.guard:
            here, there = row.get(case), reference.get(case)
            if here == '' or there == '':
                verdicts.append('%s ?' % case)
                continue
            if here > there + arguments.tolerance:
                passes = False
                verdicts.append('%s +%.4f FAIL' % (case, here - there))
            else:
                verdicts.append('%s %+.4f' % (case, here - there))
        objective = row.get(arguments.objective)
        print('  weight %-6g %-12s %s'
              % (row['weight'],
                 ('%s %.4f' % (arguments.objective, objective))
                 if objective != '' else '%s -' % arguments.objective,
                 '  '.join(verdicts)))
        if passes and objective != '':
            eligible.append((objective, row['weight']))
    if eligible:
        best = min(eligible)
        print('\nselected weight %g: lowest %s (%.4f) among the %d point(s) passing '
              'every guard.\nRe-measure it on the held-out seeds before reporting it '
              'as a benefit.' % (best[1], arguments.objective, best[0], len(eligible)))
    else:
        print('\nno weight passes every guard: nothing to select')

    if arguments.out and table:
        with arguments.out.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(table[0]))
            writer.writeheader()
            writer.writerows(table)
        print('wrote %s' % arguments.out)


if __name__ == '__main__':
    main()
