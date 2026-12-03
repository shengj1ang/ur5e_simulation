#!/usr/bin/env python3
"""The Stage 5 condition grid, as waveform files the three modes all read.

Stage 4 compared `off`, `legacy` and `six_dof` on six stimuli, one run per
mode, and the one result that mattered - mixed motion - came out 9.34 mm for
legacy against 9.91 mm for six_dof. A single run per cell cannot say whether
that 6 % is the law or the draw, and it says nothing at all about the
frequencies, axes and transients the grid did not contain. This module is the
stimulus half of answering that: a grid of conditions, written to disk once
per seed block, read verbatim by all three modes.

WHY THE FILES ARE WRITTEN OUT RATHER THAN BUILT PER MODE

`multisine.py` draws every phase from `axis_seed(seed, index)`, so the same
configuration dictionary does give the same waveform on any machine and any
numpy. That makes a *rebuild* per mode defensible but not checkable. Writing
the YAML once per block and pointing all three modes at the same path makes
the shared disturbance an auditable fact: `verify_stage5_batch.py` records the
SHA-256 of every file it launches, and `analyze_stage5.py` refuses to pair
runs whose hashes disagree. The seed, the frequencies and the phases are then
identical across modes by construction rather than by argument.

This module imports no ROS - only numpy, through multisine.py - so the whole
grid can be generated and limit-checked on a laptop before any of it reaches
the simulator. `--preflight` does exactly that and is worth running after any
edit here: it is the difference between finding a mistyped amplitude now and
finding it forty minutes into a sweep.

WHAT IS IN THE GRID

Eighteen conditions in six families, each one a separate entry so that
`--cases` can select any subset:

  zero        no disturbance at all. The control: whatever error appears here
              is the plant, the solver and the hold, not the stimulus.
  translation single axis (x, y, z), two axes (xy) and three (xyz). Stage 4
              had only the three-axis case, so it could not show which axis
              carries a cross-axis error.
  rotation    single axis (roll, pitch, yaw), two (roll+pitch) and three
              (rpy). Rotation-only: the XYZ drives are still, and any base
              linear acceleration is the lever arm of the tilt.
  mixed       translation and rotation together, at two bands.
  pulse       a single smooth out-and-back excursion, translation or rotation.
              Transient rather than steady-state content; see PULSE below.
  frequency   xyz and mixed at a low and a high band, and xyz at the nominal
              band with a different phase draw. These are the held-out
              frequency combinations: nothing in Stages 1-4 was tuned or
              fitted against them.

BANDS

`BANDS` scales the nominal tone frequencies, which are the ones Stage 4 ran
and the ones the base-response correction in `gantry_disturbance.py` was
identified over (0.5 to 8 Hz). The low and high bands stay inside that
identification range, so the published base acceleration is as trustworthy
there as at nominal; a band reaching past 8 Hz would be corrected by
extrapolation and is deliberately not in the grid.

Amplitude is set per band rather than per case. A tone's acceleration goes as
f^2 at fixed displacement, so holding displacement fixed across bands would
put three times the acceleration into the high band and compare amplitude as
much as frequency. `BANDS` therefore carries a displacement for each band,
chosen so the commanded peak *acceleration* lands within about 15 % across
the three - the quantity both feedforward laws actually consume. The achieved
numbers are what `--preflight` prints, and they are recorded in the manifest.

PULSE

`multisine.py` generates sums of sinusoids and rejects `type` anything but
`multisine`, and its `duration` must be positive. A smooth pulse needs
neither a new waveform type nor an edit there: one tone per axis at
f = 1/(2*total), an explicit phase of 0 and `normalisation: none` give

    p(t) = e(t) * A * sin(pi * t / total)

with `e` the septic envelope. The sine supplies a single half cycle - up from
zero, back to zero - and the envelope makes position, velocity, acceleration
and jerk all start and stop at zero with no step. The result is one smooth
out-and-back excursion of amplitude A.

`normalisation: none` is load-bearing. Under the default `peak`, one tone
with phase 0 would be normalised against max|sin| over [0, duration], and
`duration` here is 0.1 s of envelope hold, so the divisor would be nearly
zero and the amplitude enormous. With `none`, `weights` *is* the tone
amplitude in metres or radians and nothing is inferred.

The pulse gets its own amplitudes, `pulse_translation` and `pulse_rotation`,
for the same reason the bands get theirs. A 1 s out-and-back excursion has an
effective frequency near 0.5 Hz, so at the steady cases' 6 mm it reaches only
a fifth of their acceleration and would barely engage either law - the test
would be of the gate, not of the model. The amplitudes below put its peak
acceleration alongside the nominal band's instead, which costs stroke: 14 mm
and 18 mrad against 6 mm and 8 mrad. Both stay inside the generator's limits,
the rotation one with 40 % of its 30 mrad stroke in hand.

SEEDS

A seed is the identity of a phase draw: `seed` feeds `axis_seed(seed, index)`
per axis, so changing it moves every phase and leaves every frequency alone.
`SEEDS[0]` is Stage 4's 60241, kept so the grid overlaps the archived runs;
the rest are held out. `xyz_phase` is the same frequencies as `xyz` at a
different draw within one block, which separates "a different phase draw" from
"a different block of the simulator" - two things a seed sweep alone conflates.

USAGE

    python3 cases_stage5.py --preflight
    python3 cases_stage5.py --write <dir> --seed 60241
    python3 cases_stage5.py --list
"""
import argparse
import csv
import hashlib
import importlib.util
import os
from pathlib import Path
import sys

# Nominal tone frequencies in Hz: Stage 4's gantry_multisine_6dof.yaml, which
# is also what the Stage 3 motion check and the archived paired runs used.
NOMINAL_TRANSLATION = {'x': (0.50, 1.25), 'y': (0.75, 1.50), 'z': (1.00, 1.75)}
NOMINAL_ROTATION = {'roll': (0.625, 1.125), 'pitch': (0.875, 1.375), 'yaw': (1.125, 1.625)}

# Per band: the factor on every nominal frequency, the translation peak
# displacement in m and the rotation peak displacement in rad.
#
# The displacements hold commanded peak acceleration roughly constant across
# the three bands rather than holding displacement constant - see the module
# docstring. `--preflight` prints what each one actually reaches; the values
# here were chosen from that output and the margins against the generator's
# own limits are reported there too.
BANDS = {
    'nominal': dict(factor=1.0, translation=0.006, rotation=0.008,
                    pulse_translation=0.014, pulse_rotation=0.018),
    'low': dict(factor=0.6, translation=0.016, rotation=0.022,
                pulse_translation=0.014, pulse_rotation=0.018),
    'high': dict(factor=1.8, translation=0.0019, rotation=0.0025,
                 pulse_translation=0.014, pulse_rotation=0.018),
}

# Stage 4's seed first, so one block of the grid overlaps the archived runs.
# The rest are held out: nothing in Stages 1-4 was fitted or tuned against
# them. Drawn once from /dev/urandom and then written down, because a seed
# chosen per run is not a seed anyone can hold out.
SEEDS = (60241, 7310411, 29185063)

# The steady-state cases: 1 s ramp in, 6 s hold, 1 s ramp out, scored over the
# hold. Stage 4's window, kept identical so its six cells stay comparable.
STEADY = dict(ramp_up=1.0, duration=6.0, ramp_down=1.0,
              score_start=1.0, score_duration=6.0)

# The pulse: 1 s of excursion, then 2 s of recovery, all of it scored. The
# envelope holds for 0.1 s so that `duration` is positive, which the generator
# requires; the shape is still a single bump. One second rather than longer
# because the acceleration of a fixed excursion goes as 1/total^2, and a
# slower pulse cannot reach the bands' acceleration within the stroke limit.
PULSE = dict(ramp_up=0.45, duration=0.1, ramp_down=0.45,
             score_start=0.0, score_duration=3.0)
PULSE_TOTAL = PULSE['ramp_up'] + PULSE['duration'] + PULSE['ramp_down']

RATE = 200.0

# Rotation's own limits, as RotationMultisine.default_limits sets them. Named
# here so the preflight can report the margin without importing the class.
ROTATION_LIMITS = dict(displacement=0.03, velocity=0.30, acceleration=3.0, jerk=36.0)

# (name, family, translation axes, rotation axes, band, kind, holdout)
#
# `holdout` says why a case is held out, for the Stage 6 split: '' for a case
# the earlier stages already exercised, 'band' for a frequency combination
# that is new here, 'phase' for a new draw at an old combination.
GRID = (
    ('zero',            'zero',        (),                 (),                              'nominal', 'steady', ''),

    ('trans_x',         'translation', ('x',),              (),                             'nominal', 'steady', ''),
    ('trans_y',         'translation', ('y',),              (),                             'nominal', 'steady', ''),
    ('trans_z',         'translation', ('z',),              (),                             'nominal', 'steady', ''),
    ('trans_xy',        'translation', ('x', 'y'),          (),                             'nominal', 'steady', ''),
    ('trans_xyz',       'translation', ('x', 'y', 'z'),     (),                             'nominal', 'steady', ''),

    ('roll',            'rotation',    (),                  ('roll',),                      'nominal', 'steady', ''),
    ('pitch',           'rotation',    (),                  ('pitch',),                     'nominal', 'steady', ''),
    ('yaw',             'rotation',    (),                  ('yaw',),                       'nominal', 'steady', ''),
    ('roll_pitch',      'rotation',    (),                  ('roll', 'pitch'),              'nominal', 'steady', ''),
    ('rpy',             'rotation',    (),                  ('roll', 'pitch', 'yaw'),       'nominal', 'steady', ''),

    ('mixed',           'mixed',       ('x', 'y', 'z'),     ('roll', 'pitch', 'yaw'),       'nominal', 'steady', ''),

    ('trans_xyz_low',   'frequency',   ('x', 'y', 'z'),     (),                             'low',     'steady', 'band'),
    ('trans_xyz_high',  'frequency',   ('x', 'y', 'z'),     (),                             'high',    'steady', 'band'),
    ('mixed_low',       'frequency',   ('x', 'y', 'z'),     ('roll', 'pitch', 'yaw'),       'low',     'steady', 'band'),
    ('mixed_high',      'frequency',   ('x', 'y', 'z'),     ('roll', 'pitch', 'yaw'),       'high',    'steady', 'band'),
    ('trans_xyz_phase', 'frequency',   ('x', 'y', 'z'),     (),                             'nominal', 'steady', 'phase'),

    ('pulse_trans',     'pulse',       ('x', 'y', 'z'),     (),                             'nominal', 'pulse',  'band'),
    ('pulse_rot',       'pulse',       (),                  ('roll', 'pitch', 'yaw'),       'nominal', 'pulse',  'band'),
)

# `trans_xyz_phase` re-draws at the same frequencies as `trans_xyz`. Folded
# into the block's seed rather than fixed, so the pair moves together from
# block to block and the comparison stays within-block.
PHASE_VARIANT_OFFSET = 977


def case_names():
    return tuple(entry[0] for entry in GRID)


def cases():
    """The grid as dictionaries, in run order."""
    return [dict(zip(('name', 'family', 'translation_axes', 'rotation_axes',
                      'band', 'kind', 'holdout'), entry)) for entry in GRID]


def build(case, seed):
    """One case's waveform configuration, as `gantry_disturbance.py` reads it.

    Returns None for `zero`, which launches no disturbance node at all.
    """
    if not case['translation_axes'] and not case['rotation_axes']:
        return None
    band = BANDS[case['band']]
    shape = PULSE if case['kind'] == 'pulse' else STEADY
    waveform_seed = seed + PHASE_VARIANT_OFFSET if case['holdout'] == 'phase' else seed

    config = {
        'type': 'multisine',
        'duration': shape['duration'],
        'ramp_up': shape['ramp_up'],
        'ramp_down': shape['ramp_down'],
        'rate': RATE,
        'envelope': 'septic',
        'seed': waveform_seed,
        'on_exceed': 'error',
    }

    if case['kind'] == 'pulse':
        # One half cycle over the whole window, phase pinned to zero, and the
        # weight read as the amplitude itself. See PULSE in the docstring.
        config['normalisation'] = 'none'
        tone = round(1.0 / (2.0 * PULSE_TOTAL), 6)
        if case['translation_axes']:
            config['axes'] = {axis: {'frequencies': [tone],
                                     'weights': [band['pulse_translation']],
                                     'phase': [0.0]}
                              for axis in case['translation_axes']}
        if case['rotation_axes']:
            config['rotation'] = {
                'limits': dict(ROTATION_LIMITS),
                'axes': {axis: {'frequencies': [tone],
                                'weights': [band['pulse_rotation']],
                                'phase': [0.0]}
                         for axis in case['rotation_axes']}}
        return config

    config['normalisation'] = 'peak'
    factor = band['factor']
    if case['translation_axes']:
        config['axes'] = {
            axis: {'amplitude': band['translation'],
                   'frequencies': [round(f*factor, 6) for f in NOMINAL_TRANSLATION[axis]]}
            for axis in case['translation_axes']}
    if case['rotation_axes']:
        config['rotation'] = {
            'limits': dict(ROTATION_LIMITS),
            'axes': {axis: {'amplitude': band['rotation'],
                            'frequencies': [round(f*factor, 6) for f in NOMINAL_ROTATION[axis]]}
                     for axis in case['rotation_axes']}}
    return config


def _multisine():
    """multisine.py, imported by path: it is a script in another package."""
    here = Path(__file__).resolve()
    path = here.parents[3]/'sim'/'sim_bringup'/'scripts'/'multisine.py'
    if not path.exists():                       # an installed or overlaid tree
        for candidate in sys.path:
            option = Path(candidate)/'multisine.py'
            if option.exists():
                path = option
                break
    spec = importlib.util.spec_from_file_location('multisine', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def digest(text):
    return hashlib.sha256(text.encode()).hexdigest()


def peaks(config, module):
    """Commanded peak displacement, velocity, acceleration and jerk per group.

    Returns {'translation': {...}, 'rotation': {...}} over whichever groups
    the configuration drives, taking the generator's own upper bounds - the
    ones its limit check applies - rather than a sampled maximum.

    Cast to plain floats on the way out. The bounds arrive as numpy scalars,
    csv stringifies those happily and yaml.safe_dump refuses them outright,
    so leaving them as they come writes the CSV and then dies on the manifest.
    """
    linear, angular = module.run_waveforms(config)
    out = {}
    for group, wave in (('translation', linear), ('rotation', angular)):
        if wave is None:
            continue
        upper = wave.report.upper_bounds
        out[group] = {name: float(max(axis[name] for axis in upper.values()))
                      for name in module.LIMIT_NAMES}
        out[group]['limits'] = {name: (None if value is None else float(value))
                                for name, value in wave.report.limits.items()}
    return out


def write(directory, seed, selected=None):
    """Write every case's YAML plus a manifest. Returns the manifest rows."""
    import yaml
    module = _multisine()
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    rows = []
    for case in cases():
        if selected and case['name'] not in selected:
            continue
        shape = PULSE if case['kind'] == 'pulse' else STEADY
        config = build(case, seed)
        row = dict(case)
        row.update(seed=seed, score_start=shape['score_start'],
                   score_duration=shape['score_duration'],
                   stimulus_duration=shape['ramp_up'] + shape['duration'] + shape['ramp_down'],
                   translation_axes=' '.join(case['translation_axes']),
                   rotation_axes=' '.join(case['rotation_axes']))
        if config is None:
            row.update(config_file='', config_sha256='', waveform_seed='',
                       translation_peak_m='', rotation_peak_rad='',
                       translation_peak_accel='', rotation_peak_accel='')
        else:
            # sort_keys for a byte-stable file: the hash is the identity of the
            # disturbance and has to survive a dictionary reordering.
            #
            # write_bytes, not write_text, so the file on disk *is* the bytes
            # that were hashed. A text write on Windows turns every newline
            # into CRLF, which leaves config_sha256 - taken from the string -
            # disagreeing with sha256 of the file, and
            # verify_stage5_batch.py compares exactly those two. Generated on
            # Linux the two happen to agree, so the trap only springs for
            # whoever next writes a manifest on a laptop.
            text = yaml.safe_dump(config, sort_keys=True, default_flow_style=False)
            path = directory/(case['name'] + '.yaml')
            path.write_bytes(text.encode())
            measured = peaks(config, module)
            row.update(config_file=path.name, config_sha256=digest(text),
                       waveform_seed=config['seed'],
                       translation_peak_m=measured.get('translation', {}).get('displacement', ''),
                       rotation_peak_rad=measured.get('rotation', {}).get('displacement', ''),
                       translation_peak_accel=measured.get('translation', {}).get('acceleration', ''),
                       rotation_peak_accel=measured.get('rotation', {}).get('acceleration', ''))
        rows.append(row)

    fields = ['name', 'family', 'band', 'kind', 'holdout', 'seed', 'waveform_seed',
              'translation_axes', 'rotation_axes', 'score_start', 'score_duration',
              'stimulus_duration', 'config_file', 'config_sha256',
              'translation_peak_m', 'rotation_peak_rad',
              'translation_peak_accel', 'rotation_peak_accel']
    with (directory/'manifest.csv').open('w', newline='\n') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator='\n')
        writer.writeheader()
        writer.writerows([{k: row[k] for k in fields} for row in rows])
    (directory/'manifest.yaml').write_bytes(
        yaml.safe_dump(dict(seed=seed, rate=RATE, bands=BANDS,
                            cases=[{k: row[k] for k in fields} for row in rows]),
                       sort_keys=False).encode())
    return rows


def preflight(seeds=SEEDS):
    """Generate every case at every seed and report the commanded peaks.

    Nothing here touches ROS or the simulator, so a limit breach, a mistyped
    amplitude or an impossible band is found in a second rather than in the
    middle of a sweep. Exits non-zero if any case fails to generate.
    """
    module = _multisine()
    bad = []
    print('%-17s %-7s %-6s %9s %9s %9s %9s  %s'
          % ('case', 'band', 'group', 'disp', 'vel', 'accel', 'jerk', 'worst margin'))
    for seed in seeds:
        print('-- seed %d' % seed)
        for case in cases():
            config = build(case, seed)
            if config is None:
                print('%-17s %-7s %-6s %9s' % (case['name'], case['band'], '-', 'no stimulus'))
                continue
            try:
                measured = peaks(config, module)
            except Exception as error:                      # ConfigError or LimitError
                bad.append('%s at seed %d: %s' % (case['name'], seed, error))
                print('%-17s %-7s FAILED  %s' % (case['name'], case['band'], error))
                continue
            for group, values in measured.items():
                limits = values['limits']
                margin = min((limits[n] - values[n])/limits[n]
                             for n in module.LIMIT_NAMES if limits.get(n))
                worst = min(((limits[n] - values[n])/limits[n], n)
                            for n in module.LIMIT_NAMES if limits.get(n))[1]
                print('%-17s %-7s %-6s %9.5f %9.4f %9.4f %9.3f  %5.1f%% on %s'
                      % (case['name'], case['band'], group[:6], values['displacement'],
                         values['velocity'], values['acceleration'], values['jerk'],
                         100*margin, worst))
                if margin < 0.0:
                    bad.append('%s/%s at seed %d passes its %s limit'
                               % (case['name'], group, seed, worst))
    if bad:
        print('\nFAILED:')
        for line in bad:
            print('  ' + line)
        return 1
    print('\n%d cases x %d seeds generate within their limits'
          % (len(cases()), len(seeds)))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--write', type=Path, help='directory to write the waveform files into')
    parser.add_argument('--seed', type=int, default=SEEDS[0])
    parser.add_argument('--cases', nargs='+', choices=case_names())
    parser.add_argument('--preflight', action='store_true',
                        help='generate every case at every seed and report the peaks')
    parser.add_argument('--list', action='store_true')
    arguments = parser.parse_args()

    if arguments.list:
        for case in cases():
            print('%-17s %-11s %-7s %-6s %-6s %s %s'
                  % (case['name'], case['family'], case['band'], case['kind'],
                     case['holdout'] or '-', ' '.join(case['translation_axes']) or '-',
                     ' '.join(case['rotation_axes']) or '-'))
        return 0
    if arguments.preflight:
        return preflight()
    if arguments.write:
        rows = write(arguments.write, arguments.seed, arguments.cases)
        print('wrote %d cases at seed %d into %s'
              % (len(rows), arguments.seed, arguments.write))
        return 0
    parser.error('give --write, --preflight or --list')


if __name__ == '__main__':
    sys.exit(main() or 0)
