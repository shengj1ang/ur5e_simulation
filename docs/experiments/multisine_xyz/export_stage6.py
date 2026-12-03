#!/usr/bin/env python3
"""Stage 6: a reproducible training-data export from Stage 5's runs.

    export_stage6.py <sweep root> --out <dir> [--holdout seed:29185063 ...]

Stage 5 wrote four raw traces per (seed, case, mode), each on its own clock
and its own rate. This turns them into one timestamp-aligned table per run,
writes down every field's unit and frame, and splits the set into train and
test by whole condition. It trains nothing: that waits for the learning code.

WHAT ONE EXPORTED RUN IS

A condition is a (seed, case) pair - one waveform, one scoring window. A run
is a condition driven in one of the three modes. The three modes of a
condition are the same disturbance applied to the same plant with only the
feedforward law changed, so they are the comparison the data exists to
support, and they are never separated by the split; see THE SPLIT below.

ALIGNMENT

The four streams run at 200 Hz (fitted base state), 125 Hz (controller
diagnostics) and 50 Hz (ground-truth pose and /joint_states - not the 150 Hz
its publish_rate asks for). They are resampled onto one grid, by default
200 Hz, over the interval all four cover.

The hold is causal and zero-order: the value at grid time t is the last
sample readable by t. Nothing is interpolated, because a learner fed
interpolated state is fed information from the future, and nothing is
averaged, because these are the values a controller running at t could
actually have read. What that costs is recorded rather than hidden: every
stream carries an `age_*` channel giving the seconds between the grid point
and the sample held there, so a consumer can see how stale each input was and
drop grid points where it matters.

READABLE BY t IS NOT STAMPED BEFORE t

For three of the four streams those are the same thing. For the fitted base
state they are not, and the difference is 35 ms.

base_motion_state.py fits a quadratic over a window of pose samples and
publishes the *centre* one, carrying that centre sample's own Gazebo stamp.
That is the right stamp - the fit is symmetric about it, so its group delay
there is zero at every frequency, which is why the node is built that way -
but the message cannot exist until the newest sample in the window has
arrived, (window-1)/2 samples after the centre. At the shipped window of 15
and a 200 Hz pose stream that is 7 samples: 35 ms.

So holding the base state on its stamp hands the consumer base state from
35 ms in its future. On this grid that is seven rows of it, and it is exactly
the quantity a learner would exploit and a controller could not. The hold
therefore takes the last base sample whose stamp is <= t - lag, with the lag
measured from the stream's own median step so it follows the real rate. Two
channels report what is left, because the two questions have different
answers: `age_base` is how old the state is (t minus its stamp, the fit lag
included, so it does not go below the lag), and `age_base_available` is how
long it had been readable (`age_base` minus the lag, bounded by the grid step
like the other streams). `--base-fit-lag 0` restores the old behaviour for
comparison; `index.csv` records the lag each run was exported with.

The grid spans the whole run, ramps included, and a `scored` flag marks the
window Stage 5 scored. Whether to train on the ramps is the consumer's
choice; dropping them here would throw the data away.

THE COMMANDED DISTURBANCE

The realised disturbance is in the base-state channels. The commanded one is
not a trace at all: it is a deterministic function of the manifest, which
Stage 5 hashes into every row. `--with-command` regenerates it through the
same multisine code that drove the run and lays it on the grid, keyed to the
`stimulus_t0` the harness recorded. Where there is no `stimulus_t0` - the
`zero` case has no stimulus, and the first sweep predates the column - those
channels are written as NaN rather than guessed at.

THE SPLIT

Split by whole condition, never by row and never by run:

  - Every row of a condition lands on one side. A window sampled at 200 Hz
    has neighbouring rows that are nearly the same state; splitting rows
    would put near-duplicates on both sides and the test score would mean
    nothing.
  - All three modes of a condition land on the same side. They share a
    waveform, a seed and a latched target, so a model that had seen `off` on
    a condition has already seen that condition's disturbance and most of its
    plant response; scoring it on `six_dof` of the same condition would be
    scoring it on data it has effectively seen.

`--holdout` takes `seed:N`, `case:NAME`, `family:translation|rotation|mixed|...`
(the disturbance type), `band:nominal|low|high`, `kind:steady|pulse`,
`axis:x|roll|...` and `reserved:band|phase|any`, and may
be repeated; a condition matching any rule goes to test, and the rules replace
the default rather than adding to it. The default is the reserved seed 29185063
alone - a 1-in-3 split in which every phase draw in the test set is unseen.
Holding out the reserved conditions as well would put 29 of 57 conditions in
test, which is not a training split, so those are rules instead.

WHAT IS EXCLUDED, AND WHY IT IS EXPORTED ANYWAY

A run joins the split only if Stage 5 marked its case `case_clean=1`. The one
thing that fails that test is the six_dof `rotation_excited` latch-up, which
is a real property of the law and not a bad measurement - so those runs are
still written, under `unclean/`, and listed with a reason. They belong in a
study of the law. They do not belong in a training set whose rows are meant
to describe ordinary operation.
"""

import argparse
import ast
import csv
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import numpy as np
import yaml

# The arm, in the order the controller's six-vectors use. Matches JOINTS in
# verify_stage5_batch.py and verify_six_dof_feedforward.py.
ARM_JOINTS = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
              'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
# The gantry. r_joint is yaw; there is no yaw_joint.
GANTRY_JOINTS = ('x_joint', 'y_joint', 'z_joint',
                 'r_joint', 'pitch_joint', 'roll_joint')

W = 'world (Gazebo inertial frame)'
B = 'base_link (arm root, rotates with the gantry attitude)'
J = 'joint space, arm_joints order'
G = 'joint space, gantry_joints order'

# name -> (unit, frame, note), written out as schema.yaml so the units and
# frames travel with the arrays instead of living only in this file.
SCHEMA = {
    't':                  ('s', 'run clock (/clock, simulated)', 'grid time from the run start, uniform at grid_rate_hz'),
    'scored':             ('bool', '-', '1 inside the window Stage 5 scored, 0 in the ramps. index.csv column scored_from says whether this is the recorded window or a whole-run fallback'),
    'age_base':           ('s', '-', 'age of the base state held at t: t minus '
                                     'that sample\'s own stamp. Includes the fit '
                                     'lag, so it does not go below it'),
    'age_base_available': ('s', '-', 'how long that base sample had been readable '
                                     'at t: age_base minus the fit lag'),
    'age_ee':             ('s', '-', 'staleness of the pose sample held at t'),
    'age_controller':     ('s', '-', 'staleness of the diagnostics sample held at t'),
    'age_joints':         ('s', '-', 'staleness of the /joint_states sample held at t'),

    'base_position':      ('m', W, 'fitted gantry position, from the symmetric pose fit'),
    'base_quat':          ('-', W + ' -> ' + B, 'xyzw, fitted base attitude'),
    'base_velocity':      ('m/s', W, 'fitted'),
    'base_omega':         ('rad/s', W, 'fitted angular velocity'),
    'base_accel':         ('m/s^2', B, 'fitted linear acceleration, base-resolved'),
    'base_alpha':         ('rad/s^2', W, 'fitted angular acceleration'),
    'base_valid':         ('bool', '-', 'the fit reported acceleration_valid'),

    'ee_position':        ('m', W, 'ground-truth tool pose, /ee_pose_ground_truth'),
    'ee_quat':            ('-', W, 'xyzw'),
    'ee_linear':          ('m/s', W, 'ground-truth tip linear velocity'),
    'ee_angular':         ('rad/s', W, 'ground-truth tip angular velocity'),
    'ee_position_error':  ('m', W, 'ee_position minus the target latched for that run'),
    'ee_rotation_error':  ('rad', W, 'axis*angle of ee_quat relative to the '
                                    'attitude this run latched and was scored '
                                    'against: held.target_quaternion from its '
                                    'conditions.yaml. See notes.target'),

    'arm_position':       ('rad', J, 'measured, /joint_states'),
    'arm_velocity':       ('rad/s', J, 'AS REPORTED and known wrong - see notes.unreliable'),
    'arm_velocity_diff':  ('rad/s', J, 'differenced from arm_position; train on this one'),
    'arm_effort':         ('N*m', J, 'measured'),
    'gantry_position':    ('m for x/y/z, rad for r/pitch/roll', G, 'measured'),
    'gantry_velocity':    ('m/s or rad/s', G, 'AS REPORTED - see notes.unreliable'),
    'gantry_effort':      ('N for x/y/z, N*m for r/pitch/roll', G, 'measured'),

    'ff_translation':     ('N*m', J, 'weighted translation term of the feedforward'),
    'ff_tool':            ('N*m', J, 'weighted tool term (six_dof only)'),
    'ff_field':           ('N*m', J, 'weighted field term (six_dof only)'),
    'ff_tilt':            ('N*m', J, 'weighted tilt term (six_dof only)'),
    'ff_bounded':         ('N*m', J, 'the four terms summed and bounded: what was applied'),
    'ff_offset':          ('rad', J, 'the joint offset the feedforward injected'),
    'cmd_nominal':        ('rad', J, 'the controller position command before feedforward'),
    'cmd_feedback':       ('rad', J, 'the feedback part of the command'),
    'cmd_final':          ('rad', J, 'the command actually sent - the control output'),
    'flag_active':        ('bool', '-', 'feedforward active this cycle'),
    'flag_attitude_fresh': ('bool', '-', 'base attitude within max_base_rotation_age'),
    'flag_rotation_excited': ('bool', '-', 'the rate-deadband gate; see notes.latch'),
    'flag_angular_target_fresh': ('bool', '-', 'a commanded angular target was fresh'),

    # --with-command only. Evaluated analytically at each grid time rather
    # than resampled: the waveform is a closed-form function of t, so this is
    # the command exactly, with no hold error. Zero outside the stimulus.
    'cmd_base_displacement': ('m', W, 'commanded gantry displacement, x/y/z'),
    'cmd_base_velocity':  ('m/s', W, 'commanded gantry velocity, x/y/z'),
    'cmd_base_accel':     ('m/s^2', W, 'commanded gantry acceleration, x/y/z'),
    'cmd_rot_angle':      ('rad', W, 'commanded attitude, intrinsic roll/pitch/yaw'),
    'cmd_rot_rate':       ('rad/s', W, 'commanded attitude rate, roll/pitch/yaw'),
    'cmd_rot_accel':      ('rad/s^2', W, 'commanded attitude acceleration, roll/pitch/yaw'),
}

NOTES = {
    'unreliable': (
        'The velocity field of /joint_states disagrees with the position beside '
        'it by two orders of magnitude: shoulder_pan reported 7.38 rad/s RMS '
        'while its own position moved 14.6 mrad peak-to-peak over the same '
        'window, which differences to 0.0504 rad/s. arm_velocity and '
        'gantry_velocity are exported as measured so the fault stays visible; '
        'train on arm_velocity_diff.'),
    'latch': (
        'flag_rotation_excited is a bare deadband on the measured base rate '
        '(|omega| > 0.025 rad/s) with no hysteresis and no requirement that a '
        'rotation was ever commanded, so it can be satisfied by the base motion '
        'the law itself causes. In the first Stage 5 sweep it latched true for '
        '86.6 per cent of the zero case in two of three seeds, with nothing '
        'commanded to rotate, sustaining a 2.81 Hz 3 mrad limit cycle on the '
        "law's own reaction torque. The sweep this export reads shows 0.0 per "
        'cent and exactly zero applied torque in that case, because the harness '
        'now holds the base under a position loop until the case starts, which '
        'removes the kick that a case with no stimulus would otherwise get. '
        'The law is unchanged and the latch is not gone: on the '
        'high-excitation cases the stimulus supplies the kick, and six_dof has '
        'been measured holding 40-46 mrad/s at decay 0.99-1.06 through 8 s of '
        'closed-loop position hold, which a ringdown would not survive. The '
        'LATCH check below catches it where it drives a case that commands no '
        'rotation; the START MISMATCH check catches it where it leaves one '
        'mode of a condition in a state the others are not in.'),
    'quarantine': (
        'Two checks keep runs out of the split. LATCH: gate activity or applied '
        'torque in a case whose waveform drives nothing - no run in this export '
        'trips it. START MISMATCH: the three modes of a condition beginning from '
        'base rates that differ by more than 10 mrad/s, where a paired '
        'difference is no longer attributable to the law - 7 conditions, 21 '
        'runs, 7 of the 12 conditions in the grid block ranked highest by base '
        'acceleration. What left those modes in motion is not determinable '
        'from this sweep, which recorded the level of the pre-case base rate '
        'but not its trend; separating the six_dof latch from a ringdown needs '
        'the trend. The quarantine does not depend on the answer. '
        'Quarantined runs '
        'are exported under unclean/ with the reason in index.csv, because they '
        'are a real property of the law and belong in a study of it, just not '
        'in a training set meant to describe ordinary operation.'),
    'sag': (
        'The gantry z drive is velocity-commanded with no position loop behind '
        'it and sinks at a constant 0.1038 mm/s under gravity. Sweeps run with '
        'the harness re-home start every case within 20 um of the run\'s '
        'nominal pose; the sag still runs during a case, about 0.9 mm over 9 s, '
        'identically in all three modes.'),
    'target': (
        'Each mode run latches and is scored against its own handover pose, so '
        'ee_position_error and ee_rotation_error are relative to that run\'s '
        'target, not to a target shared across modes. Pinning one mode\'s pose '
        'onto the others was measured to inject up to 4.45 mm of standing '
        'error. Both components come from the same place the harness scored '
        'against - the position from stage5-checks.csv, the attitude from '
        'held.target_quaternion in conditions.yaml - so the exported error is '
        'the scored error and not a second opinion about it. index.csv carries '
        'the orientation RMS recomputed from this channel beside the harness\'s '
        'own, and checks.json the worst disagreement between them; on the '
        'sweeps checked that is resampling noise, not a difference of '
        'definition.'),
    'base_fit_lag': (
        'The fitted base state is held on when it became readable, not on the '
        'stamp it carries: the fit publishes its window\'s centre sample, '
        '(window-1)/2 samples before its newest, so the stamp is 35 ms in the '
        'past at the shipped window of 15 and 200 Hz. age_base is measured '
        'from the stamp and so starts at the lag; age_base_available is '
        'measured from readability and is bounded by the grid step. The other '
        'three streams are direct measurements with no fit behind them and '
        'carry no lag.'),
}

MODES = ('off', 'legacy', 'six_dof')

# Thresholds for cleanliness(); see that function for where they come from.
LATCH_TORQUE_NM = 1e-3          # NEGLIGIBLE, as Stage 4 defines it
LATCH_GATE_PCT = 1.0            # rotation_excited true at all, with nothing asking
START_SPREAD_MRAD_S = 10.0
# A ringdown's late half is under its early half; a latch holds level. The
# gap is narrower than it first looked. Measured latches read 0.99, 1.00 and
# 1.06. Ordinary ringdowns read 0.31-0.87, but `mixed_low` decays so slowly
# that it reached 0.95 in `off` - a mode with no feedforward at all, which
# cannot latch - so a bound at 0.9 would have called that one a latch. 0.98
# sits above every decay measured in a mode that cannot latch and below every
# latch measured. Paired with a rate bound, because a quiet base's ratio also
# hovers near 1: there is nothing decaying, so the ratio is noise over noise.
LATCH_DECAY = 0.98
LATCH_RATE_MRAD_S = 15.0      # cross-mode spread of the pre-case base rate

# Filled from --multisine; see find_multisine().
MULTISINE = {'path': ''}


def _delta(mine, theirs):
    """mine - theirs, or '' when either is missing. Both are strings or floats."""
    try:
        return round(float(mine) - float(theirs), 4)
    except (TypeError, ValueError):
        return ''


def _number(row, field, default=float('nan')):
    """A float out of a CSV cell, or `default` for a blank or a word."""
    try:
        return float(row.get(field, ''))
    except (TypeError, ValueError):
        return default


def digest(array):
    """A stable short hash of an array's bytes, for the integrity manifest."""
    data = np.ascontiguousarray(np.nan_to_num(array, nan=0.0), dtype=np.float64)
    return hashlib.sha256(data.tobytes()).hexdigest()[:16]


def read_trace(path):
    """One raw trace as a list of dicts, with Python literals parsed."""
    rows = []
    with open(path, newline='') as stream:
        for row in csv.DictReader(stream):
            parsed = {}
            for key, value in row.items():
                if value in ('', None):
                    parsed[key] = None
                    continue
                try:
                    parsed[key] = ast.literal_eval(value)
                except (ValueError, SyntaxError):
                    parsed[key] = value            # status, mode: plain strings
            rows.append(parsed)
    return rows


def column(rows, field, width=None):
    """A (N,) or (N, width) float array out of a parsed trace."""
    values = [row.get(field) for row in rows]
    if width is None:
        out = []
        for value in values:
            if isinstance(value, bool):
                out.append(1.0 if value else 0.0)
            elif value is None:
                out.append(np.nan)
            else:
                try:
                    out.append(float(value))
                except (TypeError, ValueError):
                    out.append(np.nan)
        return np.asarray(out)
    table = np.full((len(values), width), np.nan)
    for i, value in enumerate(values):
        if value is None:
            continue
        for k in range(min(width, len(value))):
            table[i, k] = float(value[k])
    return table


def hold(grid, stamps, values, lag=0.0):
    """Causal zero-order hold, plus the age of the sample held.

    `lag` is how long after its own stamp a sample becomes readable, so the
    value at grid time t is the last one stamped at or before t - lag. It is
    zero for a directly measured stream and the fit delay for the base state;
    see base_fit_lag().

    Returns (resampled, age), where age is t minus the held sample's own
    stamp and therefore never less than `lag`. Grid points before the first
    readable sample get NaN and a NaN age rather than the first value, so an
    unfilled start cannot be mistaken for data.
    """
    index = np.searchsorted(stamps, grid - lag, side='right') - 1
    good = index >= 0
    age = np.full(len(grid), np.nan)
    age[good] = grid[good] - stamps[index[good]]
    out = np.full((len(grid),) + values.shape[1:], np.nan)
    out[good] = values[index[good]]
    return out, age


def base_fit_lag(stamps, arguments):
    """How long after its own stamp a fitted base sample becomes readable.

    base_motion_state.py publishes the centre of its fit window stamped with
    that centre sample's own stamp, so the message is (window-1)/2 input
    samples younger than the stamp says. Taken from the stream's own median
    step rather than an assumed 200 Hz, so a sweep recorded at another rate
    gets the right lag; --base-fit-lag overrides it outright, and 0 restores
    stamp alignment.
    """
    if arguments.base_fit_lag is not None:
        return max(0.0, float(arguments.base_fit_lag))
    if len(stamps) < 2:
        return 0.0
    step = float(np.median(np.diff(stamps)))
    if not np.isfinite(step) or step <= 0.0:
        return 0.0
    return (arguments.base_fit_window//2)*step


def load_target(run_dir):
    """The attitude this run latched and was scored against, or None.

    verify_stage5_batch.py writes the handover pose to conditions.yaml and
    scores orientation_rms_mrad against held.target_quaternion. Reading that
    same quaternion here makes the exported orientation error the scored
    orientation error, rather than one measured from whichever pose happened
    to align first - which is the handover attitude only up to however far
    the arm had already moved by the first grid point the four streams share.
    """
    path = run_dir/'conditions.yaml'
    if not path.exists():
        return None
    try:
        data = yaml.safe_load(path.read_text()) or {}
    except (yaml.YAMLError, OSError):
        return None
    # `held` is what the run was scored against; it equals `measured` unless
    # the run was pinned. `reference` is another run's and is never used here.
    for key in ('held', 'measured'):
        value = (data.get(key) or {}).get('target_quaternion')
        if not value or len(value) != 4:
            continue
        quaternion = np.asarray(value, dtype=float)
        norm = float(np.linalg.norm(quaternion))
        if np.isfinite(norm) and norm > 1e-9:
            return quaternion/norm
    return None


def rotation_error(quats, target):
    """axis*angle of each quaternion relative to `target`. xyzw in, rad out."""
    tx, ty, tz, tw = target
    x2, y2, z2, w2 = -tx, -ty, -tz, tw          # conj(target)
    x1, y1, z1, w1 = quats[:, 0], quats[:, 1], quats[:, 2], quats[:, 3]
    w = w1*w2 - x1*x2 - y1*y2 - z1*z2
    x = w1*x2 + x1*w2 + y1*z2 - z1*y2
    y = w1*y2 - x1*z2 + y1*w2 + z1*x2
    z = w1*z2 + x1*y2 - y1*x2 + z1*w2
    sign = np.where(w < 0, -1.0, 1.0)           # shortest arc
    w, x, y, z = w*sign, x*sign, y*sign, z*sign
    vector = np.stack([x, y, z], axis=1)
    norm = np.linalg.norm(vector, axis=1)
    angle = 2*np.arctan2(norm, np.clip(w, -1.0, 1.0))
    safe = np.where(norm > 1e-12, norm, 1.0)
    scale = np.where(norm > 1e-12, angle/safe, 0.0)
    return vector*scale[:, None]


def joint_block(rows, names):
    """Pick named joints out of /joint_states, which mixes arm and gantry.

    The three prismatic drives publish m/s and N into the same arrays the arm
    publishes rad/s and N*m, so this indexes by name per message rather than
    by position.
    """
    out = {}
    for field in ('position', 'velocity', 'effort'):
        table = np.full((len(rows), len(names)), np.nan)
        for i, row in enumerate(rows):
            values = row.get(field) or []
            places = dict(zip(row.get('name') or [], values))
            for k, name in enumerate(names):
                if name in places:
                    table[i, k] = float(places[name])
        out[field] = table
    return out


def differentiate(stamps, values):
    """Central difference, edges one-sided. See notes.unreliable."""
    out = np.zeros_like(values)
    if len(stamps) < 3:
        return out
    dt = np.gradient(stamps)
    dt = np.where(dt == 0, np.nan, dt)
    for k in range(values.shape[1]):
        out[:, k] = np.gradient(values[:, k])/dt
    return out


def load_checks(run_dir):
    """Stage 5's per-case metrics for one mode run, keyed by case."""
    path = run_dir/'stage5-checks.csv'
    if not path.exists():
        return {}
    with open(path, newline='') as stream:
        return {row['case']: row for row in csv.DictReader(stream)}


def find_multisine():
    """Locate the waveform generator that drove the runs.

    The same file the disturbance node imports, so a regenerated command is
    the command and not a reimplementation of it. Tried in order: an explicit
    --multisine, the installed sim_bringup package, then the tree this script
    sits in.
    """
    if MULTISINE['path']:
        return Path(MULTISINE['path'])
    try:
        import rospkg
        candidate = Path(rospkg.RosPack().get_path('sim_bringup'))/'scripts'/'multisine.py'
        if candidate.exists():
            return candidate
    except Exception:
        pass
    here = Path(__file__).resolve()
    for parent in here.parents:
        candidate = parent/'sim'/'sim_bringup'/'scripts'/'multisine.py'
        if candidate.exists():
            return candidate
    return None


def commanded(case, manifest_dir, grid, stimulus_t0, default_rate):
    """Regenerate the commanded disturbance and evaluate it on the grid.

    Returns six (N, 3) arrays: translation displacement/velocity/acceleration
    over x/y/z, then attitude angle/rate/acceleration over roll/pitch/yaw.

    This is the one input that does not have to be measured. The waveform is a
    closed-form function of time, deterministic in the manifest and its seed -
    which Stage 5 hashes into every row - so it is evaluated directly at each
    grid time rather than resampled from a trace. No hold error, and no
    dependence on what any publisher managed to send.

    Zero outside the stimulus window, which is what was commanded there. All
    NaN when there is nothing to regenerate: the `zero` case has no config,
    and a sweep predating the stimulus_t0 column cannot be keyed to.
    """
    blank = np.full((len(grid), 3), np.nan)
    nothing = (blank,)*6
    config_file = (case or {}).get('config_file') or ''
    if not config_file:
        return nothing
    try:
        origin = float(stimulus_t0)
    except (TypeError, ValueError):
        return nothing
    source = Path(manifest_dir).resolve()
    script = find_multisine()
    if script is None:                      # no copy of the generator to hand
        return nothing
    spec = importlib.util.spec_from_file_location('multisine_stage6', script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    config = yaml.safe_load((source/config_file).read_text())
    linear, angular = module.run_waveforms(config)

    times = grid - origin
    def evaluate(wave, axes):
        if wave is None:
            return (np.zeros((len(grid), 3)),)*3
        names = list(wave.axis_names)
        sample = wave(times)
        out = []
        for table in (sample.position, sample.velocity, sample.acceleration):
            picked = np.zeros((len(grid), 3))
            for k, axis in enumerate(axes):
                if axis in names:
                    picked[:, k] = table[:, names.index(axis)]
            out.append(picked)
        return tuple(out)

    return evaluate(linear, ('x', 'y', 'z')) + evaluate(angular, ('roll', 'pitch', 'yaw'))


def export_run(block, mode, case_name, case, checks, arguments):
    """One (seed, case, mode) run -> arrays, or (None, reason)."""
    run_dir = block/mode
    paths = {kind: run_dir/('%s-%s.csv' % (case_name, kind))
             for kind in ('ee', 'base', 'controller', 'joints')}
    missing = sorted(k for k, p in paths.items() if not p.exists())
    if missing:
        return None, 'missing traces: ' + ','.join(missing), {}

    ee = read_trace(paths['ee'])
    base = read_trace(paths['base'])
    diag = read_trace(paths['controller'])
    joints = read_trace(paths['joints'])
    if min(len(ee), len(base), len(diag), len(joints)) < 10:
        return None, 'a trace is too short to align', {}

    ee_t = column(ee, 'stamp')
    base_t = column(base, 'stamp')
    diag_t = column(diag, 'stamp')
    joint_t = column(joints, 'stamp')
    arm = joint_block(joints, ARM_JOINTS)
    gantry = joint_block(joints, GANTRY_JOINTS)

    start = max(ee_t[0], base_t[0], diag_t[0], joint_t[0])
    end = min(ee_t[-1], base_t[-1], diag_t[-1], joint_t[-1])
    if not end > start:
        return None, 'the four traces do not overlap', {}
    grid = np.arange(start, end, 1.0/arguments.rate)
    if len(grid) < 10:
        return None, 'overlap too short at this rate', {}

    row = checks.get(case_name, {})

    def number(field, default=np.nan):
        try:
            return float(row.get(field, ''))
        except (TypeError, ValueError):
            return default

    arrays = {'t': grid - grid[0]}

    # The one stream that is fitted rather than measured, and so the one
    # whose stamp is older than the moment it could be read. See the module
    # docstring, READABLE BY t IS NOT STAMPED BEFORE t.
    lag = base_fit_lag(base_t, arguments)
    age_base = None
    for field, width, key in (('position', 3, 'base_position'),
                              ('quaternion', 4, 'base_quat'),
                              ('velocity', 3, 'base_velocity'),
                              ('omega', 3, 'base_omega'),
                              ('acceleration', 3, 'base_accel'),
                              ('alpha', 3, 'base_alpha')):
        arrays[key], age_base = hold(grid, base_t, column(base, field, width), lag)
    arrays['base_valid'], _ = hold(grid, base_t, column(base, 'valid'), lag)
    arrays['age_base'] = age_base
    arrays['age_base_available'] = age_base - lag

    age_ee = None
    for field, width, key in (('position', 3, 'ee_position'),
                              ('quaternion', 4, 'ee_quat'),
                              ('linear', 3, 'ee_linear'),
                              ('angular', 3, 'ee_angular')):
        arrays[key], age_ee = hold(grid, ee_t, column(ee, field, width))
    arrays['age_ee'] = age_ee

    target = np.array([number('target_px_m'), number('target_py_m'), number('target_pz_m')])
    arrays['ee_position_error'] = arrays['ee_position'] - target
    # The attitude the harness latched and scored this run against. Falling
    # back to the first aligned pose approximates it - that pose is the
    # handover attitude plus whatever the arm had already done by then - so
    # which one was used is recorded rather than left to be inferred.
    reference = load_target(run_dir)
    rotation_reference = 'latched target'
    if reference is None:
        finite = np.isfinite(arrays['ee_quat'][:, 0])
        reference = (arrays['ee_quat'][finite][0] if finite.any()
                     else np.array([0., 0., 0., 1.]))
        rotation_reference = 'first aligned pose: no target in conditions.yaml'
    arrays['ee_rotation_error'] = rotation_error(arrays['ee_quat'], reference)

    age_diag = None
    for field, key in (('nominal', 'cmd_nominal'), ('feedback', 'cmd_feedback'),
                       ('final', 'cmd_final'), ('offset', 'ff_offset'),
                       ('translation', 'ff_translation'), ('tool', 'ff_tool'),
                       ('field', 'ff_field'), ('tilt', 'ff_tilt'),
                       ('bounded', 'ff_bounded')):
        arrays[key], age_diag = hold(grid, diag_t, column(diag, field, len(ARM_JOINTS)))
    for field, key in (('active', 'flag_active'),
                       ('attitude_fresh', 'flag_attitude_fresh'),
                       ('rotation_excited', 'flag_rotation_excited'),
                       ('angular_target_fresh', 'flag_angular_target_fresh')):
        arrays[key], _ = hold(grid, diag_t, column(diag, field))
    arrays['age_controller'] = age_diag

    age_joints = None
    arrays['arm_position'], age_joints = hold(grid, joint_t, arm['position'])
    arrays['arm_velocity'], _ = hold(grid, joint_t, arm['velocity'])
    arrays['arm_effort'], _ = hold(grid, joint_t, arm['effort'])
    arrays['arm_velocity_diff'], _ = hold(grid, joint_t,
                                          differentiate(joint_t, arm['position']))
    arrays['gantry_position'], _ = hold(grid, joint_t, gantry['position'])
    arrays['gantry_velocity'], _ = hold(grid, joint_t, gantry['velocity'])
    arrays['gantry_effort'], _ = hold(grid, joint_t, gantry['effort'])
    arrays['age_joints'] = age_joints

    begin, finish = number('window_begin'), number('window_end')
    scored_from = 'window'
    if not (np.isfinite(begin) and np.isfinite(finish)):
        # A sweep predating the window columns. Marking the whole run scored
        # is the only safe fallback, but it is NOT Stage 5's window: scoring a
        # whole run includes the ramps and read 1.4 mm lower than the windowed
        # metric on the conditions this was checked against. Recorded so a
        # consumer never mistakes one for the other.
        begin, finish = grid[0], grid[-1] + 1.0
        scored_from = 'whole-run fallback: no window_begin/window_end in the run'
    arrays['scored'] = ((grid >= begin) & (grid < finish)).astype(float)

    if arguments.with_command:
        for key, table in zip(('cmd_base_displacement', 'cmd_base_velocity',
                               'cmd_base_accel', 'cmd_rot_angle',
                               'cmd_rot_rate', 'cmd_rot_accel'),
                              commanded(case, arguments.manifest_for(block), grid,
                                        row.get('stimulus_t0'), arguments.rate)):
            arrays[key] = table

    # The orientation RMS the harness scored, recomputed from the channel
    # this export writes. Agreement is a check on the alignment and on the
    # reference above, not a given: the harness scored 50 Hz pose samples in
    # its own window and this is the resampled grid in the `scored` one.
    scored = arrays['scored'] > 0
    angle = np.linalg.norm(arrays['ee_rotation_error'], axis=1)
    picked = angle[scored & np.isfinite(angle)]
    meta = dict(
        scored_from=scored_from,
        rotation_reference=rotation_reference,
        base_fit_lag_s=round(lag, 6),
        orientation_rms_mrad=(round(float(np.sqrt(np.mean(picked**2)))*1000, 4)
                              if picked.size else ''))
    return arrays, None, meta


def cleanliness(entries):
    """Decide per run whether it belongs in a training set, and say why.

    Returns {mode: (clean?, reason)} for the runs of one condition.

    Stage 5's own `case_clean` column is an input here, not the decider,
    because the harness gate that wrote it looks at one mode at a time and
    only at the level of the base rate. It condemned `mixed_low` in `legacy` -
    a mode with no rotational terms, which cannot latch - for being in motion
    at all.

    Three checks replace it, each on something the sweep records.

    LATCH BY CONSTRUCTION. The `rotation_excited` gate firing, or feedforward
    torque being applied, in a case whose waveform drives nothing. In the
    first sweep's `zero` case the gate was true for 86.6% of samples with
    tool torque applied and nothing asking for a rotation; the later sweeps
    read 0.0% and exactly zero there. The only possible source is the law
    reacting to its own output, so the test is decisive. A translation case
    that tilts the base and engages the gate is not this - that is a real
    rotation the law is entitled to compensate.

    SUSTAINED MOTION. A high pre-case base rate that is not going away.
    `unrest_decay` is the ratio of the rate over the second half of the
    measurement window to the first half: well under 1 for a ringdown, about 1
    for something being fed. Measured directly: `six_dof` held 40-46 mrad/s at
    decay 0.99-1.06 through 8 s of closed-loop position hold, and so did `off`
    at 42.5 mrad/s and decay 1.01 through three attempts. No ringdown survives
    that - but `off` has no feedforward at all, so **this check does not
    identify the law as the cause**, and it is not named for the latch. What
    sustains it is unattributed. The bound has to be tight: `mixed_low` rings
    down slowly enough to reach 0.95 in `off`, so it is 0.98 and not 0.9.
    Empty for sweeps that predate the column, in which case this check does
    not fire.

    START MISMATCH. The three modes of a condition must begin from comparable
    states, or their difference is not attributable to the law. Which rate to
    compare matters, and the obvious choice is the wrong one. The post-release
    rate carries a systematic per-mode offset from the release itself - over
    one block it read 7.9 mrad/s in `off`, 5.8 in `six_dof` and 0.15 in
    `legacy`, tight within each mode - so comparing it across modes measures
    the harness handing the topic over, not the state the case ran from. The
    rate measured while the position loop is still holding does not have that
    offset: the same block read 3.5-3.9, 3.0-3.7 and 1.5-3.9, a cross-mode
    spread of about 2. It also still reads 40+ when a mode is latched, which
    is the thing worth catching. So this prefers `rehome_settled_mrad_s` and
    falls back to the post-release rate for sweeps that predate it, naming
    which it used.
    """
    out = {}
    nan = float('nan')
    held = [e.get('settled_rate', nan) for e in entries
            if e.get('settled_rate', nan) == e.get('settled_rate', nan)]
    if len(held) == len(entries) and len(held) > 1:
        values, source = held, 'held'
    else:
        values = [e.get('unrest_rate', nan) for e in entries
                  if e.get('unrest_rate', nan) == e.get('unrest_rate', nan)]
        source = 'post-release'
    spread = (max(values) - min(values)) if len(values) > 1 else 0.0
    for entry in entries:
        reasons = []
        driven = bool((entry['translation_axes'] + entry['rotation_axes']).split())
        if not driven and (entry['tool_peak'] > LATCH_TORQUE_NM
                           or entry['gate_pct'] > LATCH_GATE_PCT):
            reasons.append('self-excited: the rotation gate fired and %.4f N*m of '
                           'tool torque was applied in a case that drives nothing'
                           % entry['tool_peak'])
        decay = entry.get('decay', nan)
        rate = entry.get('unrest_rate', nan)
        if decay == decay and rate > LATCH_RATE_MRAD_S and decay > LATCH_DECAY:
            reasons.append('the base was in sustained motion before this case: '
                           '%.1f mrad/s at decay %.2f, not decaying. Cause '
                           'unattributed - this has also been measured in off, '
                           'which has no feedforward and cannot self-excite'
                           % (rate, decay))
        if spread > START_SPREAD_MRAD_S:
            reasons.append('the modes of this condition started from different '
                           'states: %s base rate spread %.1f mrad/s'
                           % (source, spread))
        out[entry['mode']] = (not reasons, '; '.join(reasons))
    return out


def held_out(seed, case, entries, rules, default_rules):
    """Why this condition is in test, or '' for train.

    The default is the reserved seed alone, which is a 1-in-3 split and the
    strongest generalisation test the grid offers: an unseen seed means every
    phase draw in the test set is new. Holding out the reserved *conditions*
    as well - the four band cases and the phase case - would put 29 of 57
    conditions in test, which is not a training split. Those are available as
    rules instead, and the three canonical splits are in stage6_export.md.
    """
    if default_rules:
        return 'reserved seed 29185063' if seed == '29185063' else ''
    for rule in rules:
        key, _, value = rule.partition(':')
        if key == 'seed' and seed == value:
            return rule
        if key == 'case' and case == value:
            return rule
        if key == 'reserved' and any(
                e['holdout'] == value or (value == 'any' and e['holdout'])
                for e in entries):
            return rule
        if key == 'family' and any(e['family'] == value for e in entries):
            return rule
        if key == 'band' and any(e['band'] == value for e in entries):
            return rule
        if key == 'kind' and any(e['kind'] == value for e in entries):
            return rule
        if key == 'axis' and any(
                value in (e['translation_axes'] + ' ' + e['rotation_axes']).split()
                for e in entries):
            return rule
    return ''


HOLDOUT_KEYS = ('seed', 'case', 'family', 'band', 'kind', 'axis', 'reserved')


def check_rules(rules, index):
    """Refuse a --holdout that cannot do anything.

    A rule naming a value the grid does not have used to pass silently and
    leave every condition in train, which looks like a split and is not one.
    `kind:rotation` did exactly that: `kind` is steady|pulse, and rotation is a
    `family`.
    """
    trouble = []
    for rule in rules:
        key, sep, value = rule.partition(':')
        if not sep or key not in HOLDOUT_KEYS:
            trouble.append('%r: expected KEY:VALUE with KEY one of %s'
                           % (rule, ', '.join(HOLDOUT_KEYS)))
            continue
        if key in ('seed', 'case', 'family', 'band', 'kind'):
            have = sorted({e[key] for e in index if e[key]})
            if value not in have:
                trouble.append('%r: no run has %s=%s; this sweep has %s'
                               % (rule, key, value, ', '.join(have) or '(none)'))
        elif key == 'reserved' and value not in ('any',) + tuple(
                sorted({e['holdout'] for e in index if e['holdout']})):
            trouble.append('%r: no run is reserved as %r' % (rule, value))
        elif key == 'axis':
            have = {a for e in index for a in
                    (e['translation_axes'] + ' ' + e['rotation_axes']).split()}
            if value not in have:
                trouble.append('%r: no run drives axis %s; this sweep drives %s'
                               % (rule, value, ', '.join(sorted(have))))
    return trouble


def write_csv(path, rows):
    if not rows:
        return
    with path.open('w', newline='\n') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def write_sample(out, seed, case):
    """One condition's three modes as CSV, for reading with human eyes."""
    written = []
    for mode in MODES:
        path = out/'runs'/('%s-%s-%s.npz' % (seed, case, mode))
        if not path.exists():
            continue
        data = np.load(path)
        header, columns = ['t'], [data['t']]
        for key in sorted(data.files):
            if key == 't':
                continue
            value = data[key]
            if value.ndim == 1:
                header.append(key)
                columns.append(value)
            else:
                for k in range(value.shape[1]):
                    header.append('%s[%d]' % (key, k))
                    columns.append(value[:, k])
        table = np.column_stack(columns)
        target = out/('sample-%s-%s-%s.csv' % (seed, case, mode))
        with target.open('w', newline='\n') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerow(header)
            writer.writerows(table.tolist())
        written.append((target.name, table.shape))
    return written


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('root', type=Path, help='a Stage 5 sweep root')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--rate', type=float, default=200.0,
                        help='Hz of the aligned grid (default 200, the fastest stream)')
    parser.add_argument('--holdout', action='append', default=[], metavar='KEY:VALUE',
                        help='seed:N | case:NAME | family:NAME | band:NAME | '
                             'kind:NAME | axis:NAME | reserved:band|phase|any, '
                             'repeatable. '
                             'Replaces the default rather than adding to it. '
                             'Default: seed:29185063, the reserved seed')
    parser.add_argument('--base-fit-window', type=int, default=15, metavar='N',
                        help='the pose-fit window base_motion_state.py ran with '
                             '(default 15, its own default). The fitted state is '
                             'readable (N-1)/2 samples after the stamp it '
                             'carries, and is held on that later time')
    parser.add_argument('--base-fit-lag', type=float, default=None, metavar='S',
                        help='override that delay in seconds; 0 aligns the base '
                             'state on its stamp, as exports before this flag did')
    parser.add_argument('--with-command', action='store_true',
                        help='also regenerate the commanded waveform onto the grid')
    parser.add_argument('--multisine', default='', metavar='PATH',
                        help='the multisine.py that drove the runs; found via '
                             'sim_bringup or this tree if not given')
    parser.add_argument('--sample', default='', metavar='SEED/CASE',
                        help='also write one condition out as CSV, e.g. 60241/mixed')
    parser.add_argument('--include-unclean', action='store_true',
                        help='put unclean runs in the split too (they are exported '
                             'either way, under unclean/)')
    arguments = parser.parse_args()
    if arguments.base_fit_window < 5 or arguments.base_fit_window % 2 == 0:
        raise SystemExit('--base-fit-window must be odd and at least 5, as '
                         'base_motion_state.py requires of its own window')
    MULTISINE['path'] = arguments.multisine
    arguments.manifest_for = lambda block: (
        arguments.root/'manifest'/('seed-' + block.name.split('-', 1)[1]))

    blocks = sorted(p for p in arguments.root.glob('block-*') if p.is_dir())
    if not blocks:
        raise SystemExit('no block-* directories under %s' % arguments.root)

    arguments.out.mkdir(parents=True, exist_ok=True)
    (arguments.out/'runs').mkdir(exist_ok=True)
    (arguments.out/'unclean').mkdir(exist_ok=True)

    index, problems = [], []
    for block in blocks:
        seed = block.name.split('-', 1)[1]
        manifest_path = arguments.manifest_for(block)/'manifest.yaml'
        manifest = yaml.safe_load(manifest_path.read_text()) if manifest_path.exists() else {}
        by_name = {case['name']: case for case in manifest.get('cases', [])}
        for mode in MODES:
            checks = load_checks(block/mode)
            for case_name in checks:
                arrays, problem, meta = export_run(
                    block, mode, case_name, by_name.get(case_name, {}),
                    checks, arguments)
                if arrays is None:
                    problems.append(dict(seed=seed, case=case_name, mode=mode,
                                         reason=problem))
                    print('  SKIP %-9s %-17s %-8s %s' % (seed, case_name, mode, problem))
                    continue
                row = checks[case_name]
                path = arguments.out/('%s-%s-%s.npz' % (seed, case_name, mode))
                np.savez_compressed(path, **arrays)
                ages = [np.nanmax(arrays[k]) for k in
                        ('age_base', 'age_ee', 'age_controller', 'age_joints')]
                index.append(dict(
                    seed=seed, case=case_name, mode=mode,
                    rows=len(arrays['t']),
                    duration_s=round(float(arrays['t'][-1]), 4),
                    scored_rows=int(arrays['scored'].sum()),
                    scored_from=meta['scored_from'],
                    # What the base state was aligned on, and what the
                    # orientation error was measured from. Both are choices
                    # this export makes; neither should have to be guessed
                    # at from the file.
                    base_fit_lag_s=meta['base_fit_lag_s'],
                    rotation_reference=meta['rotation_reference'],
                    orientation_rms_mrad=meta['orientation_rms_mrad'],
                    harness_orientation_rms_mrad=row.get('orientation_rms_mrad', ''),
                    orientation_delta_mrad=_delta(
                        meta['orientation_rms_mrad'],
                        row.get('orientation_rms_mrad', '')),
                    family=row.get('family', ''),
                    band=row.get('band', ''), kind=row.get('kind', ''),
                    holdout=row.get('holdout', ''),
                    translation_axes=row.get('translation_axes', ''),
                    rotation_axes=row.get('rotation_axes', ''),
                    config_sha256=row.get('config_sha256', ''),
                    unrest_rate_mrad_s=row.get('unrest_rate_mrad_s', ''),
                    rehome_after_mm=row.get('rehome_after_mm', ''),
                    # Empty for sweeps run before the settle phase existed.
                    # This is the rate measured while the position loop was
                    # still holding, so unlike unrest_rate_mrad_s it is taken
                    # at the same point in every case and is comparable
                    # across modes without qualification.
                    rehome_settled_mrad_s=row.get('rehome_settled_mrad_s', ''),
                    unrest_decay=row.get('unrest_decay', ''),
                    worst_age_s=round(float(np.nanmax(ages)), 5),
                    # age_base now starts at the fit lag, so the bound that
                    # says the hold kept up with the grid is this one.
                    worst_wait_s=round(float(max(
                        np.nanmax(arrays['age_base_available']),
                        *[np.nanmax(arrays[k]) for k in
                          ('age_ee', 'age_controller', 'age_joints')])), 5),
                    empty_channels=' '.join(sorted(
                        k for k, v in arrays.items()
                        if np.isnan(np.asarray(v, dtype=float)).all())),
                    harness_case_clean=row.get('case_clean', ''),
                    tool_peak=_number(row, 'tool_peak_nm'),
                    gate_pct=_number(row, 'rotation_excited_pct'),
                    unrest_rate=_number(row, 'unrest_rate_mrad_s'),
                    decay=_number(row, 'unrest_decay'),
                    settled_rate=_number(row, 'rehome_settled_mrad_s'),
                    file=path.name,
                    cmd_final_sha16=digest(arrays['cmd_final'])))
                print('  %-9s %-17s %-8s %5d rows, worst age %.4f s'
                      % (seed, case_name, mode, len(arrays['t']), np.nanmax(ages)))

    # Cleanliness is a property of a condition's three runs together - one
    # of its checks is a cross-mode comparison - so it is decided after every
    # run is exported, and the files are placed accordingly.
    conditions = {}
    for entry in index:
        conditions.setdefault((entry['seed'], entry['case']), []).append(entry)

    for entries in conditions.values():
        verdicts = cleanliness(entries)
        for entry in entries:
            clean, reason = verdicts[entry['mode']]
            entry['clean'] = int(clean)
            entry['unclean_reason'] = reason
            where = 'runs' if clean else 'unclean'
            (arguments.out/where/entry['file']).parent.mkdir(parents=True, exist_ok=True)
            (arguments.out/entry['file']).replace(arguments.out/where/entry['file'])
            entry['file'] = str(Path(where)/entry['file'])
            if not clean:
                print('  UNCLEAN %-9s %-17s %-8s %s'
                      % (entry['seed'], entry['case'], entry['mode'], reason))

    rules = arguments.holdout
    default_rules = not rules
    trouble = check_rules(rules, index)
    if trouble:
        print('\nthe --holdout rules cannot be applied:', file=sys.stderr)
        for line in trouble:
            print('  ' + line, file=sys.stderr)
        print('\nnothing was split; the runs under %s are complete and '
              'valid.' % arguments.out, file=sys.stderr)
        return 2
    split_rows = []
    for (seed, case), entries in sorted(conditions.items()):
        reason = held_out(seed, case, entries, rules, default_rules)
        usable = [e for e in entries if e['clean'] or arguments.include_unclean]
        split_rows.append(dict(
            seed=seed, case=case, side='test' if reason else 'train', reason=reason,
            modes=' '.join(sorted(e['mode'] for e in usable)),
            complete=int(sorted(e['mode'] for e in usable) == sorted(MODES)),
            dropped_unclean=' '.join(sorted(e['mode'] for e in entries if not e['clean'])),
            rows=sum(e['rows'] for e in usable),
            scored_rows=sum(e['scored_rows'] for e in usable)))

    train = [r for r in split_rows if r['side'] == 'train']
    test = [r for r in split_rows if r['side'] == 'test']
    overlap = ({(r['seed'], r['case']) for r in train} &
               {(r['seed'], r['case']) for r in test})
    incomplete = [r for r in split_rows if not r['complete']]
    checks = dict(
        conditions=len(split_rows), runs_exported=len(index),
        train_conditions=len(train), test_conditions=len(test),
        train_rows=sum(r['rows'] for r in train),
        test_rows=sum(r['rows'] for r in test),
        train_scored_rows=sum(r['scored_rows'] for r in train),
        test_scored_rows=sum(r['scored_rows'] for r in test),
        unclean_runs_excluded=sum(1 for e in index if not e['clean']),
        harness_flagged_runs=sum(1 for e in index
                                 if str(e['harness_case_clean']).strip() not in ('', '1', '1.0')),
        harness_flags_overridden=sum(
            1 for e in index
            if str(e['harness_case_clean']).strip() not in ('', '1', '1.0') and e['clean']),
        failed_exports=len(problems),
        conditions_on_both_sides=len(overlap),
        incomplete_conditions=[dict(condition='%s/%s' % (r['seed'], r['case']),
                                    has=r['modes'], dropped=r['dropped_unclean'])
                               for r in incomplete],
        worst_sample_age_s=max((e['worst_age_s'] for e in index), default=None),
        # The bound that says the hold kept up: age_base_available for the
        # fitted stream, the plain age for the three measured ones.
        worst_wait_s=max((e['worst_wait_s'] for e in index), default=None),
        base_fit_lag_s=sorted({e['base_fit_lag_s'] for e in index}),
        rotation_reference=sorted({e['rotation_reference'] for e in index}),
        # The exported orientation error against the one the harness scored,
        # per run, worst case. A definition mismatch would show here.
        worst_orientation_delta_mrad=max(
            (e['orientation_delta_mrad'] for e in index
             if isinstance(e['orientation_delta_mrad'], float)), default=None),
        grid_rate_hz=arguments.rate,
        split_rules=rules or ['DEFAULT: seed:29185063 (the reserved seed)'],
        leakage='none' if not overlap else 'CONDITIONS ON BOTH SIDES')

    write_csv(arguments.out/'index.csv', index)
    write_csv(arguments.out/'split.csv', split_rows)
    write_csv(arguments.out/'problems.csv', problems)
    (arguments.out/'checks.json').write_text(
        json.dumps(checks, indent=2, sort_keys=True))
    (arguments.out/'schema.yaml').write_text(yaml.safe_dump(dict(
        channels={k: dict(unit=u, frame=f, note=n) for k, (u, f, n) in SCHEMA.items()},
        arm_joints=list(ARM_JOINTS), gantry_joints=list(GANTRY_JOINTS),
        notes=NOTES, grid_rate_hz=arguments.rate, modes=list(MODES),
        alignment=('causal zero-order hold: the value at t is the last sample '
                   'readable by t, never interpolated. age_* gives the staleness '
                   'of the sample held at each grid point. The fitted base '
                   'state is readable (window-1)/2 pose samples after the stamp '
                   'it carries, %.4f s on this export, so it is held on that '
                   'later time; see notes.base_fit_lag.'
                   % (max([e['base_fit_lag_s'] for e in index] or [0.0]))),
        split=('by whole condition (seed, case); all three modes of a condition '
               'stay on the same side')), sort_keys=True, default_flow_style=False))

    if arguments.sample:
        seed, _, case = arguments.sample.partition('/')
        for name, shape in write_sample(arguments.out, seed, case):
            print('wrote sample %s %s' % (name, shape))

    print()
    print(json.dumps(checks, indent=2, sort_keys=True))
    if overlap or problems:
        print('\nreview problems.csv and the leakage fields above', file=sys.stderr)


if __name__ == '__main__':
    sys.exit(main() or 0)
