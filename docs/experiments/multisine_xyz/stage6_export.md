# Stage 6: the training-data export

Stage 5 ran 19 conditions x 3 seeds x 3 control modes and left four raw traces per run, each
on its own clock and rate. This stage turns those into timestamp-aligned tables with their
units and frames written down, and splits them into train and test by whole condition.

**It trains nothing.** The brief stops at data preparation; the learning code comes later.

Interface: [`export_stage6.py`](export_stage6.py). Experiment and findings:
[`stage5_batch.md`](stage5_batch.md).

## The command

```bash
ssh ur5e-vm 'source /home/administrator/ur5e-stage5/overlay-env.sh; \
  python3 /home/administrator/ur5e-stage5/ws/src/docs/experiments/multisine_xyz/export_stage6.py \
    /home/administrator/ur5e_sim_ws/experiment_results/stage5_ramp \
    --out /home/administrator/ur5e_sim_ws/experiment_results/stage6_ramp \
    --with-command --sample 60241/pulse_trans'
```

It is deterministic: same sweep in, same bytes out. Nothing is cached, so re-running it
after a re-analysis is cheap and safe.

Other forms:

```bash
export_stage6.py <sweep> --out <dir> --holdout seed:7310411 --holdout kind:pulse
```

```bash
export_stage6.py <sweep> --out <dir> --rate 50 --include-unclean
```

| Flag | Default | What it does |
|---|---|---|
| `--rate` | 200 | Hz of the aligned grid. 200 is the fastest input stream; 50 matches the slowest and makes every hold exact |
| `--holdout` | `seed:29185063` | `seed:N`, `case:NAME`, `family:translation\|rotation\|mixed\|frequency\|pulse\|zero`, `band:nominal\|low\|high`, `kind:steady\|pulse`, `axis:x\|roll\|...`, `reserved:band\|phase\|any`; repeatable, and **replaces** the default. A rule that matches no run is refused rather than silently ignored |
| `--with-command` | off | also regenerate the commanded disturbance analytically |
| `--sample SEED/CASE` | - | also write that condition's three modes as CSV, for reading by eye |
| `--include-unclean` | off | put quarantined runs in the split too |
| `--multisine PATH` | auto | the `multisine.py` that drove the runs; found via `sim_bringup` otherwise |

## What one row is

One row is one instant, at 200 Hz, carrying everything a controller or a learner could have
known at that instant plus the error that resulted. 45 channels, 163 scalar columns:

| Group | Channels |
|---|---|
| Time | `t`, `scored` |
| Staleness | `age_base`, `age_ee`, `age_controller`, `age_joints` |
| Disturbance, realised | `base_position`, `base_quat`, `base_velocity`, `base_omega`, `base_accel`, `base_alpha`, `base_valid` |
| Disturbance, commanded | `cmd_base_displacement/velocity/accel`, `cmd_rot_angle/rate/accel` |
| Joint state | `arm_position`, `arm_velocity`, `arm_velocity_diff`, `arm_effort`, `gantry_position`, `gantry_velocity`, `gantry_effort` |
| Physical compensation | `ff_translation`, `ff_tool`, `ff_field`, `ff_tilt`, `ff_bounded`, `ff_offset` |
| Final command | `cmd_nominal`, `cmd_feedback`, `cmd_final` |
| Gates | `flag_active`, `flag_attitude_fresh`, `flag_rotation_excited`, `flag_angular_target_fresh` |
| End-effector error | `ee_position`, `ee_quat`, `ee_linear`, `ee_angular`, `ee_position_error`, `ee_rotation_error` |

Every one of them carries a unit, a frame and a note in `schema.yaml`, written beside the
arrays rather than only in this document. Frames are the world (Gazebo inertial), `base_link`
for `base_accel`, and joint space in a fixed order: the arm is
`shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3`, the gantry is
`x, y, z, r, pitch, roll` - where `r` is yaw, because there is no `yaw_joint`.

## Alignment

The inputs run at 200 Hz (fitted base state), 125 Hz (controller diagnostics) and 50 Hz
(ground-truth pose and `/joint_states`). They are resampled onto one grid by **causal
zero-order hold**: the value at grid time `t` is the last sample stamped at or before `t`.

Nothing is interpolated, because a learner fed an interpolated state is fed information from
the future. Nothing is averaged, because these are the values a controller running at `t`
could actually have read.

What that costs is recorded, not hidden. Each stream has an `age_*` channel giving the
seconds between the grid point and the sample held there, so a consumer can see exactly how
stale each input was and drop rows where it matters. The expected bound is the slowest
stream's period, **0.0200 s**, from the 50 Hz pose and joint streams, and 168 of the 171 runs
sit exactly there. Three exceed it, the worst at 0.046 s, which is a dropped publish on a
50 Hz stream, not a resampling error; `checks.json` reports the worst as
`worst_sample_age_s` and `index.csv` per run, so a consumer who needs a hard bound can filter
on `age_ee` and `age_joints` directly. Median ages are 0.0100 s for the pose, 0.0030 s for the
base state.

Grid points before a stream's first sample are `NaN`, with a `NaN` age - never the first
value, so an unfilled start cannot be mistaken for data.

The grid spans the **whole run, ramps included**, with `scored` marking the window Stage 5
scored. Whether to train on the ramps is the consumer's choice; dropping them here would
throw the data away. The `scored_from` column in `index.csv` says whether `scored` is the
recorded window or a whole-run fallback - which matters, because scoring a whole run includes
the ramps and reads about 1.4 mm lower than the windowed metric.

### The commanded disturbance is regenerated, not measured

The realised disturbance is in the `base_*` channels. The commanded one is not a trace at
all: it is a closed-form function of time, deterministic in the manifest and its seed, which
Stage 5 hashes into every row. `--with-command` evaluates it through the same `multisine.py`
the disturbance node imports, at each grid time, keyed to the `stimulus_t0` the harness
recorded - so there is no hold error and no dependence on what any publisher managed to send.

Checked against `mixed`: displacement peaks at exactly 0.006 m per axis and rotation at
0.008 rad, matching the band; the series is zero outside the stimulus; `d(displacement)/dt`
agrees with the velocity channel to 8.9e-06 m/s and `d(velocity)/dt` with the acceleration
channel to 9.5e-05 m/s^2; and regenerating twice is byte-identical.

All 171 runs resampled from the recorded scoring window, with no whole-run fallback. The nine
`zero` runs carry no commanded-disturbance channels, because that case has no waveform to
regenerate; `index.csv` names them in `empty_channels` rather than filling them with zeros
that would read as a real command of zero.

Where there is nothing to regenerate these channels are all-`NaN` rather than guessed at: the
`zero` case has no stimulus, and a sweep predating the `stimulus_t0` column cannot be keyed
to.

## The split

Split by whole condition, where a condition is one `(seed, case)` pair:

- **Every row of a condition lands on one side.** A window sampled at 200 Hz has neighbouring
  rows that are nearly the same state. Splitting rows would put near-duplicates on both sides
  and the test score would mean nothing.
- **All three modes of a condition land on the same side.** They share a waveform, a seed and
  a latched target, so a model that had seen `off` on a condition has already seen that
  condition's disturbance and most of its plant response; scoring it on `six_dof` of the same
  condition would be scoring it on data it has effectively seen.

### The default, and why it is only the seed

The default holds out **seed 29185063** and nothing else: 19 of 57 conditions, a clean
1-in-3 split. It was reserved before any of the grid was run and used to tune nothing, so
every phase draw in the test set is unseen - the strongest generalisation test the grid
offers.

It is tempting to hold out the reserved *conditions* as well - `trans_xyz_low`,
`trans_xyz_high`, `mixed_low`, `mixed_high` (frequency bands away from nominal) and
`trans_xyz_phase` (the same spectrum, phases from a different key). Doing both puts **29 of
57 conditions in test**, a 49/51 split, which is not a training split. So those are rules
rather than the default.

### The three hold-outs the brief asks for

All five below were run; the counts are measured, not projected, and each manifest is checked
into this directory as `stage6-split-<name>.csv`. Scored rows always total 190,800, because
the hold-out moves conditions between sides and never drops any.

| Hold-out | Flags | Train | Test | Test cases |
|---|---|---|---|---|
| **By seed** (the default) | *none* | 38 cond / 129,600 scored rows | 19 / 61,200 | all 19, seed 29185063 |
| **By frequency combination** | `--holdout reserved:band` | 39 / 136,800 | 18 / 54,000 | the 4 band cases + the 2 pulses |
| ... including the phase draw | `--holdout reserved:any` | 36 / 129,600 | 21 / 61,200 | the above + `trans_xyz_phase` |
| **By disturbance type** | `--holdout family:rotation` | 42 / 136,800 | 15 / 54,000 | `roll pitch yaw roll_pitch rpy` |
| By excitation profile | `--holdout kind:pulse` | 51 / 180,000 | 6 / 10,800 | `pulse_trans pulse_rot` |
| Two rules at once | `--holdout seed:7310411 --holdout family:mixed` | 36 / 118,800 | 21 / 72,000 | all of seed 7310411, plus `mixed` from the other two |

`family` is the disturbance type - `translation`, `rotation`, `mixed`, `frequency`, `pulse`,
`zero` - and is the key the brief's "disturbance type" means. `kind` is the excitation
profile, `steady` or `pulse`, which is a different cut and is why both are listed.

Rules replace the default rather than adding to it, so `--holdout family:rotation` trains on
seed 29185063 too - the last row above is what combining looks like, and a condition matching
any rule goes to test. The default's manifest is `stage6-split.csv`; the others carry their
name.

A rule that matches nothing is refused rather than silently ignored, because a split where
every condition landed in train looks like a split and is not one:

```
$ export_stage6.py <sweep> --out <dir> --holdout kind:rotation
the --holdout rules cannot be applied:
  'kind:rotation': no run has kind=rotation; this sweep has pulse, steady
```

(`rotation` is a `family`, not a `kind` - exactly the mistake the check exists to catch.)

`split.csv` lists every condition with its side, the reason it was held out, which modes it
has, whether it is complete, and its row counts. `checks.json` carries the leakage test, which
reported `none` with 0 conditions on both sides for every split above.

## What is quarantined

Stage 5's own `case_clean` column is an **input** here, not the decider. The harness gate
that writes it condemns a case whose base is merely moving, and the base is legitimately
still ringing down from the previous stimulus whenever a vigorous case precedes a quiet one.
In the fixed sweep it flagged `mixed_low` in `legacy` - a mode with no rotational terms,
which cannot latch at all - purely because `trans_xyz_high` runs immediately before it.
`checks.json` reports `harness_flagged_runs` and `harness_flags_overridden` so the
disagreement is visible rather than silent.

Three checks replace it, each on evidence the sweep records:

**Latch.** The `rotation_excited` gate firing, or feedforward torque being applied, in a case
whose waveform drives nothing at all. In sweep 1's `zero` case the gate was true for 86.6% of
samples with 0.0295 N*m of tool torque applied and nothing asking for a rotation; in the
fixed sweep the same case reads 0.0% and exactly zero torque. The only possible source is the
law reacting to its own output, so the test is decisive. A translation case that tilts the
base and engages the gate is *not* this - `trans_xyz_high` reads 98.7% with 0.52 N*m - because
that is a real rotation the law is entitled to compensate.

**Latch by trend.** A high pre-case base rate that is not going away. `unrest_decay` is the
ratio of the rate over the second half of the measurement window to the first half: well under
1 for a ringdown, about 1 for a latch, because the law keeps feeding it. Measured ringdowns
read 0.31-0.87 and measured latches 0.99-1.06, but the gap is narrower than that: `mixed_low`
rings down slowly enough to reach 0.95 in `off`, which has no feedforward and cannot latch. So
the bound is **0.98** - above every decay seen in a mode that cannot latch, below every latch
seen - paired with a 15 mrad/s rate bound, because a quiet base's ratio also hovers near 1
when there is nothing decaying. This check catches the latch in a *driven* case, where the by-construction check
above cannot fire. It is empty for sweeps that predate the column, and then does not fire.

**Start mismatch.** The three modes of a condition must begin from comparable states or their
difference is not attributable to the law. Which rate to compare matters, and the obvious
choice is the wrong one.

The rate measured *after* the harness releases the gantry carries a systematic per-mode
offset from the release itself. Over one block it read 7.9 mrad/s in `off`, 5.8 in `six_dof`
and 0.15 in `legacy` - tight within each mode (spreads 1.4, 1.0 and 0.1) and ordered by how
much the active controller damps the handover. Comparing *that* across modes measures the
harness handing the topic over, not the state the case ran from.

The rate measured while the position loop is still holding does not have the offset: the same
block read 3.5-3.9, 3.0-3.7 and 1.5-3.9, a cross-mode spread of about 2. And it still reads
40+ when a mode is latched, which is the thing worth catching. So the check prefers
`rehome_settled_mrad_s`, falls back to the post-release rate for sweeps that predate it, and
names which it used in the reason. The bound is 10 mrad/s on the cross-mode spread.

Seven conditions trip it, and the shape of the failure is the same each time:

| Condition | `off` | `legacy` | `six_dof` | spread |
|---|---|---|---|---|
| `60241/trans_xyz_phase` | 0.24 | **43.36** | 3.62 | 43.1 |
| `7310411/mixed_low` | 2.34 | 0.26 | **43.19** | 42.9 |
| `29185063/trans_xyz_phase` | 2.37 | 0.44 | **42.26** | 41.8 |
| `29185063/mixed_high` | 2.78 | 0.24 | **41.73** | 41.5 |
| `60241/mixed_low` | 0.30 | **41.60** | **41.19** | 41.3 |
| `29185063/mixed_low` | 2.36 | **39.18** | 0.29 | 38.9 |
| `29185063/trans_xyz_high` | **11.09** | 0.30 | 0.23 | 10.9 |

mrad/s. One mode is elevated at about 41 while the others start near zero (two of them in
`60241/mixed_low`). All four cases are the contiguous block ranked highest in the grid by base
acceleration RMS - 0.344 to 0.410 m/s^2 against 0.009 to 0.363 elsewhere - and seven of the
twelve conditions in that block trip the check while nothing outside it does. The elevated mode
is `six_dof` in four, `legacy` in two and `off` in one.

**Why they are elevated is not determinable from this sweep.** Telling the `six_dof` latch from
a ringdown needs the trend of the rate rather than its level, and the `unrest_decay` column
that measures it postdates this sweep, which recorded only the level. Later evidence with the
column present shows `six_dof` on `mixed_low` and `mixed_high` holding 40-46 mrad/s at decay
0.99-1.06 through 8 s of closed-loop position hold, which is the latch and not a ringdown;
`legacy` cannot latch, so its two are something else. The quarantine does not depend on the
answer - modes that began from different states cannot be paired whatever moved them - but the
reason belongs with the data, so: unknown, probably not one cause. The last row is marginal and
trips on `off`; the rule does not special-case it, because an 11 mrad/s difference in starting
state is a real difference whatever produced it.

When the bound trips the whole condition is quarantined, not just the odd mode - a pairing is
only as good as its worst side. On the ramped sweep this costs **3 runs in 1 condition**
(`29185063/trans_xyz_phase`), down from 21 runs in 7 conditions on the previous sweep, because
ramping the velocity command out instead of dropping it removed the start-state spread that
was tripping the bound. Stage 5's own per-case gate flagged 1 run of the 171. **The Stage 5
verdicts for `trans_xyz_phase` are affected by this and should be set aside**;
`analyze_stage5.py` reports `all_modes_clean` and `unrest_spread_mrad_s` per condition in
`stage5-paired.csv` so a reader can filter on it, but does not drop rows itself.

Quarantined runs are still exported, under `unclean/`, with the reason in `index.csv`. They
are a real property of the law and belong in a study of it. They do not belong in a training
set whose rows are meant to describe ordinary operation.

## Output layout

| Path | Contents |
|---|---|
| `runs/<seed>-<case>-<mode>.npz` | one aligned run, compressed, loads with `numpy.load` alone |
| `unclean/<seed>-<case>-<mode>.npz` | same, for quarantined runs |
| `schema.yaml` | every channel's unit, frame and note; joint orders; alignment and split semantics |
| `index.csv` | one row per exported run: counts, family, band, kind, hold-out flag, waveform hash, worst sample age, empty channels, `scored_from`, the pre-case base rate held and released and its decay, the cleanliness verdict and its reason, Stage 5's own flag, a digest of `cmd_final` |
| `split.csv` | one row per condition: side, reason, modes, completeness, row counts |
| `checks.json` | the integrity results, including the leakage test |
| `problems.csv` | runs that could not be exported, with the reason - absent when none failed |
| `sample-<seed>-<case>-<mode>.csv` | `--sample`: the same data as flat CSV, one file per mode |

The copies checked into this directory are prefixed `stage6-`: `stage6-schema.yaml`,
`stage6-index.csv`, `stage6-checks.json`, `stage6-split.csv` plus
`stage6-split-{band,any,family,pulse,combined}.csv` for the other five hold-outs, and
`stage6-sample-60241-pulse_trans-{off,legacy,six_dof}.csv`, so the 163 columns and the shared
grid are readable without the 136 MB of `.npz` behind them, which stays on the VM. **Note that
`--sample` itself writes the whole run** - 748-754 rows for this case at 200 Hz, ramps included
- and the copies here are trimmed to the first 200 *scored* rows (1 s) of each mode to keep
them readable and out of the repo's weight. Re-running the export command reproduces the full
files, not these.

`.npz` because the VM has numpy but no pandas and no pyarrow, and because `numpy.load` is the
one dependency a consumer is certain to have:

```python
import numpy as np
run = np.load('runs/60241-pulse_trans-six_dof.npz')
x = np.column_stack([run['base_accel'], run['base_omega'], run['arm_position']])
y = run['ee_position_error']
keep = (run['scored'] > 0) & (run['age_ee'] < 0.02)
```

## Checks it runs

| Check | Meaning |
|---|---|
| `conditions_on_both_sides` | must be 0: no condition may appear in train and test |
| `incomplete_conditions` | conditions missing one of the three modes, with what is missing and why |
| `worst_sample_age_s` | the staleness bound over every run and channel |
| `unclean_runs_excluded` | how many runs were quarantined |
| `failed_exports` | runs whose traces could not be aligned, listed in `problems.csv` |
| `empty_channels` | per run, channels that came out all-`NaN` |
| `cmd_final_sha16` | per run, a digest of the control output, so a re-export can be shown to be identical |
| `harness_flagged_runs` / `harness_flags_overridden` | how many runs Stage 5's own gate flagged, and how many of those these checks cleared |

What they reported on the ramped sweep: **171 runs exported, 0 failed**, 57 conditions,
leakage `none` with 0 conditions on both sides, **3 runs quarantined** (1 condition), 1 run
flagged by the harness, and `harness_flags_overridden: 0` - the cross-mode check is strictly stricter than Stage 5's own
gate, so no run that Stage 5 flagged was let through on the exporter's word. All 171 runs
scored from the recorded window, with no whole-run fallback. The default split is
**38 train / 19 test conditions**, 199,634 train rows (129,600 scored) against 94,468 test
rows (61,200 scored). `problems.csv` is absent because nothing failed.

## Limitations

1. **`arm_velocity` and `gantry_velocity` are wrong as published and exported anyway.** The
   velocity field of `/joint_states` disagrees with the position beside it by two orders of
   magnitude: `shoulder_pan` reported 7.38 rad/s RMS while its own position moved 14.6 mrad
   peak-to-peak over the same window, which differences to 0.0504 rad/s. They are exported as
   measured so the fault stays visible. **Train on `arm_velocity_diff`.**
2. **The target is per run, not per condition.** `ee_position_error` is relative to the pose
   that run latched at handover, because pinning one mode's pose onto the others was measured
   to inject up to 4.45 mm of standing error. Across the modes of one condition the latched
   poses differ by the `settle_spread_mm` Stage 5 records - a median 4.25 mm in the first
   sweep. A model learning an absolute error target across modes will see that spread; one
   learning the error's *response* to the disturbance will not.
3. **`ee_rotation_error` is relative to each run's first aligned pose,** because Stage 5
   records the target position as components but not the target quaternion. That is the
   handover attitude, so it is the right reference, but it is derived rather than read.
4. **Only `scored` rows are directly comparable to Stage 5's numbers.** Verified: scoring the
   window reproduces Stage 5's `xyz_rms_mm` to 0.001 mm on `mixed` (`off` 9.629 against
   9.630, `six_dof` 10.230 against 10.229).
5. **In-case gravity sag remains.** About 0.9 mm over a 9 s case, identical in all three
   modes, because the disturbance node owns the gantry command topic during a case. Between
   cases the harness returns the base to within 0.019-0.039 mm of nominal.
6. **One PID profile, one pose, simulation only.** As Stage 5.
