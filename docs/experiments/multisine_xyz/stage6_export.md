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
| `--base-fit-window` | 15 | the pose-fit window `base_motion_state.py` ran with, which sets how long after its stamp a fitted base sample becomes readable: `(N-1)/2` samples. Its own default |
| `--base-fit-lag` | derived | override that delay in seconds. `0` aligns the base state on its stamp, as exports before this flag did |
| `--holdout` | `seed:29185063` | `seed:N`, `case:NAME`, `family:translation\|rotation\|mixed\|frequency\|pulse\|zero`, `band:nominal\|low\|high`, `kind:steady\|pulse`, `axis:x\|roll\|...`, `reserved:band\|phase\|any`; repeatable, and **replaces** the default. A rule that matches no run is refused rather than silently ignored |
| `--with-command` | off | also regenerate the commanded disturbance analytically |
| `--sample SEED/CASE` | - | also write that condition's three modes as CSV, for reading by eye |
| `--include-unclean` | off | put quarantined runs in the split too |
| `--multisine PATH` | auto | the `multisine.py` that drove the runs; found via `sim_bringup` otherwise |

## What one row is

One row is one instant, at 200 Hz, carrying everything a controller or a learner could have
known at that instant plus the error that resulted. 46 channels, 164 scalar columns:

| Group | Channels |
|---|---|
| Time | `t`, `scored` |
| Staleness | `age_base`, `age_base_available`, `age_ee`, `age_controller`, `age_joints` |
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

Both components of the end-effector error are measured against what Stage 5 actually scored
the run against: `ee_position_error` against the target position in `stage5-checks.csv`, and
`ee_rotation_error` against `held.target_quaternion` in that run's `conditions.yaml` - the
attitude it latched at handover. Earlier exports used the run's first aligned pose as the
orientation reference instead, which approximates the handover attitude up to however far the
arm had already moved by the first grid point all four streams share.

That approximation was worth up to **4.66 mrad**. Recomputing both ways over the 171 runs,
the orientation RMS moves by a median 4.84% of the metric, 31.35% at the 95th percentile and
**99.01% at worst** - the worst cases are the `zero` conditions, where the metric is small
enough that the first-aligned-pose reference absorbed nearly all of it:

| Run | Orientation RMS now | Change from the old reference |
|---|---|---|
| `7310411/zero/off` | 4.704 mrad | +4.657 |
| `29185063/zero/legacy` | 4.574 mrad | +4.500 |
| `60241/zero/legacy` | 3.923 mrad | +3.879 |
| `7310411/pulse_rot/six_dof` | 12.589 mrad | -2.501 |

**No Stage 5 result moves.** Stage 5 always scored orientation against the latched quaternion;
only this export's channel was derived. The paired findings in
[`stage5_batch.md`](stage5_batch.md) are unaffected - it was the training data that
understated the orientation error, not the report.

The fix is checkable rather than asserted. `index.csv` carries `orientation_rms_mrad`
recomputed from the exported channel beside `harness_orientation_rms_mrad` from Stage 5's own
scoring, with their difference in `orientation_delta_mrad`. Over the 171 runs they agree to a
median **0.0034 mrad**, 0.0467 at the 95th percentile and **0.0828 mrad at worst**, on a
metric running 3-13 mrad. What is left is resampling - Stage 5 scored 50 Hz pose samples in
its own window, this is the 200 Hz grid in the `scored` one - not a difference of definition.
`checks.json` reports the worst as `worst_orientation_delta_mrad`, and
`rotation_reference` names which reference each run used; all 171 read `latched target`.

## Alignment

The inputs run at 200 Hz (fitted base state), 125 Hz (controller diagnostics) and 50 Hz
(ground-truth pose and `/joint_states`). They are resampled onto one grid by **causal
zero-order hold**: the value at grid time `t` is the last sample **readable** by `t`. For the
three measured streams that is the last sample stamped at or before `t`. For the fitted base
state it is not, and the difference is 35 ms - see below.

Nothing is interpolated, because a learner fed an interpolated state is fed information from
the future. Nothing is averaged, because these are the values a controller running at `t`
could actually have read.

What that costs is recorded, not hidden. Each stream has an `age_*` channel giving the
seconds between the grid point and the sample held there, so a consumer can see exactly how
stale each input was and drop rows where it matters.

Two bounds, because the fitted stream has two answers:

- **How long the sample had been readable.** `age_base_available` for the base state, the
  plain `age_*` for the measured streams. The expected bound is the slowest stream's period,
  **0.0200 s**, from the 50 Hz pose and joint streams, and 168 of the 171 runs sit exactly
  there. Three exceed it, the worst at **0.046 s**, which is a dropped publish on a 50 Hz
  stream, not a resampling error. `checks.json` reports it as `worst_wait_s`. This is the
  number the pre-fix export reported as `worst_sample_age_s`, and the fix did not move it:
  the hold is no staler, it is labelled honestly.
- **How old the state is.** `age_base`, measured from the sample's own stamp and so never
  below the 35 ms fit lag: measured **0.0350 s to 0.0810 s** across the 171 runs.
  `checks.json` reports the worst as `worst_sample_age_s`, which is why that field now reads
  0.081 rather than 0.046.

Median readable ages are 0.0100 s for the pose and 0.0030 s for the base state.

Grid points before a stream's first **readable** sample are `NaN`, with a `NaN` age - never
the first value, so an unfilled start cannot be mistaken for data. The base lag therefore
costs seven grid points at the very start of each run. Checked over all 171 exported runs:
**no `scored` row has a `NaN` in any channel**, base included, because the scored window
begins long after the ramps the grid starts in. The cost is paid entirely in pre-ramp rows.

### The fitted base state is held on when it was readable, not on its stamp

`base_motion_state.py` fits a quadratic over a window of pose samples and publishes the
**centre** one, carrying that centre sample's own Gazebo stamp. That is the correct stamp -
the fit is symmetric about it, so its group delay there is zero at every frequency, which is
the whole reason the node is built that way. But the message cannot exist until the newest
sample in the window has arrived, `(window-1)/2` samples after the centre. At the shipped
window of 15 and a 200 Hz pose stream that is 7 samples: **0.0350 s**, confirmed from the
recorded stamps (median step 0.005000 s exactly).

So holding the base state on its stamp hands the consumer base state from 35 ms in its own
future - seven rows of it on this grid, and exactly the quantity a learner would exploit and
a controller could not. The hold now takes the last base sample stamped at or before
`t - lag`, with the lag measured from the stream's own median step so it follows the real
rate rather than an assumed 200 Hz. `index.csv` records `base_fit_lag_s` per run; all 171
read 0.035.

**This was not a cosmetic 35 ms.** Measured on seed 60241 `six_dof`, as the RMS change in the
held value against that channel's own standard deviation over the same run:

| Channel | `zero` | `rpy` | `trans_xyz` | `mixed` | `pulse_trans` | `trans_xyz_high` |
|---|---|---|---|---|---|---|
| `base_position` | 0.08x | 0.18x | 0.26x | 0.26x | 0.16x | 0.45x |
| `base_velocity` | 0.95x | 0.55x | 0.32x | 0.33x | 0.35x | 0.59x |
| `base_omega` | 0.94x | 0.45x | 0.92x | 0.76x | 0.94x | 0.96x |
| `base_accel` | 1.45x | 1.24x | 0.39x | 0.51x | 0.88x | 0.92x |
| `base_alpha` | 1.99x | 1.94x | 1.94x | 1.78x | 1.89x | 1.53x |

In absolute terms the shift moves `base_velocity` by about 11 mm/s RMS, `base_omega` by
22-98 mrad/s and `base_accel` by 121-333 mm/s^2. Position barely moves - 0.7-1.2 mm against
disturbance amplitudes of 6-20 mm - which is why the error was easy to miss while only
looking at pose. The derivative channels are a different matter, and they are precisely what
an inertial feedforward law consumes: at the disturbance frequencies 35 ms is a large
fraction of a period, so a shift that size is close to a phase error, and `base_omega` moves
by very nearly its own variation on five of these six cases.

A caveat on the bottom row, so it is not read as "`base_alpha` was 190% wrong". An
uncorrelated shift would give about 1.41x; above that the shifted and unshifted series are
anti-correlated, which puts most of `base_alpha`'s content at a period near twice the lag -
about 14 Hz, the top of what a 15-sample quadratic passes. That content is mostly fit
artefact rather than base dynamics. The ratio says `base_alpha` is noisy, which was already
known; the rows above it are the ones that say the alignment mattered.

`--base-fit-lag 0` reproduces the old alignment exactly, for anyone who wants to measure the
difference on their own metric rather than take this table's word for it.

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
| `index.csv` | one row per exported run: counts, family, band, kind, hold-out flag, waveform hash, worst sample age and worst wait, empty channels, `scored_from`, `base_fit_lag_s`, `rotation_reference`, the exported and scored orientation RMS and their difference, the pre-case base rate held and released and its decay, the cleanliness verdict and its reason, Stage 5's own flag, a digest of `cmd_final` |
| `split.csv` | one row per condition: side, reason, modes, completeness, row counts |
| `checks.json` | the integrity results, including the leakage test |
| `problems.csv` | runs that could not be exported, with the reason - absent when none failed |
| `sample-<seed>-<case>-<mode>.csv` | `--sample`: the same data as flat CSV, one file per mode |

The copies checked into this directory are prefixed `stage6-`: `stage6-schema.yaml`,
`stage6-index.csv`, `stage6-checks.json`, `stage6-split.csv` plus
`stage6-split-{band,any,family,pulse,combined}.csv` for the other five hold-outs, and
`stage6-sample-60241-pulse_trans-{off,legacy,six_dof}.csv`, so the 164 columns and the shared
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
| `worst_sample_age_s` | how old the held state was, over every run and channel. Includes the base fit lag, so it does not go below it |
| `worst_wait_s` | how long the held sample had been readable, over every run and channel. The bound that says the hold kept up with the grid |
| `base_fit_lag_s` | every distinct base lag the export used - one value if the whole sweep ran at one pose rate |
| `rotation_reference` | every distinct orientation reference used; `latched target` is the intended one |
| `worst_orientation_delta_mrad` | the exported orientation RMS against the one Stage 5 scored, worst run. A difference of definition would show here |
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

On the two alignment and reference fields: `base_fit_lag_s` is `[0.035]` and
`rotation_reference` is `["latched target"]` - one value each, so every run was exported the
same way and none fell back. `worst_wait_s` is 0.046 and `worst_sample_age_s` 0.081, which
differ by exactly the lag. `worst_orientation_delta_mrad` is **0.0671**.

The counts are unchanged from the export before these fixes - same 171 runs, same 3
quarantined, same 38/19 split, same row totals. That is the expected result: the fixes change
what the values in each row are, not which rows exist.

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
3. **`base_omega` and `base_accel` still describe the base 35 ms before the row they sit
   on.** Aligning on readability removes the look-ahead; it cannot remove the delay itself,
   which is a property of the fit and is what a controller would also have faced. A model
   trained on these channels is learning from state that is genuinely 35-81 ms old, and
   `age_base` says so per row. Shortening it means a shorter fit window, which trades the
   lag against the noise the window exists to suppress - `base_motion_state.py`'s own
   docstring tabulates that trade.
4. **Only `scored` rows are directly comparable to Stage 5's numbers.** Verified: scoring the
   window reproduces Stage 5's `xyz_rms_mm` to 0.001 mm on `mixed` (`off` 9.629 against
   9.630, `six_dof` 10.230 against 10.229).
5. **In-case gravity sag remains.** About 0.9 mm over a 9 s case, identical in all three
   modes, because the disturbance node owns the gantry command topic during a case. Between
   cases the harness returns the base to within 0.019-0.039 mm of nominal.
6. **One PID profile, one pose, simulation only.** As Stage 5.
