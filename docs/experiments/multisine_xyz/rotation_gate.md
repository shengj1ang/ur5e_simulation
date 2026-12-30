# The rotation gate: keying the six-axis increment on the command

> The controller code and parameters described here were last in `sim_control/` at
> commit `ac56323`; check it out to re-run this.

## Verdict

**The gate defect is real, and fixing it does not improve tip accuracy under mixed
disturbance.** Both halves of that sentence are measured, on three seeds, with the
two changes reported apart.

- **Gate fix.** Mechanism verified exactly and reproducibly: on every case that
  commands no rotation, the six-axis law's spurious output goes to **exactly
  0.0000 N*m** on all three seeds. At `zero` that is the law's *entire* output -
  100 % of applied torque and 100 % of the joint offset, 3/3 seeds, verdict
  `improved`. Accuracy: **not resolved on any case.** On the three cases where the
  change does anything, tip position RMS moves +2.8 %, +2.1 % and +7.1 % - that is,
  slightly *worse* - all `unresolved`.
- **Weight tune (1.0 -> 0.25).** Mechanism verified exactly: tool and field torque
  fall 4x, as the ratio demands. Accuracy: **no tip-position benefit anywhere**
  (`mixed` -0.7 %, `mixed_low` -0.1 %, `mixed_high` -0.3 %, all `unresolved`). It
  does buy **control effort** consistently - joint effort, applied torque, commanded
  offset and tip speed all fall 3 to 15 %, 3/3 seeds - and costs rotational accuracy
  on rotation pulses (`pulse_rot` `y_rms` +51 %, `rz_rms` +26 %, 3/3 `degraded`).
- **One accuracy finding worth keeping.** The gate fix makes a rotation pulse settle:
  `pulse_rot` recovery 0.083 s -> 0.005 s. It has an independent mechanism (see
  [Settling](#settling)) and it reproduced across two separate runs.
- **The grid cannot resolve a few-percent effect.** Demonstrated, not asserted: this
  experiment produced **at least eight `improved` / `leaning better` verdicts on
  channels where the two controllers being compared are provably identical.** See
  [Resolving power](#resolving-power). Any claim at the few-percent level on this
  grid, including ones in the archived Stage 4 and Stage 5 summaries, is inside that
  noise.

## The defect

`writeVelocityCommands` opened the rotational increment on

```cpp
rotation_excited = attitude_fresh && (omega.Norm() > base_angular_velocity_deadband_ ||
                                      alpha.Norm() > base_angular_acceleration_deadband_);
```

where `omega` is the **pose-derived measured** rate and `alpha` the **commanded**
angular acceleration. It therefore asks whether the base is rotating, not whether a
rotation was asked for. On this plant those differ, because the gantry's rotational
joints are compliant and the arm's reaction to a purely translational push rotates
the base.

**A deadband cannot separate them.** `RotationMultisine` caps the commanded rate at
0.30 rad/s. Measured under pure translation, with no rotation commanded on any axis,
the base reached 0.19-0.40 rad/s - against a 0.025 rad/s deadband. The two bands
overlap almost completely, so the only separable signal is the command itself.

Measured on the archived grid (`stage5_ramp`, seed 60241, `six_dof`), with
`rotation_active_pct` at 0.0 % throughout - i.e. no commanded angular acceleration
at any sample:

| case | `rotation_excited` |
|---|---|
| `trans_xyz_high` | 98.1 % |
| `trans_xy` | 41.2 % |
| `trans_xyz` | 34.5 % |
| `trans_xyz_phase` | 25.5 % |
| `pulse_trans` | 26.4 % |
| `trans_xyz_low` | 9.6 % |
| `trans_x` | 5.7 % |

**The gate is also not a function of the case.** The same code, seed and gate gave
`pulse_rot` 25.1 % gate-open in the 19-case grid and 68.0 % in an 8-case block,
because what precedes a case determines how hard the base is ringing when it starts.
A criterion that depends on run ordering is not a criterion.

### The tilt path was the larger half

`rotation_excited` is 0.0 % at `zero`, so fixing it alone would not have moved the
no-disturbance case at all. The `zero` degradation came from the **separate** tilt
gate, `gravity_delta.Norm() > 1e-6` - one microradian, far below any tilt this plant
holds still at, so effectively always open. At `zero`, tilt was the six-axis law's
only output - tool and field are exactly zero there - and it cost the archived grid
**+23.7 %** of tip position RMS, 2.318 -> 2.866 mm, 3/3 seeds:

| seed | tilt N*m | `legacy` mm | `six_dof` mm | |
|---|---|---|---|---|
| 60241 | 0.0324 | 2.167 | 2.683 | +23.8 % |
| 29185063 | 0.1176 | 2.615 | 2.881 | +10.2 % |
| 7310411 | 0.0492 | 2.172 | 3.035 | +39.7 % |

Both paths are now behind one command-keyed gate. Note the per-seed spread even on a
3/3 result: the sign is solid, the magnitude is not.

## The fix

A `rotation_gate` parameter, `measured` (default) or `commanded`. `measured` is the
original boolean verbatim, so `off`, `legacy` and `six_dof` stay bit-identical and
every archived result stays reachable. `commanded` keys both the rotational and the
tilt path on the commanded angular acceleration, with a `rotation_gate_hold`
(default 0.25 s) carrying the gate through the command's own zero crossings. The
measured rate and attitude still drive the dynamics; they no longer decide whether
the dynamics run.

Safe by measurement, not by argument: `rotation_active_pct` is **100.0 %** on every
sustained-rotation case, so keying on the command cannot switch the law off where it
is wanted - and did not (`mixed` tool torque 0.3355 against 0.3355). On a rotation
*pulse* the commanded fraction is ~30 %, matching the pulse's own duty, and there the
two gates do differ; see [Settling](#settling).

## What was run

| | |
|---|---|
| Seeds | 60241 (development), 7310411, 29185063 (held out before any run) |
| Variants | `off`, `legacy`, `six_dof`, `six_dof_gated`, `six_dof_tuned` (weight 0.25) |
| Cases | `zero`, `trans_xyz`, `mixed`, `mixed_low`, `mixed_high`, `pulse_trans`, `pulse_rot`, `rpy` |
| Variant runs | 15, each in its own fresh Gazebo instance, 0 failed |
| Paired rows | 24 of 24 |
| Wall clock | 43 min (07:18-08:02 UTC, 2026-12-04), plus 9.5 min gate check and 11 min weight scan |

`six_dof` and `six_dof_gated` are both pinned to weight 1.0, and `six_dof_gated` and
`six_dof_tuned` both use the commanded gate. That is what lets the gate change and
the weight change be reported apart rather than as one combined difference.

**Starting states are comparable.** All 15 runs: `target_source` `measured`, pin
offset 0, initial joint delta 0, scoring windows 3.0/6.0 s to within 1e-6 s,
attitude freshness 100 % on every six_dof variant. One caveat: base drift over the
8-case sequence varies per run, 1.26-5.74 mm, worst on seed 7310411 where `six_dof`
drifted 5.74 mm against its pair's 2.08 mm. The harness measures it; it is not
controlled.

## Mechanism: what each change actually does

Ranges span the three seeds. Tool / field / tilt, scored-window RMS in N*m.

| case | commanded | `six_dof` | `six_dof_gated` | `six_dof_tuned` |
|---|---|---|---|---|
| `zero` | no | 0 / 0 / **.142-.204** | **0 / 0 / 0** | 0 / 0 / 0 |
| `trans_xyz` | no | .005-.006 / .004-.005 / .015-.016 | **0 / 0 / 0** | 0 / 0 / 0 |
| `pulse_trans` | no | .018-.021 / .011-.015 / .052-.069 | **0 / 0 / 0** | 0 / 0 / 0 |
| `mixed` | 100 % | .307-.336 / .321-.344 / .085-.086 | .307-.336 / .321-.345 / .084-.086 | **.076-.084 / .079-.085** / .085-.087 |
| `mixed_high` | 100 % | .305-.315 / .317-.324 / .068-.081 | .304-.313 / .315-.325 / .068-.081 | **.076-.079 / .079-.081** / .069-.077 |
| `pulse_rot` | 30 % | .224-.228 / .240-.242 / .149-.156 | **.170-.180 / .192-.203** / .143-.161 | **.047-.052 / .051-.055** / .142-.144 |

Three things to read off it. The gate fix removes **all** uncommanded output, exactly,
on every seed. On sustained rotation it leaves the commanded output alone to 3-4
decimal places. The weight divides tool and field by 4 and leaves tilt untouched,
which is correct - tilt is scaled by `ff_gravity`, not by the rotation weight.

`pulse_rot` is the exception and the reason the settling result exists: there the
gate fix is **not** neutral on a commanded case. Tool torque falls 22 % and field
torque 18 %, 3/3 seeds, because the pulse's command crosses the deadband
intermittently and the 0.25 s latch closes in the gaps, where the measured gate stays
open on the base's continuing rotation.

## Accuracy

Three seeds averaged. `gate` = `six_dof_gated` vs `six_dof`; `gain` =
`six_dof_tuned` vs `six_dof_gated`. Negative is better.

### Tip position RMS (mm)

| case | off | legacy | six_dof | gated | tuned | gate | gain |
|---|---|---|---|---|---|---|---|
| `zero` | 2.151 | 2.600 | 2.512 | 2.581 | 2.449 | +2.8 % | -5.1 % |
| `trans_xyz` | 7.287 | 7.427 | 7.321 | 7.476 | 7.358 | +2.1 % | -1.6 % † |
| `pulse_trans` | 7.861 | 7.781 | 7.352 | 7.871 | 7.443 | +7.1 % | -5.4 % |
| `rpy` | 6.248 | 6.215 | 6.199 | 6.185 | 6.176 | -0.2 % | -0.2 % |
| `mixed` | 8.915 | 9.262 | 9.126 | 9.183 | 9.120 | +0.6 % | -0.7 % |
| `mixed_low` | 17.513 | 17.764 | 17.704 | 17.592 | 17.576 | -0.6 % | -0.1 % |
| `mixed_high` | 11.454 | 11.550 | 12.328 | 11.737 | 11.701 | -4.8 % † | -0.3 % |
| `pulse_rot` | 4.150 | 4.604 | 4.392 | 4.364 | 4.504 | -0.6 % | +3.2 % |

Every cell is `unresolved` except the two marked †, and both of those are on null
channels - see [Resolving power](#resolving-power). **There is no resolved tip
position improvement from either change, on any case.**

### Tip position peak (mm)

| case | off | legacy | six_dof | gated | tuned | gate | gain |
|---|---|---|---|---|---|---|---|
| `zero` | 2.585 | 2.640 | 3.437 | 3.100 | 4.037 | -9.8 % | +30.2 % |
| `trans_xyz` | 13.857 | 13.474 | 14.168 | 13.717 | 13.358 | -3.2 % | -2.6 % † |
| `pulse_trans` | 22.603 | 21.375 | 17.977 | 23.432 | 18.360 | +30.3 % | -21.6 % |
| `rpy` | 11.770 | 12.661 | 13.623 | 12.699 | 12.951 | -6.8 % | +2.0 % |
| `mixed` | 19.117 | 17.704 | 19.783 | 18.179 | 20.229 | -8.1 % | +11.3 % |
| `mixed_low` | 32.066 | 31.045 | 32.052 | 30.906 | 31.010 | -3.6 % | +0.3 % |
| `mixed_high` | 25.463 | 24.238 | 25.141 | 25.241 | 25.282 | +0.4 % | +0.2 % |
| `pulse_rot` | 13.001 | 15.683 | 12.039 | 15.273 | 12.965 | +26.9 % | -15.1 % |

All `unresolved` but the †. Peak is the noisiest metric here: `zero` peak swings
2.6-4.0 mm across variants whose torque at `zero` is either identical or zero.

### Tip orientation RMS (mrad)

| case | off | legacy | six_dof | gated | tuned | gate | gain |
|---|---|---|---|---|---|---|---|
| `zero` | 3.780 | 4.746 | 4.538 | 4.631 | 4.481 | +2.1 % | -3.2 % |
| `trans_xyz` | 7.107 | 7.558 | 7.176 | 7.466 | 7.118 | +4.0 % | -4.6 % † |
| `pulse_trans` | 8.943 | 9.188 | 8.365 | 8.984 | 7.509 | +7.4 % | -16.4 % |
| `rpy` | 11.589 | 11.657 | 11.638 | 11.623 | 11.565 | -0.1 % | -0.5 % |
| `mixed` | 12.664 | 13.119 | 13.356 | 13.086 | 13.120 | -2.0 % † | +0.3 % |
| `mixed_low` | 22.888 | 23.391 | 23.491 | 23.322 | 23.143 | -0.7 % | -0.8 % |
| `mixed_high` | 23.764 | 24.095 | 25.534 | 24.520 | 24.385 | -4.0 % | -0.5 % |
| `pulse_rot` | 11.822 | 11.837 | 11.525 | 12.240 | 12.673 | +6.2 % | +3.5 % |

Orientation peak, the one resolved non-null result: `pulse_rot` gate 33.655 ->
45.861 mrad, **+36.3 %, 3/3 seeds, `degraded`**. Closing the gate during a rotation
pulse's ring-down costs orientation peak even as it helps position settling.

### Joint command rate RMS (rad/s)

| case | off | legacy | six_dof | gated | tuned | gate | gain |
|---|---|---|---|---|---|---|---|
| `zero` | 0.003 | 0.001 | 0.006 | 0.004 | 0.009 | -31.4 % | +130.8 % |
| `trans_xyz` | 0.061 | 0.061 | 0.061 | 0.062 | 0.062 | **+2.0 %** | -0.2 % † |
| `pulse_trans` | 0.081 | 0.080 | 0.077 | 0.080 | 0.080 | +4.3 % | -0.3 % |
| `rpy` | 0.040 | 0.040 | 0.040 | 0.041 | 0.041 | +1.8 % | -0.0 % |
| `mixed` | 0.072 | 0.072 | 0.073 | 0.073 | 0.073 | -0.9 % | +0.8 % |
| `mixed_low` | 0.149 | 0.150 | 0.150 | 0.149 | 0.150 | -0.3 % | +0.1 % |
| `mixed_high` | 0.089 | 0.088 | 0.095 | 0.090 | 0.091 | -5.1 % | +1.0 % |
| `pulse_rot` | 0.035 | 0.039 | 0.036 | 0.037 | 0.041 | +4.1 % | +10.4 % |

`trans_xyz` gate +2.0 % is `degraded`, 3/3 seeds, on a real channel: a small genuine
cost. The `zero` row is unreadable as a percentage - the values are 0.001-0.009, and
`six_dof_tuned` differs from `six_dof_gated` there by +130.8 % although the two are
provably the same controller at `zero`.

### Control effort: where the weight tune does pay

All 3/3 seeds, verdict `improved`, mechanism-backed by the 4x torque reduction:

| case | metric | change |
|---|---|---|
| `rpy` | applied torque RMS / peak | -13.1 % / -8.0 % |
| `rpy` | commanded offset RMS / peak | -8.8 % / -14.3 % |
| `mixed_low` | tip speed RMS / peak | -4.3 % / -15.0 % |
| `mixed_low` | joint speed RMS | -3.7 % |
| `mixed_low` | orientation peak | -11.2 % |
| `mixed_high` | joint effort RMS, offset peak | -3.3 %, -9.7 % |
| `pulse_rot` | applied torque RMS, joint effort RMS | -8.7 %, -7.9 % |

And where it costs, also 3/3 `degraded`: `pulse_rot` `y_rms` +51.3 %, `rz_rms`
+25.5 %, tip rate RMS +19.9 %; `mixed_high` `rx_rms` +8.5 %.

## Settling

The original gate sweep measured how long tip position error took to re-enter
6 mm and hold for 0.5 s after the stimulus stopped. It scored recovery only for
pulses. The [steady recovery follow-up](#steady-recovery-follow-up) records a
separate post-disturbance window. 6 mm clears every variant's quiet floor; a tighter tolerance measures the
floor instead of the recovery, because `zero` peaks at 2.4 mm under `legacy` and
4.6 mm under `six_dof`.

| case | off | legacy | six_dof | gated | tuned |
|---|---|---|---|---|---|
| `pulse_trans` | 0.129 | 0.176 | 0.188 | 0.245 | 0.179 |
| `pulse_rot` | 0.006 | 0.009 | **0.083** | **0.005** | 0.090 |

`pulse_rot`, gate fix: 0.083 -> 0.005 s, `leaning better`; time to first enter
tolerance -0.0040 s, **3/3 seeds, `improved`**; residual at window end -37.4 %, 3/3.
It is backed by a torque change that is itself 3/3 - the 22 % tool and 18 % field
reduction in the table above - so the law injects less while the tip is settling, and
it reproduced in the dev block as well (5.137 -> 4.257 mm tip RMS).

**But the gate-open fraction does not explain it, and I first thought it did.** In
the dev block `six_dof` held the gate open 68.0 % against the gated 34.4 %; in the
holdout block, *at the same seed*, it is 31.5 % against 36.5 % - the gated variant
slightly higher. Same code, same gate, same seed, opposite ordering. The open
fraction on this case is a function of the block, per failure 4 below; the torque
reduction is the part that holds across both. This is the one accuracy-side result
here that is resolved and has a mechanism that survives both runs.

In the development block alone, the raw trace gives the following sensitivity
to tolerance. These values use seed 60241 from `gate_fix_dev`. The three-seed
table above uses the separate `gate_holdout` block, in which all three original
`six_dof` runs recovered at 6 mm. The average change from 83 ms to 5 ms in that
block is driven mainly by seed 7310411 (235 ms to 7 ms).

| variant | <3 mm | <4 mm | <5 mm | <6 mm | <8 mm |
|---|---|---|---|---|---|
| `six_dof` | never | never | never | never | 0.01 |
| `six_dof_gated` | never | 1.24 | 0.02 | 0.02 | 0.02 |

## Steady recovery follow-up

`verify_stage5_batch.py` now uses a separate observation window starting at
the first stamped stimulus sample plus the manifest's full `stimulus_duration`,
including the ramp-down. Steady-case RMS still uses the original six-second
scoring window. Gazebo continues in Cartesian hold before re-homing or starting
the next case, and the raw traces include both windows.

The default observes 2 s of simulation time and reports the first sample of a
continuous 0.5 s interval below 6 mm of tip position error. A fully observed
window without such an interval is `timeout`. A missing portion of the pose
trace or a gap over 100 ms gives `incomplete` and fails the case check. The
zero-command reference is `not_applicable`. The tolerance, hold and window
are configurable through `UR5E_STAGE5_RECOVER_TOLERANCE`,
`UR5E_STAGE5_RECOVER_HOLD` and `UR5E_STAGE5_RECOVER_WINDOW`.
Recomputing recovery from the 30 archived pulse traces in `gate_holdout`
produced the same recovery times as their original summaries.

Run the steady cases from the gate matrix in the ROS/Gazebo workspace.

```bash
UR5E_STAGE5_RAMP=1.5 UR5E_STAGE5_ROTATION_GAIN=0.25 \
bash docs/experiments/multisine_xyz/run_stage5_sweep.sh \
  ~/ur5e_sim_ws/experiment_results/gate_steady_recovery_20261204 \
  --seeds 60241 7310411 29185063 \
  --modes off legacy six_dof six_dof_gated six_dof_tuned \
  --cases trans_xyz mixed mixed_low mixed_high rpy
```

Run the quarantined Stage 5 phase condition in its own block using the
original seed, PID profile and three controller modes.

```bash
UR5E_STAGE5_RAMP=1.5 bash docs/experiments/multisine_xyz/run_stage5_sweep.sh \
  ~/ur5e_sim_ws/experiment_results/stage5_phase_recovery_20261204 \
  --seeds 29185063 --modes off legacy six_dof --cases trans_xyz_phase
```

Run `analyze_stage5.py` on either result directory to write paired results.
`recover_status_<variant>` records the outcome alongside the recovery time.

The steady comparison yielded **75 eligible observations** across five cases,
five modes and three seeds. Of those, 56 recovered within the window and 19
timed out. Each cell below gives recoveries out of three and the mean time
among recovered runs. The 50 Hz pose stream resolves intervals of roughly
20 ms. Differences within one sample should be treated as first-sample recovery.

| Case | `off` | `legacy` | `six_dof` | `six_dof_gated` | `six_dof_tuned` |
|---|---:|---:|---:|---:|---:|
| `trans_xyz` | 3/3 · 8 ms | 3/3 · 7 ms | 3/3 · 17 ms | 3/3 · 6 ms | 3/3 · 9 ms |
| `mixed` | 3/3 · 12 ms | 3/3 · 129 ms | 3/3 · 260 ms | 3/3 · 6 ms | 3/3 · 14 ms |
| `mixed_low` | 2/3 · 519 ms | 1/3 · 17 ms | 3/3 · 393 ms | 3/3 · 196 ms | 2/3 · 406 ms |
| `mixed_high` | 0/3 | 0/3 | 0/3 | 0/3 | 0/3 |
| `rpy` | 3/3 · 15 ms | 3/3 · 9 ms | 3/3 · 11 ms | 3/3 · 8 ms | 3/3 · 5 ms |

For nominal `mixed`, most of the difference between the measured and commanded
gates comes from seed 7310411 (751 ms to 1 ms). Both other seeds recovered on
the first sample under both gates. In `mixed_low`, the commanded gate shortened
recovery by about 0.29 and 0.30 s on the two seeds that took more than one
sample to recover under the measured gate. The tuned gain timed out on one of
those seeds. All 15 `mixed_high` observations timed out.

In the main block for seed 29185063, `legacy/rpy` failed the pre-case check
because the base was still moving after `mixed_high`. All five `rpy` modes for
that seed were repeated as single-case runs from fresh instances. All passed,
with the same waveform SHA-256 as the original block. The result table uses the
full rerun group. The [verified CSV](stage5-recovery-results.csv) preserves all
83 observations from both follow-ups, including the five rows from the original
`rpy` group, and marks the 78 used for comparison with `included_for_comparison=1`.
The `trace` column is relative to `~/ur5e_sim_ws/experiment_results` on the VM.

```bash
UR5E_STAGE5_RAMP=1.5 UR5E_STAGE5_ROTATION_GAIN=0.25 \
bash docs/experiments/multisine_xyz/run_stage5_sweep.sh \
  ~/ur5e_sim_ws/experiment_results/gate_steady_recovery_retries_20261204/29185063-rpy \
  --seeds 29185063 --modes off legacy six_dof six_dof_gated six_dof_tuned --cases rpy
```

The `trans_xyz_phase` rerun used the archived waveform SHA-256 and the same PID
profile in all three modes. All three passed the pre-case check. The fitted
pre-case base rate was at most 2.19 mrad/s, below the 12 mrad/s limit. Each mode
latched its own target at handover as in Stage 5.

| Mode | Position RMS (mm) | Orientation RMS (mrad) | Position recovery |
|---|---:|---:|---:|
| `off` | 7.690 | 7.756 | first sampled within 9 ms |
| `legacy` | 7.648 | 7.669 | first sampled at the window start |
| `six_dof` | 7.382 | 7.007 | first sampled within 3 ms |

The three times are within one nominal 50 Hz pose sample and are reported as
first-sample recoveries. This is one paired rerun from fresh Gazebo instances.
The archived full sweep and its training split retain the original quarantine.

## Resolving power

The weight scan is the cleanest statement of it. At `zero` the commanded gate is
shut, so tool, field and tilt are **exactly 0.0000 N*m at every weight** - the
weight cannot affect that case. Six repeats of a physically identical configuration:

| weight | 0 | 0.25 | 0.5 | 0.75 | 1.0 | 1.25 |
|---|---|---|---|---|---|---|
| `zero` tip RMS (mm) | 2.221 | 1.721 | 2.183 | 3.081 | 1.718 | 2.619 |
| `mixed` tip RMS (mm) | 9.691 | 9.561 | 9.879 | 9.766 | 9.475 | 9.881 |
| `mixed` tool torque (N*m) | 0.0000 | 0.0829 | 0.1682 | 0.2494 | 0.3323 | 0.4188 |

`zero` spreads 1.72-3.08 mm: sd 0.528 mm, range 60 % of the mean, **+/-47 % at two
standard deviations, on a null channel.** Meanwhile `mixed` moves 4.2 % in total,
**non-monotonically**, while the torque driving it goes from nothing to 0.42 N*m. A
non-monotonic unordered response is not a tuning curve; there is nothing in it to
select. That is why no weight was selected from this scan, and why `six_dof_tuned`
was run at 0.25 as a *contrast* to get a three-seed paired verdict rather than as a
tuned value.

### The verdict criterion produces false positives here

`six_dof_gated` and `six_dof_tuned` differ only in a weight that multiplies tool and
field torque. On `zero`, `trans_xyz` and `pulse_trans` the gate is shut and both are
exactly zero, so **the two are the same controller** on those cases and every
difference is scatter. The 2-standard-error, 3-seed criterion nevertheless resolved:

| metric | case | verdict | change | per-seed deltas |
|---|---|---|---|---|
| tip position RMS | `trans_xyz` | `improved` | -1.6 % | -0.046 -0.130 -0.177 |
| tip position peak | `trans_xyz` | `improved` | -2.6 % | -0.209 -0.575 -0.295 |
| `y_rms_mm` | `trans_xyz` | `improved` | -1.9 % | -0.027 -0.187 -0.095 |
| orientation RMS | `trans_xyz` | `improved` | -4.6 % | -0.125 -0.627 -0.289 |
| cross orientation RMS | `trans_xyz` | `improved` | -4.6 % | -0.125 -0.627 -0.289 |
| command rate RMS | `trans_xyz` | `improved` | -0.2 % | -1.3e-4 -8.0e-5 -9.5e-5 |
| applied peak | `pulse_trans` | `leaning better` | -8.0 % | -0.018 -0.061 -0.326 |
| recovery time | `pulse_trans` | `leaning better` | -26.8 % | -0.145 -0.045 -0.007 |

Eight resolved verdicts, up to 4.6 %, all on provably identical controllers. The
gate-fix comparison has the same problem on the mixed family, where its torques match
`six_dof` to within 1 %: `mixed_high` tip RMS -4.8 % `leaning better`, `mixed`
orientation RMS -2.0 % `improved`, `mixed` tip rate RMS -8.2 %.

**So: a resolved verdict of magnitude under about 5 % on this grid is not
evidence.** This bounds every few-percent claim in the archived Stage 4 and Stage 5
summaries too, and it is consistent with that work's own observation that sweeps 1,
2 and 3 disagreed on sign and size.

## Failures and caveats

1. **The VM's repository copy was stale** - 27 source files behind `master`, missing
   `base_inertial_math.h`, `pid_params_6dof.yaml`, `BaseMotionState.msg`, the bringup
   launch and the whole Stage 5 harness. It was effectively pre-`ae3c1e9` and would
   not build. All 27 were synced from `master` and 223/223 source files verified
   byte-identical before anything was run.
2. **Weight 0 failed on first attempt**, status 1. A pre-existing guard fails a
   `six_dof` run whose tool/field peak is negligible, which at weight 0 is the
   requested behaviour; its message printed only the sample-count half of the
   condition and so looked self-contradictory. The magnitude half is now waived at
   zero weight, the sample-count half still applies, and the point was re-run against
   the same manifest with its SHA-256 verified unchanged.
3. **The five-variant run failed on first attempt**, 4 of 5 variants status 2. A
   guard added in this work refused `UR5E_STAGE5_ROTATION_GAIN` for the pinned
   variants instead of ignoring it, and a five-variant sweep sees one environment. It
   now ignores it with a warning; the value still never moves a pinned variant. Cost:
   ~2 min, caught by reading `variant.json` rather than assuming.
4. **`pulse_rot` is sequence-dependent.** `six_dof`'s gate-open fraction on that one
   case, same code, same gate, same seed 60241: **25.1 %** in the 19-case archived
   grid, **68.0 %** in the 6-case dev block, **31.5 %** in the 8-case holdout block.
   What precedes the case decides how hard the base is ringing when it starts. So
   cross-block comparisons are invalid - including, as it turned out, my own first
   explanation of the settling result. Only within-block comparisons feed the
   verdicts, and those are what the tables above report.
5. **Base drift is measured, not controlled**: 1.26-5.74 mm over an 8-case sequence,
   and it differs between the two variants of a comparison (5.74 vs 2.08 mm on seed
   7310411). It is a confound for the tail cases of each block.
6. **A zero difference is labelled `leaning worse`.** `summarise()` falls through to
   that branch when the mean delta is exactly 0.0, which happens on a true null
   channel. Cosmetic, but it reads as a finding.
7. **The gate has no unit test.** It lives inside `writeVelocityCommands`, which
   needs a live controller; testing it would mean lifting the gate out of the
   realtime loop. Verified by experiment instead.

### Not verified

- **No weight was selected**, so "the tuned weight on held-out seeds" is **not
  verified**. 0.25 is a contrast, not a selection.
- **Any tip-accuracy improvement under mixed disturbance is not verified**, from
  either change. The measured result is "no resolved improvement", not "improvement
  too small to see".
- **`rotation_gate_hold` was not swept.** 0.25 s was reasoned from the slowest tone's
  half period (1.7 s) and never varied.
- **The amplitude axis was not touched.** The whole grid sits at 0.46-0.71 m/s^2
  commanded base acceleration, against the 9.62 m/s^2 at which the translation law's
  24.2 % benefit was originally shown. An amplitude sweep remains the obvious next
  experiment, and is now the only one with a prospect of resolving anything: at this
  excitation the effects are smaller than the demonstrated false-positive floor.
- **Cases not run**: `trans_x/y/z`, `trans_xy`, `roll`, `pitch`, `yaw`, `roll_pitch`,
  `trans_xyz_low/high`, `trans_xyz_phase`.

## Raw data and commands

On the VM, `administrator@10.0.1.124`. Raw per-case traces (base, controller, ee,
joints) are beside each run's `stage5-checks.csv`; 70 MB for the gate check, ~260 MB
for the five-variant run.

```
~/ur5e_sim_ws/experiment_results/gate_fix_dev/     gate check, 4 variants, seed 60241
~/ur5e_sim_ws/experiment_results/gate_gain/        weight scan, 6 points, seed 60241
~/ur5e_sim_ws/experiment_results/gate_holdout/     5 variants x 3 seeds   <- the result
~/ur5e_sim_ws/experiment_results/build_gate.log    the rebuild
```

Copied into this directory: [`rotation-gate-summary.csv`](rotation-gate-summary.csv),
[`rotation-gate-paired.csv`](rotation-gate-paired.csv),
[`rotation-gate-integrity.csv`](rotation-gate-integrity.csv),
[`rotation-gate-gain-sweep.csv`](rotation-gate-gain-sweep.csv),
[`rotation-gate-dev-summary.csv`](rotation-gate-dev-summary.csv).

Every remote command carries its own ROS sourcing; the `run_*.sh` scripts source
internally.

```bash
# gate check: measured against commanded, dev seed
bash docs/experiments/multisine_xyz/run_stage5_sweep.sh \
  ~/ur5e_sim_ws/experiment_results/gate_fix_dev \
  --seeds 60241 --modes off legacy six_dof six_dof_gated \
  --cases zero trans_xyz pulse_trans rpy mixed pulse_rot

# weight scan at the commanded gate, dev seed
UR5E_STAGE5_RECOVER_TOLERANCE=6.0 \
bash docs/experiments/multisine_xyz/run_gain_sweep.sh \
  ~/ur5e_sim_ws/experiment_results/gate_gain 60241

# the result: five variants, three seeds
UR5E_STAGE5_RECOVER_TOLERANCE=6.0 UR5E_STAGE5_ROTATION_GAIN=0.25 \
bash docs/experiments/multisine_xyz/run_stage5_sweep.sh \
  ~/ur5e_sim_ws/experiment_results/gate_holdout \
  --seeds 60241 7310411 29185063 \
  --modes off legacy six_dof six_dof_gated six_dof_tuned \
  --cases zero trans_xyz mixed mixed_low mixed_high pulse_trans pulse_rot rpy

# analysis
python3 docs/experiments/multisine_xyz/analyze_stage5.py \
  ~/ur5e_sim_ws/experiment_results/gate_holdout --compare gate_fix gain_tune
python3 docs/experiments/multisine_xyz/analyze_gain_sweep.py \
  ~/ur5e_sim_ws/experiment_results/gate_gain --metric xyz_rms_mm
```

Long runs are started detached and polled:

```bash
ssh ur5e-vm 'source /opt/ros/noetic/setup.bash; source ~/ur5e_sim_ws/devel/setup.bash;
  nohup setsid bash <script> <args> > <log> 2>&1 &'
```
