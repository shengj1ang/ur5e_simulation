# Stage 5: a paired batch comparison of `off`, `legacy` and `six_dof`

> The controller code and parameters described here were last in `sim_control/` at
> commit `ac56323`; check it out to re-run this.

Stage 4 established that the six-axis base-dynamics feedforward *runs*
([`six_dof_feedforward.md`](six_dof_feedforward.md)). It compared the three modes once,
on one seed, and recorded that `six_dof` was 6.1% worse than `legacy` on the mixed
disturbance (position RMS 9.342 mm against 9.914 mm), while noting that "performance
across seeds, frequencies, poses and PID profiles is unverified."

Stage 5 answers whether that regression is a property of the law or a property of that
run. It is a paired experiment: 19 conditions x 3 seeds x 3 modes, every mode of a
`(seed, case)` triple driven by the same waveform file, the same scoring window and the
same stimulus.

The [steady recovery follow-up](rotation_gate.md#steady-recovery-follow-up) adds
post-disturbance recovery measurement and a separate paired rerun of the
quarantined `29185063/trans_xyz_phase` condition.

This document covers **three sweeps of the same grid**, and only the third should be quoted.

1. **Sweep 1** ran the grid as designed. Diagnosing it turned up two confounds: a 23 mm
   gravity walk-off and a self-excitation latch in the `six_dof` law.
2. **Sweep 2** fixed both in the harness. It removed the bias and most of sweep 1's verdicts
   with it, because returning the gantry between cases and then *dropping* the velocity
   command left the base moving by a residual that varied case to case. Scatter rose 2.66x.
3. **Sweep 3** ramps that command out over 1.5 s instead of dropping it, and lets the base go
   quiet while the position loop still holds it. Scatter fell by half, resolution came back to
   sweep 1's level without sweep 1's confounds, and the quarantine shrank from 21 runs to 3.

All three sets of numbers are kept, because the differences between them are themselves the
finding: **this grid's case-level verdicts were not stable until the handover between cases
was.** See [What the ramped release changed](#what-the-ramp-changed).

**The 6.1% does not replicate**, in either sweep. Over three seeds the mixed-disturbance
difference is -0.1% (sweep 1) and +0.6% (fixed), unresolved both times.

**The third sweep found the benefit the first two could not.** It is concentrated in one
place, and that place is exactly where the physics says it should be:

- **`six_dof` cuts error sharply on `pulse_trans`:** orientation RMS **-52.9%**
  (12.87 -> 6.06 mrad), position RMS **-24.9%** (9.34 -> 7.01 mm), peak tip speed **-40.6%**,
  peak orientation **-64.1%**, arm joint speed **-37.9%**. All 3/3, per-seed position
  differences -2.25, -1.51 and -3.22 mm. `pulse_trans` is the only case in the grid with a
  **peak** base acceleration far above the rest - 2.59 m/s^2 against 0.76 for the next
  highest - and it is the only case where `six_dof` beats *both* other modes. This is the
  amplitude-regime prediction in [Why the error does not move](#why-the-error-does-not-move)
  coming true inside the grid.
- **`six_dof` costs error where there is nothing to compensate:** on `zero`, +23.7% position
  and +29.0% orientation, and it roughly doubles peak tip speed (24.5 -> 48.6 mm/s). 3/3.
- **`six_dof` improves the rotational components of `trans_x`** - the case it was built for -
  by 39.6% on `rx` and 30.1% on `ry`, with aggregate orientation -7.3%, all 3/3. Five other
  cases lean the same way without resolving (`trans_z` -9.6%, `pulse_rot` -15.6%,
  `trans_xyz_low` -4.9%, `pitch` -2.8%, `trans_xyz` -1.2%, each 2/3), but **`trans_y` does
  not** (+0.6%, 1/3) and **`trans_xyz_high` goes the other way** (+2.25%, degraded 3/3). So
  this is a `trans_x` result with a suggestive trend behind it, not a general one.
- **`legacy` alone makes `pulse_trans` worse**, +23.0% position against `off`, which is why
  `six_dof`'s gain there is partly repair of `legacy` rather than gain over `off`: the three
  modes read 7.60, 9.34 and 7.01 mm.
- **`legacy` does cut arm joint effort, on three cases**: `pulse_rot` -9.3%, `trans_y` -2.6%,
  `trans_xyz` -1.8%, all 3/3. That is a partial return of sweep 1's withdrawn claim, at a
  third of the size and on a third of the cases.
- **The `roll_pitch` orientation result is withdrawn.** Three sweeps gave +1.73% degraded,
  -5.66% improved and -0.58% unresolved. The effect is not real; only its `z_rms_mm`
  component replicates, and that is a `legacy`-vs-`off` result, not a `six_dof` one.

Sweep 1's headline - both laws cutting the arm's joint effort by 7-11% - **does not
replicate at that size.** Sweep 2 found no verdict-backed joint-effort improvement anywhere
and measured +3 to +5% on the cases where sweep 1 measured -8 to -11%. Sweep 3, with the
scatter halved, finds the effect again but at a third the size and on a third the cases
(`pulse_rot` -9.3%, `trans_y` -2.6%, `trans_xyz` -1.8%). **Quote the sweep-3 numbers, not
sweep 1's.**

Most of the grid still sits 13x below the base acceleration at which `legacy` was originally
validated, which is why most of it stays unresolved;
see [Why the error does not move](#why-the-error-does-not-move). `pulse_trans` is the one
case that reaches into that regime, and it is the one case where the six-axis law clearly
pays. An amplitude sweep is still the obvious next experiment.

## What was run

| | |
|---|---|
| Conditions | 19 (see the grid below) |
| Seeds | 60241 (Stage 4's), 7310411, 29185063 (both held out before any run) |
| Modes | `off`, `legacy`, `six_dof` |
| Mode runs | 9, each in its own fresh Gazebo instance |
| Cases executed | 170 of 171 |
| Paired triples | 56 of 57 |
| Wall clock | 37 min (08:08:25 - 08:45:29 UTC, 2026-12-03) |
| Raw traces | 489 MB |

The one loss: `trans_z` / seed 7310411 / `six_dof` aborted with `missing stamped input`
after `gantry_disturbance` reported `base orientation timestamp is stale or in the
future, withholding linear acceleration`. That triple is dropped from pairing rather
than compared against two modes.

### The condition grid

Written by [`cases_stage5.py`](cases_stage5.py), run in this order:

| # | Case | Drives | Held out |
|---|---|---|---|
| 1 | `zero` | nothing - the quiet baseline | |
| 2-4 | `trans_x`, `trans_y`, `trans_z` | one prismatic axis each | |
| 5-6 | `trans_xy`, `trans_xyz` | two and three axes together | |
| 7-9 | `roll`, `pitch`, `yaw` | one attitude axis each | |
| 10-11 | `roll_pitch`, `rpy` | two and three attitude axes | |
| 12 | `mixed` | all three prismatic + all three attitude | |
| 13-14 | `trans_xyz_low`, `trans_xyz_high` | translation at 0.6x and 1.8x the nominal band | band |
| 15-16 | `mixed_low`, `mixed_high` | mixed at 0.6x and 1.8x | band |
| 17 | `trans_xyz_phase` | nominal translation, phases redrawn from a different key | phase |
| 18-19 | `pulse_trans`, `pulse_rot` | a single smooth half-cycle, 1 s, scored over 3 s | |

Bands hold peak base acceleration roughly constant (~0.46 m/s^2 commanded) while
trading displacement against frequency: `nominal` 6 mm over 0.5-1.75 Hz, `low` 16 mm over
0.3-1.05 Hz, `high` 1.9 mm over 0.9-3.15 Hz. The pulse cases use
`normalisation: none` with one tone at `1/(2*T)` - under the default `peak`
normalisation a phase-zero tone would be divided by `max|sin|` over the 0.1 s hold and
the amplitude would blow up.

### What is held identical across the three modes

- **The stimulus.** One manifest per seed block, written once and then read-only.
  `verify_stage5_batch.py` re-hashes every waveform file against `manifest.yaml` before
  launching it, so an edited or stale YAML stops that case instead of quietly running a
  different experiment. `config_sha256` is carried into every output row and
  `analyze_stage5.py` refuses to pair a triple whose hashes, seeds or axis lists disagree.
- **The scoring window.** Checked numerically, not just by name: the analysis drops a
  triple whose window start or duration spreads by more than 1e-6 s.
- **The seed.** Phases are drawn through `axis_seed`, which is SHA-256 based rather than
  numpy's `SeedSequence.spawn_key`, so the same seed gives the same waveform across numpy
  versions. Verified byte-identical between numpy 1.17.4 / PyYAML 5.3.1 (the VM) and
  numpy 1.26.4 / PyYAML 6.0.1 (the laptop).

### What is *not* held identical, and why

**The target pose is latched per run, not pinned across modes.** This reverses the
design agreed at the start, because the first smoke run measured it to be wrong.

With the target pinned from the reference mode, `legacy`'s `zero` case read 7.83 mm
against Stage 4's 2.16 mm. The error was a pure standing bias: mean (4.75, 2.79, -5.57) mm
with standard deviation (0.008, 0.020, 0.008) mm. The arm was sitting perfectly still,
7.8 mm away from a pose it had never occupied. `shoulder_pan` settles at +0.00185 rad in
one Gazebo instance and -0.00223 rad in another - 4.1 mrad, about 2.1 mm at the tip - and
these joints are springs with no integral term, so commanding one 2.1 mm off its rest
point buys a permanent offset that the loop's finite stiffness amplifies to 7.8 mm.

Longer settling does not help: adding a pre-latch settle moved `legacy`'s reference offset
from 2.15 mm to 4.31 mm. Different instances reach genuinely different equilibria; this is
not a transient. Across the full sweep `settle_spread_mm` ran 0.1841 / 4.2496 / 4.4519 mm
(min / median / max), so pinning would have injected up to ~4.45 mm of standing error into
a comparison whose real differences are tenths of a millimetre.

So each mode latches and is scored against its own handover pose, and the spread is
*measured and reported* (`settle_spread_mm`, `arm_ref_offset_mm`) rather than assumed
away. `--pin-target` reproduces the old behaviour and warns. The sweep confirms nothing
was pinned: `pin_offset_mm` max 0.000000, `target_source` uniformly `measured`.

## Results

Figures are the mean paired difference over three seeds. **degraded**/**improved** needs
`|mean| > 2 x SEM` *and* all three seeds agreeing on sign; **leaning worse/better** is a
unanimous sign with a smaller margin; **unresolved** means the seeds disagree.

Three sweeps are reported. **Sweep 3 is the authoritative measurement** - nothing in it runs
at a displaced base, nothing in it latches, and the base is quiet when each case starts - so
read [Sweep 3: the authoritative results](#sweep-3-the-authoritative-results) and quote only
that. Sweeps 1 and 2 are kept below because the two confounds and their fixes are the reason
to trust sweep 3, and because sweep 2's near-silence is what the third sweep explains.

<a id="what-the-fixes-changed"></a>
### What the fixes changed: bias out, variance in

The fixes did what they were meant to. They also made the experiment less able to resolve
anything, and that is the single most important thing to know about these results.

| | sweep 1 | fixed |
|---|---|---|
| `improved` | 14 | 4 |
| `leaning better` | 7 | 7 |
| `unresolved` | 300 | **354** |
| `leaning worse` | 31 | 12 |
| `degraded` | 78 | 53 |

Per-seed scatter of the paired difference grew by a **median factor of 2.66** across 430
case-metric rows, and grew at all on 70% of them. On aggregate position error the growth is
3-8x on most cases:

| Case | SEM sweep 1 | SEM fixed | ratio |
|---|---|---|---|
| `yaw` | 0.130 | 1.013 | **7.8x** |
| `roll` | 0.132 | 0.765 | 5.8x |
| `pulse_rot` | 0.265 | 1.117 | 4.2x |
| `pulse_trans` | 0.464 | 1.860 | 4.0x |
| `trans_xyz` | 0.066 | 0.260 | 3.9x |
| `trans_x` | 0.144 | 0.501 | 3.5x |
| `zero` | 0.677 | **0.163** | **0.24x** |

`zero` is the exception, and it is the diagnostic. Its scatter *fell* fourfold, because the
bistable latch was that case's dominant variance source and the fix prevents it. Everywhere
else the re-home is itself the new variance: it drives the gantry and releases it, leaving
residual motion that varied from 16 to 81 mrad/s before the retries settled it, and the
number of retries differs case to case. So each case now begins from an unbiased but less
repeatable state.

**Sweep 1 was precise and biased. Sweep 2 was unbiased and under-powered.** Neither is
simply better: sweep 1's verdicts cannot be trusted because the base walked 23 mm and two
`zero` cases latched; sweep 2's silence is not evidence of no effect, it is three seeds being
too few at its noise level. At the time I concluded that recovering the resolution needed more
seeds rather than another fix. **That was wrong, and sweep 3 is the correction**: the noise
was not seed-to-seed physics, it was the handover between cases, and fixing it recovered the
resolution at the same three seeds. See
[What the ramped release changed](#what-the-ramped-release-changed-resolution-restored).

<a id="what-the-ramp-changed"></a>
### What the ramped release changed: resolution restored

Sweep 2 returned the gantry to home between cases with a position loop and then stopped
publishing. The velocity group holds its last command, so "stopping" meant a step to zero -
which rings the base - and each case therefore started from a slightly different residual
motion. That residual was the dominant source of run-to-run scatter.

Sweep 3 changes the handover in four ways: the attitude command is ramped in from the live
reading rather than stepped to home; the position loop holds until the worst axis is inside
25 um; the harness then waits up to 8 s for the measured base rate to drop under 4.0 mrad/s
**while the loop is still holding**, so the wait costs no gravity sag; and the velocity command is ramped out over 1.5 s
before exact zeros are published.

| | sweep 1 | sweep 2 | sweep 3 |
|---|---|---|---|
| gravity walk-off | 23 mm | fixed | fixed |
| self-excitation latch | present | quarantined | quarantined |
| SEM of paired difference, median vs sweep 2 | 0.38x | 1.00x | **0.52x** |
| same, aggregate position/orientation | - | 1.00x | **0.31x** |
| runs the harness's own gate flagged | - | 7 | **1 of 171** |
| runs quarantined by the exporter | - | 21 | **3** |
| conditions quarantined | - | 7 | **1** |
| settle retries | - | - | 9, over 7 of 171 runs |
| held base rate, median / p95 / max | - | - | 3.65 / 3.98 / 44.0 mrad/s |
| runs above 5 mrad/s at the start | not measured | not measured | **1 of 171** |

**The ramp works by making the start state uniform, not by making it quiet.** The settle wait
ends when the measured base rate drops under its 4.0 mrad/s tolerance, and that is what
happens: 170 of the 171 runs reach it, usually within 0.71 s, and the held rate then clusters
just under the tolerance - median 3.65, p95 3.98 mrad/s. The base is therefore still moving a
little when each case begins; what changed is that it is moving by *the same* little amount
every time, which is all a paired comparison needs. Exactly one run misses it:
`29185063/off/trans_xyz_phase` times out after 8.03 s at 44.0 mrad/s, and that is the one
condition the exporter quarantines. Driving the rate to zero would need a position loop on all
six axes instead of a timed ramp, which is the obvious next refinement and was not needed for
this sweep.

So sweep 3 has close to sweep 1's resolution without sweep 1's two confounds: its median SEM
is 1.14x sweep 1's on `six_dof`-vs-`legacy` and 1.49x on `legacy`-vs-`off`, while the start
state is clean. On the aggregate position and orientation metrics it is actually *better* than
sweep 1 on `six_dof`-vs-`legacy` (0.75x) and worse on `legacy`-vs-`off` (2.28x).

Verdict counts moved accordingly. `six_dof` vs `legacy`, across all 456 case-metric rows:

| verdict | sweep 2 | sweep 3 |
|---|---|---|
| improved | 4 | **55** |
| leaning better | 7 | 29 |
| unresolved | 354 | **258** |
| leaning worse | 12 | 9 |
| degraded | 53 | **79** |
| no data | 26 | 26 |

**117 rows gained a verdict and 21 lost one.** The grid did not change; the handover did.
`legacy` vs `off` moved less - 58 gained, 47 lost, and its median SEM fell only to 0.82x -
which is consistent with that comparison having been the less scatter-limited of the two.

### Sweep 3: the authoritative results

Everything below is 3/3 unanimous across seeds with `|mean| > 2x SEM`, on conditions that pass
every integrity check, from `stage5-summary.csv`.

**`six_dof` against `legacy`, where it wins:**

| case | metric | change | absolute (legacy -> six_dof) |
|---|---|---|---|
| `pulse_trans` | orientation RMS | **-52.93%** | 12.873 -> 6.059 mrad |
| `pulse_trans` | peak orientation | **-64.07%** | |
| `pulse_trans` | peak tip speed | **-40.56%** | |
| `pulse_trans` | arm joint speed RMS | -37.85% | |
| `pulse_trans` | position RMS | **-24.92%** | 9.342 -> 7.014 mm |
| `trans_x` | `rx` RMS | -39.57% | |
| `trans_x` | `ry` RMS | -30.13% | |
| `trans_x` | orientation RMS | -7.34% | |

`pulse_trans` is the only case where `six_dof` beats **both** other modes: the three-seed mean
position RMS reads `off` 7.596, `legacy` 9.342, `six_dof` 7.014 mm, and orientation 7.875,
12.873, 6.059 mrad. The per-seed position differences against `legacy` are -2.25, -1.51 and
-3.22 mm for seeds 60241, 7310411 and 29185063, so no one seed is carrying the mean.

`pulse_trans` is also the grid's outlier in **peak** base acceleration: 2.59 m/s^2 against
0.76 for the next highest case, while its RMS acceleration (0.393 m/s^2) is unremarkable and
below `mixed_high`'s. An inertial feedforward scales with instantaneous acceleration, so a
transient is exactly where it should pay and a steady multisine is not. That is the
amplitude-regime argument in [Why the error does not move](#why-the-error-does-not-move),
confirmed inside the grid rather than extrapolated past it.

**`six_dof` against `legacy`, where it loses:**

| case | metric | change | absolute (legacy -> six_dof) |
|---|---|---|---|
| `zero` | peak tip speed | +98.31% | 24.5 -> 48.6 mm/s |
| `zero` | peak position | +96.13% | |
| `zero` | orientation RMS | +28.97% | |
| `zero` | position RMS | +23.67% | 2.318 -> 2.866 mm |
| `trans_xyz_high` | position RMS | +3.60% | |
| `mixed` | position RMS | +2.95% | |

`zero` commands no base motion at all, so every newton-metre `six_dof` applies there is error
it created. It is the largest degradation in aggregate error anywhere in the sweep, and the
near-doubling of peak tip speed is the largest single number in it.

**`legacy` against `off`:** `legacy` improves `roll_pitch`'s `z` RMS by **-3.62%**, 3/3 -
the one aggregate-component gain that replicates, in sweeps 2 (-3.78%) and 3, though not in
sweep 1 (+2.27%, unresolved). The joint-effort claim partially returns - `pulse_rot` -9.29%,
`trans_y` -2.55%, `trans_xyz` -1.79%, all 3/3. That is a third the size of sweep 1's withdrawn
7-11% and on three cases instead of nine, but it is no longer nothing. Against that, `legacy`
makes `pulse_trans` **worse** by +22.99% position and `pulse_rot`'s `x` component worse by
+42.58%. `legacy` is the worst of the three modes on the one case where base dynamics matter
most.

**Withdrawn:** `roll_pitch` aggregate orientation. Three sweeps gave +1.73% (degraded, 3/3,
SEM 0.016), -5.66% (improved, 3/3, SEM 0.255) and -0.58% (unresolved, 1/3, SEM 0.416). The
ramped sweep has the largest SEM of the three on that metric, so this is not a resolution
problem that more seeds would fix - the three sweeps disagree in sign. The claim is withdrawn.
Its `z_rms_mm` component does replicate and is kept above.

### Sweep 2 and sweep 1, for the record

The sections below are kept as the audit trail for how the two confounds were found and what
they cost. **Do not quote their numbers as results** - they are superseded by sweep 3 above.

### Sweep 2: what survived the fixes

Fifty-seven verdict-backed results for `six_dof` against `legacy`; 47 on conditions that pass
the cross-mode check, of which 32 are `applied_*` or `offset_*` - the law's own injected
output, not outcomes. The 15 real outcome results reduce to three statements.

**`six_dof` costs error on a quiet base, and this is now the most trustworthy number in
either sweep** - the one case whose precision improved:

| Case | Metric | Delta | % | Seeds | Verdict |
|---|---|---|---|---|---|
| `zero` | `xyz_rms_mm` | +0.534 mm | +26.2% | 3/3 | **degraded** |
| `zero` | `orientation_rms_mrad` | +1.050 mrad | +29.0% | 3/3 | **degraded** |

Sweep 1 reported +87.6% and +114.7% here. Most of that was the latch. With the latch
prevented, the real cost of running `six_dof` on a base that is not moving is about a
quarter of the error, not a doubling - and it is a genuine cost, not an artifact, because it
survives at 3/3 with four times the precision.

The two rows above are the aggregates; `zero` degrades on eleven metrics in all, between
+21.7% and +30.7%, covering both position and orientation, RMS and peak. The single
improvement anywhere on `zero` is `tip_speed_peak_mm_s` at -4.31%, which is the law damping
one transient while adding standing error.

**`six_dof` always applies more control effort**, including where it buys nothing. `legacy`
applies exactly 0.000 N*m on the rotation-only cases, so the percentage is undefined:

| Case | `applied_rms_nm` delta | Seeds |
|---|---|---|
| `zero` | +0.194 N*m | 3/3 **degraded** |
| `pulse_rot` | +0.167 N*m | 3/3 **degraded** |
| `rpy` | +0.097 N*m | 3/3 **degraded** |
| `roll_pitch` | +0.096 N*m | 3/3 **degraded** |
| `pitch` | +0.089 N*m | 3/3 **degraded** |
| `mixed_high` | +0.052 N*m (+20.0%) | 3/3 **degraded**, but see the cross-mode note below |
| `roll` | +0.046 N*m | 3/3 **degraded** |
| `yaw` | +0.029 N*m | 3/3 **degraded** |
| `trans_xyz` | **-0.006 N*m (-2.7%)** | 3/3 **improved** |

`trans_xyz` is the only case where `six_dof` is cheaper than `legacy`, by 2.7%. Eight of the
nine rows are on conditions that pass the cross-mode check; `mixed_high` is not, and should be
dropped from the reading. The pattern holds without it.

**`six_dof` degrades the one condition where `legacy` works.** On `roll_pitch` - rotation
only, nominal band, the case where `legacy` improves aggregate orientation by 5.66% - adding
the six-axis terms costs `ry_rms_mrad` +8.12% and `z_rms_mm` +6.01%, both 3/3 degraded. The
only other driven-case outcome verdict is `trans_xyz_low` `y_rms_mm` at +1.00%. So where
`legacy` has a measurable benefit, `six_dof` gives part of it back.

Every **aggregate** position and orientation comparison on every driven case is
**unresolved** in the fixed sweep; the `zero` case and these three components are the whole
of what resolves.

### Sweep 2: seven conditions whose pairing does not hold

The Stage 6 export checks something the pairing analysis does not: whether the three modes of
a condition actually *began* from the same state. On seven conditions they did not, and the
spread is large:

| Condition | Pre-case base rate spread across modes |
|---|---|
| `60241/trans_xyz_phase` | 43.1 mrad/s |
| `7310411/mixed_low` | 42.9 mrad/s |
| `29185063/trans_xyz_phase` | 41.8 mrad/s |
| `29185063/mixed_high` | 41.5 mrad/s |
| `60241/mixed_low` | 41.3 mrad/s |
| `29185063/mixed_low` | 38.9 mrad/s |
| `29185063/trans_xyz_high` | 10.9 mrad/s |

All seven sit in one place. Ranking the 19 cases by base acceleration RMS puts
`trans_xyz_high`, `mixed_low`, `mixed_high` and `trans_xyz_phase` - cases 14 to 17, a
contiguous block - at 0.410, 0.355, 0.405 and 0.344 m/s^2, the top of the grid, each one
preceded by another case in that same block. **Seven of the twelve conditions in that block
trip the check, and none outside it does.** Which mode is the elevated one varies: `six_dof`
in four, `legacy` in two, `off` in one, and two modes at once in `60241/mixed_low`. The
per-mode numbers are tabulated in [`stage6_export.md`](stage6_export.md).

**The mechanism cannot be read off this sweep, and an earlier draft of this section claimed it
could.** Separating a ringdown from the `six_dof` latch needs the *trend* of the base rate,
not its level - a ringdown decays, the latch does not - and the `unrest_decay` column that
measures it was added after this sweep ran. The fixed sweep recorded only
`unrest_rate_mrad_s`. So the statement that these were ringdowns outlasting the inter-case
settle was an inference from the cases' position in the grid, not a measurement, and it should
not have been written as one.

What the third sweep's smoke run shows, with the decay column present, is that **at least some
of them are the latch**: `six_dof` on `mixed_low` and `mixed_high` held 40-46 mrad/s with decay
1.00, 1.06 and 0.99 through a full 8 s of being held stationary by a closed position loop. A
ringdown does not survive that. `legacy`'s elevated readings are a different matter - that mode
has no rotational terms and cannot latch - so the seven are probably not one phenomenon. The
third sweep carries the column throughout and will say.

A paired difference taken across modes that started differently is not attributable to the
law, so **the fixed sweep's verdicts for `mixed_low`, `mixed_high`, `trans_xyz_high` and
`trans_xyz_phase` should be set aside**, including the `trans_xyz_high` result reported below.
Those 21 runs of 171 are quarantined out of the Stage 6 training set.

`analyze_stage5.py` now carries the evidence into `stage5-paired.csv` so this is visible
without opening the export: `all_modes_clean`, `unrest_spread_mrad_s`, `held_spread_mrad_s`
and `max_unrest_decay`, one row per condition. It reports rather than filters - the summary
still includes every condition - so **`unrest_spread_mrad_s > 10` is the filter to apply**,
and it independently reproduces the same seven conditions the exporter quarantines. The
harness's own per-case gate flagged only 7 of those 21 runs, because it looked at one mode at
a time; the cross-mode check is in [`export_stage6.py`](export_stage6.py)'s `cleanliness()`.

### Sweep 2: `legacy` against `off`

Eighty-three verdict-backed results, of which 49 are on conditions that pass the cross-mode
check. Most of them are not outcomes: 34 are `applied_*` or `offset_*`, the torque the law
injects and the command offset it produces. Those are 3/3 **degraded** almost everywhere by
construction - the law applying torque where `off` applies none - and say only that it runs.

Stripping those out, the real outcome results on non-quarantined conditions are:

| Case | Metric | Delta | % | Verdict |
|---|---|---|---|---|
| `roll_pitch` | `orientation_rms_mrad` | **-0.548 mrad** | **-5.66%** | **improved** |
| `roll_pitch` | `x_rms_mm` | -0.152 mm | -5.25% | **improved** |
| `roll_pitch` | `ry_rms_mrad` | -0.245 mrad | -4.13% | **improved** |
| `roll_pitch` | `z_rms_mm` | -0.116 mm | -3.78% | **improved** |
| `pulse_rot` | `y_rms_mm` | -0.379 mm | -12.01% | **improved** |
| `trans_xyz` | `z_rms_mm` | -0.093 mm | -2.46% | **improved** |
| `mixed` | `x_rms_mm` | -0.073 mm | -1.65% | **improved** |
| `trans_xyz` | `tip_speed_peak_mm_s` | +48.66 mm/s | **+38.79%** | **degraded** |
| `mixed` | `orientation_peak_mrad` | +7.09 mrad | +23.86% | **degraded** |
| `rpy` | `tip_speed_peak_mm_s` | +25.59 mm/s | +20.95% | **degraded** |
| `trans_xyz_low` | `tip_speed_peak_mm_s` | +27.00 mm/s | +17.50% | **degraded** |
| `mixed` | `joint_speed_rms_rad_s` | +0.017 rad/s | +13.72% | **degraded** |
| `pulse_trans` | `command_rate_rms_rad_s` | +0.009 rad/s | +12.14% | **degraded** |
| `mixed` | `xyz_peak_mm` | +1.836 mm | +10.24% | **degraded** |
| `mixed` | `rz_rms_mrad` | +0.319 mrad | +3.12% | **degraded** |
| `trans_xyz_low` | `x_rms_mm` | +0.167 mm | +2.44% | **degraded** |
| `rpy` | `rx_rms_mrad` | +0.036 mrad | +0.79% | **degraded** |

All 3/3. Two things stand out.

**`roll_pitch` is the one condition where `legacy` improves an aggregate.** It improves on
every metric that resolves there - orientation by 5.66%, `ry` by 4.13%, and two position
components - with no degradation. It is a rotation-only disturbance at the nominal band.

The caveat is large and has to travel with the result: **sweep 1 measured this same metric as
1.73% worse, also 3/3, with a SEM 16x smaller.** The four fixed-sweep rows are internally
consistent, which sweep 1's were not (its `ry`, `x` and `z` rows were all unresolved at 2/3),
and the walk-off is a plausible reason sweep 1 got it wrong - `roll_pitch` is a rotation case,
so a base sitting 10-20 mm low changes the moment arm the attitude drives work through. But
that is an argument, not a measurement. The fixed sweep's own margin over `2 x SEM` is 7%.

**`legacy` raises peaks sharply on the translation-heavy cases.** `tip_speed_peak_mm_s`
degrades 17-39% on `trans_xyz`, `rpy` and `trans_xyz_low`, and `mixed` degrades on peak
position and peak orientation as well as on RMS joint speed. The RMS of position does not
move on any of them, so the law is not making the tracking worse on average; it is making the
*excursions* worse. That is consistent with a feedforward term that is correct in direction
but applied with the wrong timing - it adds command rate (`pulse_trans` +12.14%) and converts
it into transient tip motion. This is a real, resolved, three-seed finding on clean
conditions, and it is the strongest negative result in the fixed sweep for `legacy`.

For the record, the quarantined conditions showed `trans_xyz_high` degrading on position,
orientation and tip speed together (all +6.79%, 3/3) and `trans_xyz_phase` and `mixed_low`
improving. Those are the cross-mode-mismatched conditions and should not be used.

### The claim that did not survive

Sweep 1's strongest positive finding was that **both laws cut arm joint effort by 7-11%**,
3/3 on eight conditions - six for `legacy` against `off` (`trans_x`, `trans_xy`, `trans_xyz`,
`trans_y`, `trans_z`, `trans_xyz_high`) and two for `six_dof` against `legacy` (`pulse_rot`,
`trans_xyz_low`). **That does not survive the fixed sweep,** and it fails in the way that
matters most:

| Case | `legacy` - `off` joint effort, sweep 1 | fixed sweep |
|---|---|---|
| `trans_z` | -11.39% improved | **+3.77%** unresolved 2/3 |
| `trans_xy` | -11.02% improved | **-0.84%** unresolved 2/3 |
| `trans_xyz` | -9.83% improved | **+3.49%** unresolved 1/3 |
| `trans_x` | -8.79% improved | **+3.75%** unresolved 1/3 |
| `trans_y` | -7.93% improved | **+4.62%** unresolved 2/3 |
| `trans_xyz_high` | -1.27% improved | **-0.43%** unresolved 2/3 |

Five of the six changed sign. Not one case in the fixed sweep shows a verdict-backed
joint-effort improvement for either law, and the only verdict-backed joint-effort result in
the whole fixed sweep is `mixed_high` getting 3.04% *worse* under `legacy` - a condition that
is itself quarantined by the cross-mode check.

The effect was marginal in sweep 1 to begin with: `trans_xy` was -21.31 N*m against a SEM of
9.95, barely past the `2 x SEM` bar. With 2.66x the scatter it falls under. A mean that
reverses sign and stays inside the scatter is not a reduced effect, it is **no measured
effect**: the claim is withdrawn rather than revised, and three seeds at this noise level
cannot settle it in either direction. It should not be quoted as a result.

### Sweep 1's results, for the record

These were measured with the base walking up to 23 mm over nineteen cases and with the
`zero` case of two `six_dof` seeds latched. They are better resolved than the fixed sweep's
and should not be read as more reliable.

`six_dof` - `legacy`, position RMS: `zero` +2.113 mm/+87.6% 3/3 degraded (mostly latch);
`pulse_rot` +0.582 mm/+12.7% 3/3 degraded (**unresolved in the fixed sweep**);
`trans_z` +0.171 mm/+3.8%; `trans_xyz_high` +0.331 mm/+2.6% leaning worse (**sign reverses to
-4.81% in the fixed sweep**). Orientation RMS: `zero` +4.950 mrad/+114.7% 3/3;
`trans_x` +0.751 mrad/+12.5% 3/3 degraded (**unresolved in the fixed sweep**);
`pulse_rot` +1.414 mrad/+12.3%. `six_dof` improvements clustered in the `low` band on
orientation components: `mixed_high` `ry` -8.28%, `trans_xyz_low` `ry` -4.20%, `rx` -2.81%,
`mixed_low` `z` -1.35%, all 3/3 improved - **all unresolved in the fixed sweep.**

Across all metrics and both comparisons, 10 verdicts were gained, 45 lost to `unresolved`,
and **five reversed direction outright** - a verdict-backed `degraded` becoming a
verdict-backed `improved`, or the reverse:

| Comparison | Case | Metric | Sweep 1 | Fixed |
|---|---|---|---|---|
| `legacy`-`off` | `roll_pitch` | `orientation_rms_mrad` | +1.73% degraded 3/3 | **-5.66% improved 3/3** |
| `legacy`-`off` | `mixed_low` | `orientation_rms_mrad` | +1.98% degraded 3/3 | -1.78% improved 3/3 |
| `legacy`-`off` | `mixed_low` | `rz_rms_mrad` | degraded 3/3 | improved 3/3 |
| `six_dof`-`legacy` | `zero` | `tip_speed_peak_mm_s` | degraded 3/3 | improved 3/3 |
| `six_dof`-`legacy` | `trans_xyz_low` | `y_rms_mm` | leaning better | degraded 3/3 |

Two of the three `mixed_low` rows are on a quarantined condition. **`roll_pitch` is not**, and
it is the one condition the fixed sweep otherwise presents as `legacy`'s clearest success - so
that success is a direct contradiction of sweep 1, where the same metric was unanimously
*worse*. Sweep 1's SEM there was 0.016 against the fixed sweep's 0.255, and -0.5484 clears its
own `2 x SEM` bar of 0.511 by 7%. Neither sweep can overrule the other on this.

Most of the rest is the scatter widening: means moved, sometimes changing sign
(`trans_xyz_high` position goes from +2.6% to -4.8%) without either verdict surviving. So the
fixes did not merely reveal that sweep 1's conclusions were under-supported - on five rows
they inverted them.

### Aggregate position error, sweep 2

Mean `xyz_rms_mm` over three seeds:

| Case | `off` | `legacy` | `six_dof` |
|---|---|---|---|
| `zero` | 2.672 | 2.037 | 2.571 |
| `trans_x` | 4.673 | 4.544 | 4.914 |
| `trans_y` | 5.668 | 5.586 | 5.663 |
| `trans_z` | 4.707 | 4.568 | 4.891 |
| `trans_xy` | 6.515 | 6.447 | 6.498 |
| `trans_xyz` | 7.410 | 7.418 | 7.441 |
| `roll` | 4.083 | 4.002 | 4.478 |
| `pitch` | 4.924 | 4.956 | 5.189 |
| `yaw` | 4.594 | 4.662 | 5.474 |
| `roll_pitch` | 5.771 | 5.517 | 5.742 |
| `rpy` | 6.364 | 6.268 | 6.289 |
| `mixed` | 9.075 | 9.064 | 9.122 |
| `trans_xyz_low` | 13.918 | 14.067 | 14.161 |
| `trans_xyz_high` | 11.762 | 12.560 | 11.955 |
| `mixed_low` | 17.751 | 17.693 | 17.640 |
| `mixed_high` | 11.261 | 11.204 | 11.813 |
| `trans_xyz_phase` | 7.601 | 7.294 | 7.596 |
| `pulse_trans` | 7.399 | 8.202 | 8.356 |
| `pulse_rot` | 4.847 | 4.707 | 4.764 |

Against sweep 1 the fixed sweep's means move by a median of -0.008 mm (range -1.954 to +0.851), rising on 28 of 57 mode-case values. The walk-off removal and the extra per-case re-home transient act in opposite directions, and neither dominates: the absolute level is not what the fixes changed, the scatter is.

### How to read the metrics

Three families, which do not say the same thing and are easy to conflate:

- **Tip error** - `xyz_rms_mm`, `orientation_rms_mrad`, per-axis `x/y/z_rms_mm`,
  `rx/ry/rz_rms_mrad`, `cross_*`. The end-effector's deviation from its static target. This
  is what the feedforward exists to reduce.
- **Work done** - `tip_speed_rms_mm_s` (how fast the tip moves in the world, the target being
  static), `joint_effort_rms_nm` (norm RMS of the seven *arm* joints' measured effort,
  name-indexed out of `/joint_states` so the gantry's newtons never mix in),
  `joint_speed_rms_rad_s`.
- **What the law injects** - `applied_rms_nm` (`commanded_torque`), the four torque terms,
  `offset_*_mrad` (`inertial_offset`), `command_rate_*`. These are *inputs*, not outcomes. A
  smaller injected offset is not an improvement, it is a different command; these columns are
  reported so the law's activity can be audited, not scored.

<a id="why-the-error-does-not-move"></a>
### Why the error does not move

`legacy` has a validated 24.2% tip-error benefit on record (0.997 -> 0.756 mm position RMS,
archived X-axis test). That test ran a 20 mm, 13-tone 0.5-8 Hz multisine, which commands a
peak base acceleration of **9.62 m/s^2**. This grid delivers, measured at the base:

| Case | accel RMS | accel peak |
|---|---|---|
| `zero` | 0.0090 | 0.0097 m/s^2 |
| `trans_x` | 0.1314 | 0.2559 m/s^2 |
| `trans_xyz` | 0.3502 | 0.6322 m/s^2 |
| `mixed` | 0.3593 | 0.7122 m/s^2 |
| `mixed_high` | 0.3972 | 0.7640 m/s^2 |
| `pulse_trans` | 0.3931 | 2.5901 m/s^2 |

The grid's hardest steady case runs at **13x less** base acceleration than the regime in
which the feedforward's error benefit was shown. The inertial term scales with base
acceleration, so at 0.7 m/s^2 the correction is a small fraction of what the validated test
exercised, and it sits inside the run-to-run scatter.

This applies retrospectively to Stage 4: its six-axis comparison used 6 mm tones at
0.5-1.75 Hz, the same ~0.46 m/s^2. **Stage 4's comparison was taken at roughly a tenth of the
excitation at which the feedforward demonstrably reduces tip error.** Only its archived
X-axis regression test was in the validated regime, and that one showed the benefit.

The bands were chosen to hold acceleration roughly constant across them, which in hindsight
was the wrong invariant: it pins the whole grid to one excitation level instead of sweeping
the axis that matters. An amplitude sweep from 6 mm up to and past the 20 mm validated point
is the obvious next experiment, and it is cheap - the harness takes `--cases` and the grid is
a table in [`cases_stage5.py`](cases_stage5.py).

## Re-run commands

Everything below runs on the VM. All three scripts source ROS internally. The scripts live in
an overlay workspace, **not** in `~/ur5e_sim_ws/src`, at
`/home/administrator/ur5e-stage5/ws/src/docs/experiments/multisine_xyz/` - written `$S` below.
Changes made on Windows have to be `scp`'d there to take effect.

Full sweep - 3 seeds x 3 modes x 19 cases, ~37 min, must be detached:

```bash
ssh ur5e-vm 'S=/home/administrator/ur5e-stage5/ws/src/docs/experiments/multisine_xyz; source /home/administrator/ur5e-stage5/overlay-env.sh; nohup setsid bash $S/run_stage5_sweep.sh /home/administrator/ur5e_sim_ws/experiment_results/stage5_ramp2 > /home/administrator/ur5e_sim_ws/experiment_results/stage5_ramp2_nohup.log 2>&1 &'
```

Four re-home parameters are tunable without editing a default, because the sweep script
forwards them as typed flags: `UR5E_STAGE5_RAMP` (seconds to ramp the attitude command in and
the velocity command out), `UR5E_STAGE5_SETTLE` (rad/s that ends the settle wait),
`UR5E_STAGE5_SETTLE_DEADLINE` (seconds to wait for it) and `UR5E_STAGE5_UNREST` (the per-case
start-state gate). **The third sweep ran with `UR5E_STAGE5_RAMP=1.5` and otherwise the
defaults**; reproducing it needs that one variable set.

Poll it - wait on the marker in the log, never on `pgrep -f`, which matches its own
command line:

```bash
ssh ur5e-vm 'tail -5 /home/administrator/ur5e_sim_ws/experiment_results/stage5_ramp/sweep.log'
```

A smoke run - one seed, three modes, three cases, ~4 min:

```bash
ssh ur5e-vm 'source /home/administrator/ur5e-stage5/overlay-env.sh; \
  bash .../run_stage5_sweep.sh /home/administrator/ur5e_sim_ws/experiment_results/stage5_smoke \
    --seeds 60241 --cases zero trans_x pulse_rot'
```

One mode in an existing block:

```bash
ssh ur5e-vm 'source /home/administrator/ur5e-stage5/overlay-env.sh; \
  bash .../run_stage5_batch.sh /home/administrator/ur5e_sim_ws/experiment_results/stage5/block-60241 \
    six_dof /home/administrator/ur5e_sim_ws/experiment_results/stage5/manifest/seed-60241 \
    --shared .../block-60241/shared.yaml'
```

Waveforms only, no ROS, locally checkable:

```powershell
python docs/experiments/multisine_xyz/cases_stage5.py --preflight
```

```powershell
python docs/experiments/multisine_xyz/cases_stage5.py --list
```

Re-analyse an existing sweep (runs anywhere, no ROS):

```powershell
python docs/experiments/multisine_xyz/analyze_stage5.py <sweep root> --out docs/experiments/multisine_xyz
```

Stage 6 export and split - no ROS, ~2 min, reads the ramped sweep and writes the training set:

```bash
ssh ur5e-vm 'python3 /home/administrator/ur5e-stage5/ws/src/docs/experiments/multisine_xyz/export_stage6.py /home/administrator/ur5e_sim_ws/experiment_results/stage5_ramp --out /home/administrator/ur5e_sim_ws/experiment_results/stage6_ramp --with-command --sample 60241/pulse_trans'
```

The hold-out is a flag, so the five alternative splits are five more runs of the same
command - see [`stage6_export.md`](stage6_export.md) for `--holdout` and the measured counts.

Reproduce the pinned-target failure described above:

```bash
UR5E_STAGE5_PIN_TARGET=1 bash .../run_stage5_sweep.sh <out> --seeds 60241 --cases zero
```

## Data paths

Three sweeps are on the VM. **`stage5_ramp/` (549 MB) is the authoritative one** - sweep 3, the
results above. `stage5_fixed/` (546 MB) is sweep 2 and `stage5/` (489 MB) is sweep 1, both
kept because the comparison between the three is itself a finding. All have the same layout,
under `/home/administrator/ur5e_sim_ws/experiment_results/<sweep>/`:

| Path | Contents |
|---|---|
| `sweep.log` | one line per mode run with its exit status |
| `manifest/seed-<n>/` | the 19 waveform YAMLs for that block, `manifest.yaml`, `manifest.csv` |
| `block-<n>/shared.yaml` | the conditions the first mode recorded for the others to compare against |
| `block-<n>/<mode>/stage5-checks.csv` | 96 metrics x 19 cases, rewritten after every case |
| `block-<n>/<mode>/<case>-ee.csv` | end-effector pose trace, **whole run including ramps** |
| `block-<n>/<mode>/<case>-base.csv` | fitted base motion state |
| `block-<n>/<mode>/<case>-controller.csv` | the four torque terms and the command |
| `block-<n>/<mode>/<case>-joints.csv` | `/joint_states`, all 13 joints |
| `block-<n>/<mode>/{bringup,pid,verify}.log` | launch and run logs |

Raw traces deliberately cover the full run, ramps included, so a later stage can
re-window without re-running anything. Sweeps 2 and 3 have the `window_begin` /
`window_end` columns; reading sweep 1 without them silently scores the whole run and reports
position RMS about 1.4 mm low, which is why the Stage 6 exporter records `scored_from`.
Sweep 3 also carries `rehome_settle_s`, `rehome_settled_mrad_s` and `rehome_settled`, the
state of the base while the position loop still held it, which is the cleanest start-state
measurement of the three and what the exporter's START MISMATCH check prefers.

The Stage 6 export is at `experiment_results/stage6_ramp/` (136 MB): 168 clean runs in
`runs/`, 3 quarantined in `unclean/`, plus the manifests listed below. The hold-out manifests
are at `experiment_results/stage6_ramp_holdouts/`. Sweep 2's export is kept at
`experiment_results/stage6/`.

That export was rebuilt after two alignment fixes, neither of which touches anything in this
report: the fitted base state is now held on when it became readable rather than on the stamp
it carries, 35 ms earlier, and the exported orientation error is now measured against the
quaternion each run latched and was scored against rather than against its first aligned
pose. The second one is worth being explicit about, because it sounds like it should move the
orientation numbers above and does not - Stage 5's scoring always used the latched
quaternion; it was only the export's own channel that was derived. Same 171 runs, same
quarantine, same split. See [`stage6_export.md`](stage6_export.md).

In the repo, under `docs/experiments/multisine_xyz/`:

| File | Contents |
|---|---|
| `stage5-integrity.csv` | sweep 3: per-triple identity checks - hashes, window spread, settle spread, pin offsets |
| `stage5-paired.csv` | sweep 3: every paired `(seed, case)` difference for 24 featured metrics, plus the per-condition cleanliness columns to filter on |
| `stage5-summary.csv` | sweep 3: per-case mean difference, SEM, sign agreement, verdict - **the numbers to quote** |
| `stage5-sweep2-{integrity,paired,summary}.csv` | the same three for sweep 2, preserved for the comparison |
| `stage5-sweep1-{integrity,paired,summary}.csv` | the same three for sweep 1 |
| `stage6-schema.yaml` | every exported channel's unit, frame and note; joint orders |
| `stage6-index.csv` | one row per exported run, with its cleanliness verdict |
| `stage6-split.csv` | the train/test manifest for the default split, one row per condition |
| `stage6-split-{band,any,family,pulse,combined}.csv` | the same for the other five hold-outs that were run |
| `stage6-checks.json` | the export's integrity results, including the leakage test |
| `stage6-sample-60241-pulse_trans-{off,legacy,six_dof}.csv` | 200 scored rows x 164 columns, one file per mode |

The raw traces and the 136 MB of `.npz` stay on the VM and are not copied into the repo.

<a id="unverified-and-open"></a>
## Unverified and open

1. **A `rotation_excited` latch-up in `six_dof`, confined to the `zero` case.** Diagnosed
   after this sweep; the first write-up of it here was wrong in both its mechanism and its
   scope, and the corrected account is:

   `rotation_excited` is a bare deadband on the *measured* base rate
   (`omega.Norm() > base_angular_velocity_deadband_`, 0.025 rad/s) with no hysteresis and no
   requirement that a rotation was ever commanded - the source's own comment asks it not to
   turn the pose differentiator's noise floor into a continuous rotational command. At rest
   the floor is not the problem: `off` sits at |omega| max 0.0003 rad/s, 83x below the gate.
   But one transient kick over 0.025 rad/s - `legacy` shows the same 0.039 rad/s excursions
   at rest, so the kick is the arm's own settling - engages the tool and field terms, the
   arm's reaction torque turns the base, the fit reports that rotation 35 ms later, and the
   gate is then legitimately satisfied *by the law's own output*. It holds there: |omega|
   pinned at 0.0438 rad/s, `rotation_excited` true for 86.6% of samples, a 2.81 Hz 3 mrad
   limit cycle, in a case where nothing was commanded to rotate at all. Whether the first
   kick clears the gate decides it, which is why it appeared in two of three seeds and is
   not reproducible.

   It does **not** decay and it does **not** spread: measured as attitude excursion per
   case, `six_dof` reads 0.00306 rad in `zero` and then 0.00063 / 0.00067 / 0.00065 from
   `trans_x` on, which is `off`'s own level. The earlier claim that it contaminated the
   first two or three cases came from reading the angular-rate column, which carries the
   fit's own high-frequency noise; the attitude excursion shows only `zero` is affected.
   So `zero` in `six_dof` seeds 60241 and 7310411 is not a measurement of the quiet floor,
   and every other case in those blocks is sound.

   The harness now measures this before each case (`base_unrest`, `unrest_rate_mrad_s`,
   `case_clean`) with a 0.012 rad/s bar set an order of magnitude clear of both the quiet
   0.0003 and the latched 0.0438, retries the case, and marks it unclean if it persists.

   **In the fixed sweep the latch did not occur in `zero`** - that case reads
   `rotation_excited` 0.0% with tool and field torque exactly 0.0000 N*m on the same seed that
   showed 86.6% and 0.0295 N*m in sweep 1. The re-home leaves the base under a closed position
   loop until just before the case starts, which removes the settling kick that used to clear
   the gate in a case with no stimulus at all.

   **That is not the same as the latch being gone, and it is not.** The third sweep's smoke
   run, which is the first to record the base rate's *trend* and not only its level, caught
   `six_dof` holding 40-46 mrad/s at decay 0.99-1.06 before `mixed_low` and `mixed_high` -
   sustained through 8 s of being held stationary by a closed position loop, which a ringdown
   would not survive. So the latch is alive on the high-excitation cases, where a real
   stimulus supplies the kick that `zero` no longer gets, and the harness cannot hold it off:
   it re-engages as soon as the disturbance node takes the topic back. Only a re-home retry
   cleared it.

   The fix belongs in the law - `rotation_excited` must not be satisfiable by measured rate
   alone; it should require a commanded angular target (`angular_target_fresh`, false for
   100% of samples in both the latched and the clean runs) or carry hysteresis. That is a
   change to a tracked Stage 4 source file and to the system under test, so it is not made
   here. **It is now the highest-value change available**: it is the only one of the three
   confounds found in this stage that is in the system rather than the harness, and it is
   still contaminating cases.
2. **Gravity sag on the gantry z drive, 0.1038 mm/s.** Diagnosed and fixed in the harness;
   the first write-up here blamed the disturbance node's start/stop lifecycle, which was
   wrong. `z_joint` sinks at a constant **-0.1038 mm/s** measured identically in the `zero`,
   `roll`, `trans_x` and `pulse_rot` cases of one block - `zero` commands no disturbance at
   all and sags exactly as fast as the others - while x and y move 0.03 mm over the same
   167 s. The gantry is velocity-commanded on
   `/gantry_velocity_controller/command` with no position loop anywhere behind it, so the
   steady-state velocity error under gravity integrates into position and never returns.
   Over nineteen cases that walked the base to 23.173 mm (seed 60241 / `off`; per-run
   maxima 20.157-27.406 mm).

   It never broke the pairing - every mode runs the same sequence and meets each case at the
   same sag - but it broke comparability across the grid: case 19 ran 23 mm below case 1, at
   a different arm configuration and gravity load. `rehome()` now closes the missing position
   loop in the harness, between cases only, so each case starts within 0.1 mm of the run's
   nominal pose. The sag still runs *during* a case, about 0.9 mm over 9 s, because the
   disturbance node owns the command topic then and must not be fought for it.

   Measured after the fix: the per-case base offset at case start is **0.019-0.039 mm**
   against the 20.157-27.406 mm walk-off of sweep 1, and the residual while the loop holds is
   0.004-0.018 mm. The loop needed an integral term to get there - a P-only version droops by
   exactly `sag_rate / gain`.
3. **The amplitude regime - now partly tested, and the prediction held.** Every *steady*
   case sits ~13x below the excitation at which `legacy`'s tip-error benefit was validated,
   and those cases stay largely unresolved. `pulse_trans` is the exception: its peak base
   acceleration is 2.59 m/s^2, 3.4x the next highest case, and it is the one case where
   `six_dof` cuts tip error sharply and beats both other modes. So the amplitude explanation
   is no longer only an argument about what was not tested - the grid contains one point
   inside the regime and it behaves as predicted. Read the exercise as: *below ~0.8 m/s^2
   peak base acceleration neither law's effect on tip error is reliably resolvable and
   `six_dof` costs command effort nearly everywhere; at 2.6 m/s^2 peak `six_dof` cuts
   orientation error by half and position error by a quarter; and with no base motion at all
   it costs 24-29%.* A deliberate amplitude sweep from 6 mm past the 20 mm validated point is
   still the single most valuable experiment left, because one case is one case.
4. **The `quiesced` flag is always 0.** Its 5e-4 rad tolerance sits below the pose fit's own
   0.8-1.3 mrad jitter floor, so all nine runs time out at 15 s and the boolean is uniformly
   pessimistic. The *behaviour* is correct and uniform - effectively a fixed 15 s settle - and
   `quiesce_drift_rad` is the usable column; it correctly predicted which runs were still
   ringing. Left as-is rather than restarting the sweep.
5. **`/joint_states` velocity is unusable and the topic runs at 50 Hz, not 150 Hz.**
   `shoulder_pan` reports 7.38 rad/s RMS (peak 8.81) while its position moves 14.6 mrad
   peak-to-peak over the whole window; differencing the position gives 0.0504 rad/s, a factor
   of 150 out. All velocity metrics here come from differencing the published position;
   the reported field is recorded alongside as `reported_joint_speed_rms_rad_s` for whoever
   wants to chase it. The 50 Hz rate contradicts `joint_state_controller.yaml` and was not
   investigated.
6. **The lost case was recovered; the fault that lost it was not fixed.**
   `trans_z` / 7310411 / `six_dof` ran in the fixed sweep (xyz 4.535 mm, clean), so the Z-axis
   comparison is complete. The `stale or in the future` warning that killed it is a startup
   race in `gantry_disturbance` and still fires - it appears once in 11 of the 19 case logs of
   that run, including cases that completed normally - so it is benign except for the roughly
   1-in-170 chance of landing where it aborts the case. Not fixed, and not a `trans_z`
   property.
7. **Resolved: the variance sweep 2 traded for was the release, and ramping it out fixed it.**
   Sweep 2's SEM grew by a median factor of 2.66 over sweep 1. The cause was the re-home
   dropping the velocity command, which steps a velocity group to zero and rings the base, so
   each case started from a different residual. Sweep 3 ramps the command out over 1.5 s and
   waits for quiet under hold: SEM fell to **0.52x** sweep 2's (0.31x on aggregate position
   and orientation), elevated start states went from ~10 runs to 1 of 171, and verdicts went
   from 4 improved to 55. **This item is closed.** What remains open is the residual itself:
   the ramp reduces it but does not eliminate it, and `rehome_settled_mrad_s` still reads
   0.08-2.0 mrad/s rather than zero, so a sweep needing finer resolution than this one would
   want a position loop on all six axes rather than a timed ramp. The held rate clusters at
   the 4.0 mrad/s settle tolerance (median 3.65, p95 3.98), which means the tolerance, not the
   physics, is setting where the wait ends - tightening it is the first thing to try.
8. **`pulse_trans` moves the base 7.957 mm inside its own case.** The commanded net
   displacement of that waveform is exactly zero, so this is velocity-loop tracking error
   accumulating over the pulse, not the waveform. Re-homing between cases does not touch it.
   It makes `pulse_trans` the one case where the arm faces a materially different base pose at
   the end of the window than at the start, which is worth knowing before using it.
9. **One condition has a cross-mode start mismatch, down from seven.** In sweep 3 only
   `29185063/trans_xyz_phase` trips the bound - 3 runs of 171, against sweep 2's 21 runs in 7
   conditions. Those 3 are quarantined from the Stage 6 training set and remain in the paired
   CSVs, where `all_modes_clean` and `unrest_spread_mrad_s` record why; those are the columns
   to filter on, and `analyze_stage5.py` now writes them per condition. Two detector notes:
   the gate's error message used to attribute every trip to the `six_dof` latch, which is
   wrong - sweep 2's trips included `legacy` and `off`, modes that cannot latch - and the
   check now prefers `rehome_settled_mrad_s`, the rate measured while the position loop still
   holds the base, over the post-release reading. Both changes have now been exercised by a
   full sweep. The decay discriminator is deliberately not an attribution: a decay near 1 was
   measured in `off`, which has no feedforward, so the check reports sustained motion without
   naming a cause.
10. **Single PID profile, single pose.** Everything ran with
   `sim_pid_control/config/pid_params_6dof.yaml` from the spawn pose. Stage 4's open question
   about pose and gain sensitivity remains open.
11. **No hardware.** Simulation only.
