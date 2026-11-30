# Y-axis forward model — results

## The short version

A small network was trained to predict how the gantry base moves, and put in
place of the second-order model the controller already uses. **It did not beat
it.** Both things that went wrong turned out to be about *timing*, not about
the model.

| | best model | what the small network did |
|---|---|---|
| **Offline, history only** | the network | **wins clearly** — 7.24 mm against the constant-velocity baseline's 17.52 mm at 200 ms, better on 16 of 18 holdout runs |
| **Offline, future command known** | refitting the deployed model's *delay* | network indistinguishable from the shipped model (median ratio 0.942) |
| **Closed loop, tool held in world** | the shipped model | draws with it once the input's phase is fixed; before that it gave up nearly the whole benefit of the feedforward |

Two findings, neither of them a model:

* The deployed second-order velocity loop is about **2 ms out of alignment**,
  and refitting that delay alone halves its offline position error.
* The way the network's acceleration was derived made it arrive **12.5 ms
  early**, and that — not the network — is what cost the closed-loop
  comparison. Giving the *shipped* model the same lead makes it score the same
  as the network to within 0.007 mm; taking the lead off the network recovers
  it on 5 of 5 pairs at both frequencies tested. See **stage 3**.

There is also headroom nobody has claimed: feeding the compensation the base's
*measured* acceleration beats the shipped model by about 10 % of tool RMS at
5 Hz, resolved.

**Video:** [`video/forward_model_comparison.mp4`](video/forward_model_comparison.mp4)
— 18 s, two parts, both from one recording session so the clips share a world
target. Part 1 is the feedforward off against on (0.424 → 0.332 mm, −22 %);
part 2 is the shipped model against the network (0.332 → 0.409 mm, +23 %).

**Eight figures**, each answering one question. The rest were cut rather than
committed: `plots.py` and `closed_loop_analysis.py` regenerate every figure
from the CSVs here, so nothing is lost but the repository does not carry a
pile of near-duplicates.

| figure | question it answers |
|---|---|
| `figures/horizon.*` | how far ahead is each approach worth using, per task |
| `figures/frequency-response.*` | does the existing identification reproduce |
| `figures/loss.*` | did the networks converge, and where |
| `figures/overlay-035_single_test.*` | what a prediction actually looks like, on the holdout that breaks the history-only models |
| `closed_loop/figures/cl-timeseries-tone_5hz.*` | what the groups look like holding the tool |
| `closed_loop/figures/cl-conditions.*` | how that varies with the disturbance |
| `closed_loop/figures/cl-paired.*` | every pair against the shipped controller |
| `closed_loop_phase/figures/cl-phase.*` | **the one that explains the closed-loop result**: tool error against the measured phase of each group's input |

---

# Stage 1 — offline prediction

68 runs, one Gazebo bringup, arm held at the `init`
pose throughout. Every number here comes from the CSVs beside this file; every
figure is in `figures/` as PNG and as editable SVG.

Reproduce with:

```bash
run_collect.sh <out>            # in the VM, ~45 min
python3 train.py    <out> <fit>
python3 evaluate.py <out> <fit>
python3 plots.py    <out> <fit>
```

---

## The data is sound

68 of 68 runs completed. No run hit the travel guard, no recentring failed,
181 k aligned samples over 905 s. Ground truth held 200 Hz with a worst gap of
10 ms (two missed publishes in the whole session). `acceptance.csv` has the
per-run record; `figures/acceptance.*` shows command against measurement.

One gap, recorded rather than assumed: **`y_joint` effort reads identically
zero in every run.** `gazebo_ros_control` does not report effort for a
`VelocityJointInterface` joint. The measured axis force that the plan's
rigid-body route wants is therefore not obtainable from this bringup, and that
route cannot be closed here without adding a force sensor or a different
hardware interface.

## The existing identification reproduces in gain, not in phase

`figures/frequency-response.*`, `frequency-response.csv`.

The archived identification says the gantry velocity loop is second order at
20.61 Hz with damping 0.25. Driving single tones from 0.5 to 8 Hz and fitting
gain and phase from command to base velocity:

| | result |
|---|---|
| **gain** | reproduces. Worst disagreement with the deployed model 0.024 (2.4 %) at 8 Hz, and the archived points sit on the same curve. |
| **phase** | does not. Worst disagreement 10.9°, and it is not a constant offset: the implied lead over the model ranges from −0.2 to +4.0 ms across tones. |

The phase is also **not repeatable**. Two runs of the same tone at different
amplitudes should give the same phase; they disagree by up to 8.8°. This is not
sensor noise — the same quantity measured two independent ways, from p3d's
twist and from the position field with the phasor multiplied by jω, agrees to
1.7°. The spread is just under one 200 Hz command interval, which points at the
command loop's sub-sample phase relative to the simulator's own publishing
being arbitrary from run to run. `bench.py` in the neighbouring experiment has
a `phase_slot` mechanism for this same concern.

The archived measurement sits tightly on the deployed curve because it was the
identification; this collection, with a different bringup and a different
per-run timing phase, does not.

**Consequence:** a single fitted transport delay cannot reconcile a
command-driven model with this data, because the offset changes per run. This
is a floor on open-loop command prediction, and section 5 measures it.

## History window

`window-sweep.csv`. Each model picks its own window on validation.

| model | window | why |
|---|---|---|
| `linear_ar` | 0.50 s | degrades past 0.5 s — more lags than it can condition |
| `mlp_nar` | 1.00 s | flat 0.25–2 s, shallow minimum at 1 s |
| `linear_arx` | 2.00 s | improves monotonically with window |
| `mlp_narx` | 0.25 s | degrades with longer windows |

The history-only models want about a second. With the command known, the
network wants the *shortest* window offered: the command already says what will
happen, so extra history is only extra variance.

## Error tables

Pooled over all 18 test runs, position RMSE in mm. Full tables in
`errors-by-horizon-*.csv`, split by holdout in `errors-by-holdout-*.csv`, per
run in `per-run-errors.csv`. `figures/horizon.*` and `figures/holdouts.*`.

### History only

| model | 25 ms | 50 ms | 100 ms | 200 ms |
|---|---|---|---|---|
| `stationary` | 3.649 | 7.242 | 14.118 | 26.627 |
| `const_velocity` | 0.481 | 1.817 | 6.256 | 17.520 |
| `linear_ar` | **0.079** | **0.520** | 3.374 | 13.460 |
| `mlp_nar` | 0.383 | 0.834 | **2.169** | **7.244** |

### Known command

| model | 25 ms | 50 ms | 100 ms | 200 ms |
|---|---|---|---|---|
| `const_velocity` | 0.481 | 1.817 | 6.256 | 17.520 |
| `mlp_nar` | 0.383 | 0.834 | 2.169 | 7.244 |
| `linear_ar` | 0.079 | 0.520 | 3.374 | 13.460 |
| `second_order_deployed` | 0.101 | 0.185 | 0.277 | 0.326 |
| `second_order_deployed_anchored` | 0.077 | 0.175 | 0.271 | 0.321 |
| `mlp_narx` | 0.059 | 0.139 | 0.239 | 0.315 |
| `linear_arx` | 0.053 | 0.123 | 0.208 | 0.254 |
| `second_order_refit` | 0.051 | 0.090 | 0.134 | 0.169 |
| `second_order_deployed_aligned` | 0.051 | 0.090 | 0.134 | 0.166 |
| `second_order_refit_anchored` | **0.033** | **0.083** | **0.129** | **0.164** |

Knowing the future command is worth a factor of about 20 at 200 ms.

## How large a difference counts

`repeatability.csv`. Five test runs re-drive a training run's command exactly.
Pairing each with its twin gives the run-to-run floor directly, at 200 ms:

| model | parameter-free? | worst gap |
|---|---|---|
| `stationary` | yes | 0.012 mm |
| `const_velocity` | yes | 0.037 mm |
| `second_order_deployed_anchored` | yes | 0.200 mm |
| `second_order_deployed` | yes | **0.204 mm** |

The plant itself repeats beautifully — the two models that read only the
measurement move by 0.01–0.04 mm between two runs of the same command. The two
that read the *command* move by 0.20 mm. The difference between those two
groups is the command-timing jitter of section 2, now measured in millimetres.

**So 0.20 mm at 200 ms is the floor on a single run.** The whole spread of the
known-command table above, from the deployed model's 0.326 mm to the best
0.164 mm, is 0.162 mm — smaller than that floor. Pooled over 18 runs the
comparison is tighter than a single run, which is why the paired test below
still resolves a difference; but no single-run claim in that table is safe.

## Paired, run by run

`paired-summary-*.csv`. At 200 ms, out of 18 test runs:

Against `const_velocity` (history only):

| model | better | worse | median ratio |
|---|---|---|---|
| `mlp_nar` | 16 | 2 | 0.418 |
| `linear_ar` | 12 | 6 | 0.834 |

Against `second_order_deployed` (known command):

| model | better | worse | median ratio |
|---|---|---|---|
| `second_order_refit_anchored` | 15 | 3 | 0.476 |
| `second_order_refit` | 15 | 2 | 0.494 |
| `second_order_deployed_aligned` | 15 | 2 | 0.512 |
| `linear_arx` | 12 | 6 | 0.662 |
| `mlp_narx` | 10 | 8 | 0.942 |
| `second_order_deployed_anchored` | 16 | 2 | 0.990 |

The last row is the clearest illustration of why both columns are needed:
anchoring the deployed filter on the measurement is better on 16 of 18 runs,
which looks decisive, while the median improvement is 1 %, which is nothing.

## What this says

**The small network earns its complexity on exactly one of the two tasks.**

*History only:* it wins clearly. `mlp_nar` roughly halves `const_velocity`'s
error at 200 ms (7.24 against 17.52 mm) and beats `linear_ar` (13.46 mm), on
16 of 18 runs. Inferring the rhythm from past motion alone is a genuinely
nonlinear problem and the linear model cannot do it.

*Known command:* it does not. `mlp_narx` is indistinguishable from the deployed
second-order model — median ratio 0.942, better on 10 runs and worse on 8. A
plain `linear_arx` beats it, and simply **refitting the existing second-order
model's delay beats both**. The plant is close enough to linear over this band
that a network only adds variance.

**The cheapest real improvement is a 2 ms delay correction, not a model.**
Refitting the delay alone, leaving 20.61 Hz and 0.25 untouched, takes the
deployed model from 0.326 to 0.166 mm at 200 ms and halves the error on 15 of
18 runs (`second-order-fits.json`: −0.42 samples, −2.11 ms; open-loop velocity
RMSE 0.00294 → 0.00184 m/s). Refitting all four parameters gains almost nothing
more (18.71 Hz, damping 0.291, −3.34 ms; 0.00180 m/s). The dynamics in the
repository are right; the timing convention is what is off.

**Anchoring on the measurement barely helps when the command is known**
(0.321 vs 0.326 mm for the deployed parameters). It helps once the delay is
right (0.164 vs 0.166), but by less than the floor in section 5.

## Where the models fail

`worst-cases-*.csv`, `figures/overlay-*.*`.

* **2.5 Hz frequency holdout** (`035_single_test`) breaks every history-only
  model. `const_velocity` reaches 36.2 mm RMSE against a 19.4 mm motion scale —
  worse than predicting no motion at all, because 200 ms is half a period at
  2.5 Hz. `mlp_nar`'s 16.2 mm is still 84 % of the motion scale. The
  history-only task does not generalise to an unseen mid-band frequency.
* **The sweep** (`chirp`, a whole family held out) is the worst case for the
  command models, but only at 0.34–0.64 mm against a 26 mm motion scale.
* **The rhythm change** (`055_segmented_test`) is the worst case for the
  deployed second-order model (0.557 mm) and the one run where `linear_arx`
  does best (0.0895 mm).
* **A base at rest** (`063_still_test`): the learned models inject small
  spurious motion — `mlp_nar` 0.071 mm, `linear_ar` 0.100 mm, against
  `const_velocity`'s 0.0008 mm. In absolute terms this is nothing; it is only
  worth naming because it makes the *ratio* columns in the paired tables look
  alarming (up to 295×) when both numbers are negligible.

---

# Stage 2 — closed loop, tool held in world

The arm holds a world-frame point with the deployed Cartesian PID stack while
the gantry shakes its base. The arm's inertial feedforward reads one topic,
`/gantry/base_linear_acceleration`, and **that topic is the only thing that
differs between groups** — controller, gains, alignment threshold, world
target, start pose, waveform and its initial phase, rates and limits are all
identical. `closed_loop/trials.csv` has every trial;
`closed_loop/paired-summary.csv` has the comparisons.

Groups: `none` (nothing published, so the feedforward switches itself off —
context, not a rival), `deployed` (what ships), `aligned` (the same filter with
the delay refitted), `learned` (the network's prediction, turned into an
acceleration — see `inference.Predictor` for how, and why that is derived
rather than something the network was trained to emit).

## Three things had to be fixed before the comparison said anything

Each of these turned a null result into a readable one, and each is worth
knowing about before running this rig again.

**1. The trials had to be phase-paired.** A first session of 60 trials resolved
nothing: group means differed by 0.02–0.06 mm while one group repeated five
times spread 0.16–0.36 mm. Starting every trial at the same phase inside the
40 ms frame that the 1 ms physics step and the 200 Hz / 125 Hz / 250 Hz loops
share collapsed that spread to 0.007–0.13 mm. `bench.py` in the neighbouring
experiment already did this and records what it is worth; this rig did not.

**2. The pose had to be the one the Y weight is tuned for.** At `init`,
measurement said turning the feedforward *off* was 1.33 % better on the 1 Hz
tone and 1.14 % better on the sweep. That is not a surprise once read:
`sim_vel_controller.yaml` states that the deployed Y weight of −0.75 is the
picking pose's sign and "raises init's Y displacement RMS by 1.2 to 1.5 %".
**The measurement reproduces the documented penalty almost exactly**, which is
the strongest check this rig passed — but it also means a Y comparison at
`init` is run where the compensation is slightly harmful, and no better input
to it can help.

**3. The disturbance had to be hard enough to matter.** At `1st_reco_start`
with a 1 Hz tone the whole feedforward was still worth only ~5 %: the
compensated torque is proportional to base acceleration, and 1 Hz at 0.30 m/s
is only 1.88 m/s². Raising the tone to the 4 m/s² cap that stage 1 collected
under — 3 Hz and 5 Hz, both in the training set — brought the effect out.

## What the trials say

Picking pose, 5 repetitions per group per condition, phase-paired. Tool
position RMS in mm, mean over repetitions.

| group | 1 Hz | 3 Hz | 5 Hz | sweep 0.5–8 Hz |
|---|---|---|---|---|
| no feedforward | 0.610 | 0.673 | 0.470 | 0.678 |
| **deployed (ships today)** | **0.573** | 0.622 | **0.361** | **0.652** |
| deployed + refitted delay | 0.587 | **0.612** | 0.377 | 0.657 |
| small network | 0.653 | 0.686 | 0.464 | 0.718 |

Paired against `deployed`, at 5 Hz where the feedforward has the most to do:

| group | mean difference | pairs better | resolved |
|---|---|---|---|
| no feedforward | +0.1087 mm | 0/5 | **yes** |
| small network | +0.1031 mm | 0/5 | **yes** |
| deployed + refitted delay | +0.0157 mm | 2/5 | no |

So: the feedforward is worth **23 %** at 5 Hz, the shipped second-order model
is the best input to it, the delay refit is indistinguishable from it, and the
network gives up almost the entire benefit — it lands within 1.3 % of not
running the feedforward at all.

## One confound, measured rather than argued

Only the `learned` group reads the measurement inside its 200 Hz loop, so only
it can be hurt by how much wall time a simulated step gets. Re-running 5 Hz
with the physics throttled to a quarter of real time — the same throttle the
video uses — narrowed the gap from +0.103 to +0.075 mm but left it 3/3 against
the network. The confound is real and small; it does not change the answer.
(No samples were ever dropped: the learned group published its full 2701 per
trial.)

## Why this is the expected answer

It agrees with stage 1. The closed-loop interface is the *known-command* task,
and offline the network never beat the second-order model there either. The
plant is close enough to linear over this band that a network adds variance,
not accuracy. On top of that the network is being asked for a zero-shot pose
transfer: it was trained with the arm at `init`, and the gantry carries
different inertia at the picking pose. The honest reading is that this is both
a fair test of what was built and a test the model was not built for — the
pose holdout in the plan has not been trained for yet.

That reading was incomplete. Stage 3 asked what the network's input actually
looked like, and found a cause this section did not consider.

---

# Stage 3 — was it the model, or was it the phase?

Stage 2 says the network gives up nearly the whole benefit of the feedforward.
It cannot say *why*, and the two candidates need opposite work.

The interface wants the base's acceleration now. The network predicts velocity
at 25 ms, so the acceleration handed over was a forward difference against the
measurement now — the mean acceleration across the next 25 ms, which lands
12.5 ms *ahead* of the present instant. At 5 Hz that is 22.5°. So the input
could have been a bad estimate, or a good estimate arriving early, and a table
of tool RMS cannot tell those apart. One calls for a better model; the other
calls for three lines of arithmetic.

Three groups were added to separate them, and the session was re-run from
scratch with all six.

| group | its input |
|---|---|
| `truth` | Gazebo's own linear acceleration of the base. Not a predictor and not deployable — it is the **ceiling** |
| `deployed_lead` | the shipped filter, deliberately given the network's 12.5 ms lead and nothing else changed |
| `learned_centred` | the same network and weights, differenced *about* the present instant instead of ahead of it |

`deployed_lead` and `learned_centred` are the same question from both ends: one
adds the lead to an input known to work, the other removes it from an input
known to fail. Both answers have to agree for either to mean much.

60 trials — 2 tones × 6 groups × 5 phase-paired repetitions — at the picking
pose, 4 m/s² peak command acceleration. `base_imu.xacro` supplies the
measurement; it appends a read-only plugin and edits nothing in the deployed
description, and the whole session runs with it loaded whichever group is
driving.

## The inputs were measured, not assumed

Every trial fits the published input and the base's real acceleration at the
driving frequency and reports the ratio. This is what each group actually put
on the wire (mean over 5 repetitions, spread in brackets):

| group | 3 Hz amplitude | 3 Hz phase | 5 Hz amplitude | 5 Hz phase |
|---|---|---|---|---|
| `truth` | 0.998 (0.006) | −3.2° (2.2) | 0.996 (0.017) | −5.3° (3.8) |
| `deployed` | 1.005 (0.002) | **+7.4°** (0.4) | 1.012 (0.006) | **+12.1°** (0.5) |
| `deployed_lead` | 1.004 (0.003) | **+21.0°** (0.5) | 1.009 (0.003) | **+34.6°** (0.4) |
| `learned` | 1.059 (0.008) | **+23.7°** (1.1) | 1.051 (0.013) | **+35.3°** (0.6) |
| `learned_centred` | 0.983 (0.002) | +6.7° (0.9) | 0.911 (0.008) | +9.3° (1.4) |

Three things fall out before any tool error is looked at:

* The deliberate shift landed exactly where it was supposed to.
  `deployed_lead` minus `deployed` is **13.6°** at 3 Hz and **22.5°** at 5 Hz,
  against 13.5° and 22.5° predicted for 12.5 ms. The mechanism is doing what it
  says.
* **The network's input and the deliberately-spoiled one sit on the same
  phase** — 23.7° against 21.0°, 35.3° against 34.6° — having been produced by
  completely different arithmetic.
* The shipped model is not at zero either: it leads the real acceleration by
  7.4° and 12.1°. Only the measurement is near zero, and slightly late.

Centring costs amplitude, as it must: the wider 50 ms window attenuates more
than the 25 ms one. That accounts for most of 1.051 → 0.911, though not all —
the window alone predicts 0.971, so there is about 5 % more attenuation than it
explains, at both frequencies.

## What the tool did

Tool position RMS in mm, mean over 5 repetitions:

| group | 3 Hz | 5 Hz |
|---|---|---|
| `truth` (ceiling) | **0.568** | **0.316** |
| `learned_centred` | 0.571 | 0.376 |
| `deployed` (ships today) | 0.607 | 0.351 |
| no feedforward | 0.654 | 0.475 |
| `learned` | 0.671 | 0.457 |
| `deployed_lead` | 0.673 | 0.450 |

Note where the line for no feedforward falls. **At 3 Hz both led inputs are
worse than switching the feedforward off.** A 12.5 ms lead does not merely
waste the compensation; it inverts it.

## The three comparisons that decide it

Paired within a repetition, which is the only way these differences are
readable — the repetitions vary among themselves by more than the groups do.
*Resolved* means the mean paired difference exceeds its standard deviation.

| question | comparison | 3 Hz | 5 Hz |
|---|---|---|---|
| does the lead alone hurt? | `deployed_lead` − `deployed` | +0.0663 mm, 0/5, **resolved** | +0.0988 mm, 0/5, **resolved** |
| is the network any different from the lead? | `deployed_lead` − `learned` | +0.0020 mm, 3/5, no | −0.0067 mm, 2/5, no |
| does removing the lead fix the network? | `learned_centred` − `learned` | −0.0997 mm, **5/5**, **resolved** | −0.0803 mm, **5/5**, **resolved** |

Read together: adding the lead to the shipped model costs as much as the
network lost, lands the shipped model on top of the network to within 0.007 mm,
and taking the lead back off the network recovers it on every pair at both
frequencies.

**It was the phase, not the model.**

## But the model still only draws

Removing the lead does not make the network better than what ships — it makes
it indistinguishable:

| | 3 Hz | 5 Hz |
|---|---|---|
| `learned_centred` − `deployed` | −0.0354 mm, 2/5, no | +0.0252 mm, 1/5, no |

Better at one frequency, worse at the other, neither resolved. Stage 2's
conclusion that a network adds variance rather than accuracy on the
known-command task survives; what does not survive is attributing the closed-
loop loss to the model.

## The ceiling is above the shipped model

`truth` is not deployable, and that is the point of including it: it says how
much is on the table for *any* better input.

| | 3 Hz | 5 Hz |
|---|---|---|
| `truth` − `deployed` | −0.0388 mm, 4/5, no | −0.0350 mm, 5/5, **resolved** |
| `truth` − `learned_centred` | −0.0033 mm, 3/5, no | −0.0602 mm, 5/5, **resolved** |

So about **10 % of the tool RMS at 5 Hz** is still available to an input better
than the command model — and the centred network reaches it at 3 Hz but not at
5 Hz. This agrees with the neighbouring experiment, which measured the same
Gazebo link acceleration as the best of three feedforward inputs
([sensor_gain_followup](../../inertia_mapping_200hz/sensor_gain_followup/README.md)):
33.3 % tool RMS reduction where the command model managed 21.0 %.

That experiment also recorded that its best input was its *worst*-phased one,
at −14.2°, and noted that "the causal effect of changing phase alone still
needs a dedicated comparison". This is that comparison, and it resolves the
apparent contradiction: what it had was **lag**, and what hurts here is
**lead**. Nothing in these two frequencies says lag is harmful.

![tool error against the measured phase of each input](closed_loop_phase/figures/cl-phase.png)

## Caveats, and what this does not say

* **`truth` is ground truth, not a sensor.** It is Gazebo differentiating the
  link's world velocity with the noise off — no specific force, no bias, no
  dropped samples, no mounting compliance. A real accelerometer would be worse
  than this, by an amount this experiment does not measure.
* **The ceiling is not a proposal.** It bounds what a better input is worth; it
  is not a controller.
* **The centred difference is a diagnostic, not a fix.** It buys phase with
  amplitude, losing about 9 % at 5 Hz. A head trained on acceleration directly
  should get both, and is now worth doing for a measured reason rather than on
  principle.
* **Still a zero-shot pose transfer.** The network was trained at `init` and
  tested at `1st_reco_start`. That confound is unchanged by anything here; it
  just is no longer the only explanation on the table.
* **Two frequencies, one axis, five repetitions.** The phase effect is measured
  at 3 and 5 Hz and scales as a fixed time delay should. It is not measured
  across the band, under multi-tone excitation, or on any other axis.
* **Do not read stage 2's table against stage 3's.** They are separate
  sessions: a different world target, a different settled arm, and a
  description carrying one extra plugin. Stage 2 has `deployed` at 0.361 mm
  and `none` at 0.470 at 5 Hz where stage 3 has 0.351 and 0.475. Nothing is
  wrong with either; only comparisons made *inside* one session, between
  groups that ran back to back in the same repetition, are paired. That is
  the same reason the comparison video is recorded in one bringup.
* The lead was always in `inference.Predictor`, documented as "for a 125 Hz
  control loop that lead is wanted rather than not". That was a guess written
  into a comment, and it was wrong. It survived stage 2 because stage 2
  measured outcomes and not inputs.

Reproduce with:

```bash
# in the VM, ~25 min
UR5E_FM_BASE_IMU=1 run_closed_loop.sh <out> --repeats 5 \
    --conditions tone_5hz,tone_3hz \
    --groups none,deployed,deployed_lead,learned,learned_centred,truth
python3 closed_loop_analysis.py <out>
python3 closed_loop_analysis.py <out> --baseline learned --out <out>/analysis-vs-learned
```

Tables in [`closed_loop_phase/`](closed_loop_phase/); the console report is
[`closed_loop_phase/analysis.log`](closed_loop_phase/analysis.log).

---

## Not done

* **Training at more than one arm pose.** This is now the first thing to fix:
  the closed-loop test runs at the picking pose and the model was only ever
  shown `init`, so part of its loss is a pose transfer it was never trained
  for. Collecting the same catalogue at `1st_reco_start` would separate "the
  network is the wrong tool here" from "the network has not seen this".
* **An acceleration output.** Now the first thing to fix, with a measured
  reason rather than a principled one. The interface wants acceleration; the
  network predicts velocity, and every way of differencing that prediction
  trades phase against amplitude — forward costs 12.5 ms of lead and stage 3
  shows what that is worth, centred costs 9 % of amplitude at 5 Hz. A head
  trained on acceleration directly avoids the trade, and needs a stated filter
  for the labels, since differentiating the measured velocity raises its noise
  by 1/dt. Accept it on amplitude, phase *and* tool error, not on tool error
  alone — that is what let the lead through the first time.
* **A feedforward input from a measurement rather than a prediction.** Stage 3
  measured about 10 % of tool RMS at 5 Hz sitting above the shipped model,
  reachable with the base's own acceleration. The ceiling used there is Gazebo
  ground truth; what a simulated accelerometer with specific force, bias and
  dropped samples would keep of it is untested.
* X, Z, yaw, multi-axis excitation.
* One-step model and its autoregressive rollout; only direct multi-horizon
  outputs are fitted here.
* Online observation adaptation and few-sample parameter adaptation.
* The rigid-body route, blocked by the missing axis force above.

## What this predicted about the closed loop

Written before stage 2 was built, and worth leaving in because it held: "the
deployed controller already has the known-command path, and on that task the
best thing found here is a 2 ms delay correction to the model it already uses.
A closed-loop A/B against the current default should therefore be expected to
show a small effect at best." It showed none — and the network, which offline
was merely not better, was measurably worse.

What the prediction did not anticipate is that the worse result would be about
the glue and not the model, nor that the largest effect in the whole closed-
loop experiment would turn out to be 12.5 ms of phase. Stage 3 found both by
measuring the input instead of only the outcome, which is the lesson worth
carrying forward.

## Raw data

Not committed, because they are large and regenerable. In the VM:

| what | where | regenerate with |
|---|---|---|
| 68 offline runs, ~38 MB | `~/ur5e_sim_ws/experiment_results/fm_full` | `run_collect.sh` |
| 80 closed-loop trials | `~/ur5e_sim_ws/experiment_results/cl_main` | `run_closed_loop.sh <out> --repeats 5 --pose 1st_reco_start --conditions tone_5hz,tone_3hz,periodic_1hz,sweep_0.5_8hz` |
| video frames, 1392 per camera | `~/ur5e_sim_ws/experiment_results/fm_vs2` | `video_session.sh <out> tone_5hz 1st_reco_start 0 none deployed learned` |
| 60 phase-group trials (stage 3) | `~/ur5e_sim_ws/experiment_results/cl_phase2` | the stage 3 command above |

Everything in this directory derives from those. The earlier closed-loop
sessions that the three fixes above were diagnosed from are kept too:
`cl_full` (unpaired), `cl_phase` (paired, `init` pose), `cl_pick` (paired,
picking pose, low acceleration) and `cl_slow` (the throttled control).

---


