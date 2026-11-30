# Y-axis forward model — results

## The short version

A small network was trained to predict how the gantry base moves, and put in
place of the second-order model the controller already uses. **It did not help,
offline or in closed loop.**

| | best model | what the small network did |
|---|---|---|
| **Offline, history only** | the network | **wins clearly** — 7.24 mm against the constant-velocity baseline's 17.52 mm at 200 ms, better on 16 of 18 holdout runs |
| **Offline, future command known** | refitting the deployed model's *delay* | network indistinguishable from the shipped model (median ratio 0.942) |
| **Closed loop, tool held in world** | the shipped model | network gives up nearly the whole benefit of the feedforward, 5/5 pairs, resolved |

The one real improvement found is not a model at all: the deployed
second-order velocity loop is about 2 ms out of alignment, and refitting that
delay alone halves its offline position error. In closed loop even that is
within the noise.

**Video:** [`video/forward_model_comparison.mp4`](video/forward_model_comparison.mp4)
— 18 s, two parts, both from one recording session so the clips share a world
target. Part 1 is the feedforward off against on (0.424 → 0.332 mm, −22 %);
part 2 is the shipped model against the network (0.332 → 0.409 mm, +23 %).

**Seven figures**, each answering one question. The rest were cut rather than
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

---

## Not done

* **Training at more than one arm pose.** This is now the first thing to fix:
  the closed-loop test runs at the picking pose and the model was only ever
  shown `init`, so part of its loss is a pose transfer it was never trained
  for. Collecting the same catalogue at `1st_reco_start` would separate "the
  network is the wrong tool here" from "the network has not seen this".
* **An acceleration output.** The interface wants acceleration; the network
  predicts velocity, and the acceleration handed over is a difference quotient
  over 25 ms. A head trained on acceleration directly, with a stated filter
  for the labels, is the obvious next refinement.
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
was merely not better, was measurably worse once the arm pose changed too.

## Raw data

Not committed, because they are large and regenerable. In the VM:

| what | where | regenerate with |
|---|---|---|
| 68 offline runs, ~38 MB | `~/ur5e_sim_ws/experiment_results/fm_full` | `run_collect.sh` |
| 80 closed-loop trials | `~/ur5e_sim_ws/experiment_results/cl_main` | `run_closed_loop.sh <out> --repeats 5 --pose 1st_reco_start --conditions tone_5hz,tone_3hz,periodic_1hz,sweep_0.5_8hz` |
| video frames, 1392 per camera | `~/ur5e_sim_ws/experiment_results/fm_vs2` | `video_session.sh <out> tone_5hz 1st_reco_start 0 none deployed learned` |

Everything in this directory derives from those. The earlier closed-loop
sessions that the three fixes above were diagnosed from are kept too:
`cl_full` (unpaired), `cl_phase` (paired, `init` pose), `cl_pick` (paired,
picking pose, low acceleration) and `cl_slow` (the throttled control).

---


