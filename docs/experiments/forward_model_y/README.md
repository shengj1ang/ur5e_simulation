# Y-axis forward model

> The controller code and parameters described here were last in `sim_control/` at
> commit `ac56323`; check it out to re-run this.

Stage 1 of [docs/FORWARD_MODEL.zh-CN.md](../../FORWARD_MODEL.zh-CN.md): can a
small model say where the gantry base will be a fraction of a second from now,
and does it beat the explicit models already in the repository?

Only the **Y axis** is here. Offline prediction is stage 1; the closed-loop
end-effector comparison is stage 2, and stage 3 takes apart why it came out
the way it did. X, Z, yaw, multi-axis excitation and online adaptation are
later stages. Training at more than one arm pose is no longer one of them:
the catalogue, the collector and the feature sets for it are in place and are
described under [the arm pose](#the-arm-pose) below. **No multi-pose data has
been collected yet**, so every number in this file is still from the
single-pose collection.

Nothing in this directory changes any control code or configuration: the
bringups read the deployed configuration files unchanged, and the only things
driven are the gantry velocity controller and the acceleration topic the
inertial feedforward reads. `base_imu.xacro` is the one file that touches the
robot description, and it does so by including the deployed one and appending
a read-only plugin.

## The two questions, kept apart

| Task | What the model is given at sample *k* | Models entered |
|---|---|---|
| **history only** | the base's own position and velocity up to *k*, nothing else | `const_velocity`, `linear_ar`, `mlp_nar`, `transformer_nar` |
| **known command** | the same, plus the velocity commands already scheduled ahead | `linear_arx`, the `second_order_*` family, `mlp_narx`, `transformer_narx` |

They are trained and scored separately and never pooled. Being told the future
command is a different, easier question, and a table that mixes the two says
nothing about either.

Whether the model is told the **arm's configuration** is a third axis and not a
third task: the question and the command visibility are unchanged, and the
variants carry the same name with a suffix. See [the arm pose](#the-arm-pose).

Both are asked for the same thing: the **position increment** and the
**velocity** of `base_link` at 20, 40, 100 and 200 ms ahead.

## Running it

Three steps, in order. The first runs in the simulation VM; the other two are
offline and run anywhere with numpy, scipy and matplotlib.

```bash
# in the VM: one Gazebo bringup, the whole catalogue, about 45 minutes
docs/experiments/forward_model_y/run_collect.sh ~/results/fm

# offline: fit everything, then score it, then draw it
python3 train.py    ~/results/fm  ~/results/fm_models
python3 evaluate.py ~/results/fm  ~/results/fm_models
python3 plots.py    ~/results/fm  ~/results/fm_models
```

The multi-pose collection is the same three steps with one flag. It is about
two hours in one bringup, and `train.py` picks the pose-aware variants up on
its own from what the collection contains:

```bash
docs/experiments/forward_model_y/run_collect.sh ~/results/fmpose --pose-study
python3 train.py    ~/results/fmpose ~/results/fmpose_models
python3 evaluate.py ~/results/fmpose ~/results/fmpose_models
```

`collect.py --dry-run` prints the catalogue without starting anything, and
`--only NAME` or `--split train` drives part of it. `train.py --quick` cuts the
epochs down for a smoke test.

The [training-data follow-up](results/acceleration_augmentation/README.md)
adds two batches of Y-axis multisine and pulse runs and compares the same
residual models on the original holdout data. The
[seed and network-width study](results/seed_study/README.md) compares a wider
MLP across three training seeds and fresh offline and closed-loop conditions.

## What was recorded

One Gazebo bringup, the arm held at one SRDF pose by `arm_joint_controller`
throughout — `init` unless `--pose-study` walks several — so the load on the
gantry is the same in every run of a pose. No Cartesian controller runs: it
would be a second actuator working on the same structure and its reaction would
end up in the labels.

68 runs at the main pose, one per catalogue entry, each driven from rest and
returned to rest; 143 runs over five poses with `--pose-study`. Per run, three
raw streams, unfiltered and unresampled:

| File | Source | Columns |
|---|---|---|
| `command.csv` | the collector itself | `t` sim time the command was **published**, `vy_command` the value published |
| `base.csv` | `/base_pose_ground_truth` (p3d, 200 Hz) | `t`, `x y z`, `qx qy qz qw`, `vx vy vz`, `wx wy wz`, pose and twist of `base_link` in `world` |
| `joints.csv` | `/joint_states` (50 Hz) | `t`, `y_position`, `y_velocity`, `y_effort`, then `q0`–`q5` and `qd0`–`qd5`, the six arm joints |

`arm_poses.csv` is written once per session, one row per pose: the
configuration the arm was *measured* holding, and the quantities the deployed
feedforward derives from it. See [the arm pose](#the-arm-pose).

`runs.csv` is the manifest: family, split, holdout, the arm pose, waveform
parameters, the
sim times the commanded waveform started and ended, sample counts and rates,
the measured peak velocity and travel, whether the travel guard fired, and
where the between-run recentring left the axis. `session.json` holds what is
true of the session as a whole, including the measured command-to-motion
latency.

Two things to know about the raw data:

* **`y_effort` is identically zero.** `gazebo_ros_control` does not report
  effort for a `VelocityJointInterface` joint, so the measured axis force that
  the rigid-body route in the plan wants is *not* available from this bringup.
  It is recorded anyway, so that the zero is on the record rather than assumed.
* **The command has no timestamp of its own.** The command message carries no
  header, so `command.csv` records the sim time at which the collector
  published each value. The controller picks it up on its next update and
  Gazebo then integrates it; the offset is measured once per session
  (`command_to_motion_s`) and is left in the data rather than removed by
  shifting, because it is part of what a command-driven model has to account
  for.

## The excitation catalogue

`profiles.py` is the catalogue and the authority on it; `python3 profiles.py`
prints every run with its peak velocity, peak command acceleration and net
travel, and checks its own holdouts.

Eight families: `still`, `step_hold` (smooth start, cruise, smooth stop),
`single` (one tone), `reversal` (clipped sine, so each crossing has a defined
slew), `multisine` (random phase), `chirp` (log sweep), `segmented` (frequency
changes mid-run) and `pulse`. Tones run 0.5 to 8 Hz. No command exceeds
0.30 m/s, and the implied command acceleration is capped at 4 m/s² for the
tone families — inside the band the existing second-order fit was identified
over — and at 8 m/s² for pulses, which are deliberately the one out-of-band
family.

Splits are over **whole runs**, never over windows. At the main pose: 43 train,
7 validation, 18 test. The test runs are six distinct kinds of holdout, and a
seventh - the arm pose - exists only in the multi-pose collection:

| Holdout | What it withholds | What it answers |
|---|---|---|
| `repeat` | nothing — the condition *is* in training | how much the score moves between two runs of the same thing |
| `new_seed` | the random phase | same distribution, unseen realisation |
| `frequency` | 2.5 Hz | a frequency between trained ones |
| `amplitude` | 0.25 m/s peak | an amplitude between trained ones |
| `waveform` | the whole `chirp` family | a kind of motion never trained on |
| `rhythm` | mid-run frequency changes | catching up after the rhythm changes |
| `pose` | a whole arm pose, with `--pose-study` only | a configuration between trained ones |

`repeat` is the one to read first. It is not a generalisation test: it drives a
training condition a second time, so its error is the run-to-run floor. A model
that beats another by less than that spread has not been shown to be better.

## How the data becomes model input

`dataset.py` owns every decision that could be got wrong about lining the
streams up, so a mistake there can be fixed without re-running Gazebo.

* Each run is resampled onto a uniform **50 Hz** grid with `t = 0` at the first
  commanded sample. 50 Hz is the rate the arm's own state comes back at, so it
  is the rate a model could actually be fed on the real rig; the ground truth is
  still *recorded* at 200 Hz and interpolated down, because recording finer
  costs nothing and is what lets the acceptance stage check sub-grid timing.
  The horizons are whole numbers of grid steps - 20 ms is one step - which is
  why they are 20 and 40 ms rather than the 25 and 50 ms of the single-pose
  work: asking for 25 ms at 50 Hz would have quietly returned 20 ms under the
  wrong name. The command is held, not interpolated — a zero-order hold
  is what actually reached the axis. The measurements are interpolated linearly.
* Features are **relative**: past positions as differences from the present
  position, and past velocities. The lags are 25 points spread evenly over the
  history window, so comparing a 0.25 s window with a 2 s one compares the span
  of history and not the number of parameters.

  With one exception, introduced by the 50 Hz grid: a 0.25 s window is only 12
  grid steps long, and 12 steps cannot hold 25 distinct integer lags, so that
  window gets **12** taps rather than 25. At 200 Hz it was 50 steps and all 25
  were distinct. Nothing can be done about this - the samples do not exist - but
  it means the shortest window is compared with fewer parameters than the others,
  which if anything favours the longer windows. Read a 0.25 s win as real and a
  0.25 s loss as partly a parameter-count effect.
* With commands visible, the past commands at the same lags and the future
  commands at 8 points up to 200 ms ahead are added.
* **Nothing identifying the trajectory is fed in.** Not the frequency, not the
  amplitude, not the waveform family, not the run id. Those are in the manifest
  for scoring and traceability only.
* Targets are position *increments* and velocity, so a model cannot score well
  by learning where the axis tends to sit.
* Every model is scored on the same sample indices: those with a full 2 s of
  history behind them and 200 ms ahead. A short-window model could be scored
  closer to the edges of a run, but then the windows would be compared on
  different samples. The 2.5 s zero-command pre-roll exists so that this common
  region still begins at the first commanded sample, and the start of motion is
  inside it.
* Normalisation statistics come from the training runs only.

## The arm pose

The arm is a load on the gantry, and where it is changes what the same command
does to the base. In the single-pose collection it is a constant: the arm is
held at `init` from the first run to the last, so nothing any model is given
mentions it, and nothing any model learns can transfer to another pose. The
deployed feedforward is in a different position — `M(q)`, `G(q)`, `J(q)` and
the lever arm are all evaluated at the measured configuration every cycle, so
it carries the pose for free and a learned residual does not.

`--pose-study` is what closes that gap. Five of `sim.srdf`'s manipulator group
states, ordered by how far the arm reaches horizontally:

| Pose | Role | Reach | Shoulder pan | What it is |
|---|---|---|---|---|
| `back` | train | 0.31 m | 0 | most folded |
| `init` | train | 0.51 m | 0 | the pose the single-pose dataset used |
| `2nd_reco_start` | train | 0.73 m | 1.57 | side facing |
| `home1` | train | 0.85 m | 0 | horizontal full reach |
| `1st_reco_start` | **test** | 0.73 m | 0 | forward at the same reach |

Reach is from the UR5e DH parameters: an ordering of the poses, not a
calibration. The main pose drives the whole 68-run catalogue, so its runs stay
comparable with the single-pose results run for run; the other training poses
drive a 20-run subset of it, keeping each condition's own train or val role so
that validation covers poses too; the held-out pose drives the 15 of those that
*train* elsewhere. 143 runs in all.

**Which pose is held out is the whole design.** `1st_reco_start` has the same
reach as `2nd_reco_start` and the same shoulder pan as `init` and `home1`, so
each of its coordinates is inside the training set and only the combination is
new — the pose equivalent of the 2.5 Hz frequency holdout. Holding out the one
side-facing pose instead would ask for a direction that never appeared at all,
which is the `waveform` kind of question and would not separate "cannot
interpolate between poses" from "never saw a side-facing arm".

Nothing held out at the main pose may be driven at another one. Driving a chirp
elsewhere would put the `waveform` family into training and quietly destroy
that holdout; `python3 profiles.py` fails if that ever stops holding.

`dataset.ARM_INPUTS` is what a model may be told about it:

| Input | Columns | What it is |
|---|---|---|
| `none` | — | the arm is not mentioned. Every single-pose result |
| `joints` | 6 | the pose's measured joint angles, constant per pose |
| `physical` | 4 | `com_x`, `com_y`, `com_z`, `tau_per_a_y` — see below |
| `joints_live` | 6 | the joint angles *as measured at sample k* |

`arm_state.py` computes the physical set with PyKDL on the same `base_link` to
`ee_link` chain the Cartesian controllers are configured with, and lumps the
0.767 kg beyond the tip into the tip segment the way `distal_inertia.h` does —
without it the model is wrong by about a kilogram at the longest lever arm. It
builds the chain from the URDF itself rather than through `kdl_parser_py`,
which the simulation VM does not have; the twenty lines that do it follow
`kdl_parser.cpp`'s conversion rather than re-deriving it.

`tau_per_a_y` is the norm of `M(q) J#(q) (-e_y) + G_y(q)`, the joint torque a
unit of base acceleration along y costs: not a proxy for the feedforward's
arithmetic but literally it, from `computeInertialTorque`. Two things have to
hold for that to be true rather than nearly true, and both were found by
checking rather than assumed:

* The controller adds a third term, `M J# (-Jdot qdot)`. The arm is held still
  for every run, so `qdot` is zero and so is that term. For a static pose this
  is the whole of the shipped arithmetic, not a simplification of it.
* `J#` has to be the controller's damped inverse, `ik_sigma_min` 0.05 and
  `ik_lambda` 0.2 from `controllers.yaml`, not KDL's default damping. It
  matters most exactly where it would be easiest to miss: at `home1`, the
  near-singular full reach, the default gives 6.70 and the controller's damping
  gives 1.24.

That is the point of offering it. If a network given exactly what the explicit
model is given still does better, the difference is not that the network knows
something the model could not be told.

Measured at the SRDF targets, the five poses come out at:

| Pose | Reach | Centre of mass in `base_link` | `tau_per_a_y` |
|---|---|---|---|
| `back` | 0.315 m | (+0.039, +0.092, +0.304) | 0.813 |
| `init` | 0.510 m | (+0.108, +0.094, +0.387) | 0.155 |
| `2nd_reco_start` | 0.734 m | (−0.091, +0.242, +0.354) | 0.617 |
| `home1` | 0.850 m | (+0.336, +0.100, +0.149) | 1.240 |
| `1st_reco_start` | 0.734 m | (+0.242, +0.092, +0.354) | **1.086** |

`tau_per_a_y` is not monotone in reach, and it should not be expected to be: a
force along y exerts no torque about a joint axis parallel to it, so how the
shoulder pan is turned matters as much as how far the arm reaches. What the
table does show is that the held-out pose is interpolative in the coordinates
the models are actually given, not only in reach: its `tau_per_a_y` sits
between `2nd_reco_start` and `home1`, and each component of its centre of mass
lies inside the training poses' range.

`joints` and `joints_live` differ by under a milliradian, and the difference is
not nothing: the servos deflect under the base's acceleration, so the measured
angles are a faint accelerometer. A model handed them can read the *disturbance*
instead of the *configuration*, which would flatter it for a reason that has
nothing to do with knowing the pose. `joints` is the clean question and is what
`train.py` compares; `joints_live` is there because on a real arm that
deflection is information rather than a confound.

`train.py` fits one network per arm input per task, same architecture, same
seeds, same runs, each choosing its own history window on validation — being
told the pose can change how much history is worth keeping. With a single-pose
collection it finds one pose, says so, and fits only the pose-blind variant,
so an old collection reproduces exactly as before. `evaluate.py` adds
`errors-by-pose-*.csv` and a table per pose; the explicit `second_order_*`
models were identified at `init` alone, so their rows are where that shows up.

## The models

`models.py`. The network is written out longhand in numpy — a few thousand
parameters does not need a framework, and it keeps the whole experiment
runnable with what is already installed in the simulation VM.

* `stationary`, `const_velocity` — the floors.
* `linear_ar` / `linear_arx` — ridge least squares on the same window.
* `second_order_deployed` — the velocity loop already in the repository,
  20.61 Hz at damping 0.25, integrated with the same trapezoidal scheme
  `sim_bringup/scripts/gantry_disturbance.py` uses, so "the existing maths
  model" means the arithmetic that actually ships.

  The filter is **sub-stepped**: it advances at 200 Hz internally and is sampled
  onto the 50 Hz grid, rather than taking one 20 ms step per grid sample. This
  is not a refinement, it is what keeps the baseline honest. At a 20 ms step
  `omega_n * step` is 2.59 for this loop and the grid's Nyquist, 25 Hz, sits
  barely above the 20.61 Hz resonance itself; the trapezoidal scheme warps the
  resonance badly there, and the shipped controller never takes steps that
  large. Integrating it on the grid would have produced a caricature of the
  deployed model and then compared the learned models against *that*.

  Within each grid step the command is **held**, not interpolated: the axis
  receives a staircase, and ramping between grid samples moves the command half
  a step early, which is 10 ms at 50 Hz. Over the 143-run 50 Hz collection the
  deployed model's open-loop velocity RMSE was 0.00782 m/s interpolated and
  0.00675 m/s held. The deployed code's own per-tick averaging is a hold too,
  since its ticks are far shorter than a command interval.
* `second_order_deployed_aligned` — the same, with **only** a time delay
  refitted. See below.
* `second_order_refit` — gain, frequency, damping and delay all refitted on the
  training runs, against open-loop velocity error over whole runs.
* `..._anchored` variants — the same filters, but with their state reset at
  every sample from the measured velocity and its causal slope. The open-loop
  versions are what the controller has; the anchored versions are the fair
  comparison against learned models, which also see the measurements.
* `mlp_nar` / `mlp_narx` — two hidden layers of 64 tanh units, Adam, early
  stopping on validation, several seeds with the best kept.
* `transformer_nar` / `transformer_narx` — a two-layer, four-head Transformer
  encoder of width 32 over the same window, one token per history lag and one
  per future command tap, read out through a learned summary token. It is there
  to test one thing: whether *content-dependent* weighting over time helps,
  since the MLP can already learn any fixed weighting. Everything else - lags,
  targets, loss, splits, window sweep, seeds, scoring - is the MLP's. Fitted
  pose-blind only, and only where PyTorch can be imported; `training.json`
  records which. See `transformer.py`.
* `..._q` / `..._phys` suffixes — the same model told the arm's configuration,
  as joint angles or as the feedforward's own quantities. The bare name is the
  pose-blind variant, so a single-pose table and the first column of a
  multi-pose one are the same model under the same label.

The training loss is mean squared error on **standardised** targets. That is
the only sensible way to add a position increment in metres to a velocity in
metres per second: each target contributes in units of its own training
standard deviation, so no horizon and neither quantity is weighted above
another by accident. The error tables undo the standardisation and report
millimetres and metres per second.

## Results

The direct acceleration and history-only retraining results, plots and
reproduction commands are in [the follow-up report](results/acceleration_v2/README.md).
The explicit rigid-body route - the plan's stage 4, where the gantry's mass,
force limit and friction come from the URDF and only a resonance, a damping and
an alignment are identified - is in [the dynamics report](results/dynamics_y/README.md).
It reaches the learned residual's offline accuracy with three fitted numbers,
and once its output timing is calibrated the same way, a larger closed-loop
improvement: 12.5 % of tool RMS at 5 Hz, on five pairs out of five.

[`results/RESULTS.md`](results/RESULTS.md), with the tables as CSV and the
figures as PNG and SVG beside it. The short version:

* The small network wins on the **history-only** task (7.24 mm against
  `const_velocity`'s 17.52 mm at 200 ms, better on 16 of 18 test runs) and
  **not** on the known-command task, where it is indistinguishable from the
  second-order model already deployed.
* The cheapest real improvement is not a model at all: refitting **only** the
  deployed second-order model's delay, by 2 ms, halves its position error.
* Command-to-measurement timing jitter sets a 0.20 mm floor at 200 ms on any
  single run. Several differences in the tables are smaller than that.
* **Closed loop, tool held in world**: as first run, the network gave up
  nearly the whole benefit of the feedforward. That turned out to be **the
  phase of its input, not the model**: the acceleration handed over was
  differenced forward, so it arrived 12.5 ms early. Give the *shipped* model
  the same lead and it scores the same as the network to within 0.007 mm; take
  the lead off the network and it recovers on 5 of 5 pairs at both frequencies.
  Once corrected the network draws with the shipped model rather than beating
  it. Feeding the compensation the base's measured acceleration beats both, by
  about 10 % of tool RMS at 5 Hz.
* [`results/video/forward_model_comparison.mp4`](results/video/forward_model_comparison.mp4),
  18 s: feedforward off against on, then the shipped model against the network.

## One thing found on the way in

The archived identification
([`base-response-verification.csv`](../inertia_mapping_200hz/base-response-verification.csv))
says the base overshoots its commanded velocity by about 13 % and lags it by
about 14 degrees at 8 Hz, and a second-order loop at 20.61 Hz with damping 0.25
accounts for that.

Measured again here, the **gain** reproduces closely — within 2.4 % at 8 Hz,
with the archived points on the same curve. The **phase** does not. This data
shows consistently less lag than both the archive and the deployed model, and
the shortfall is *not* one fixed offset: expressed as a time it ranges from
−0.2 to +4.0 ms across tones, and two runs of the same tone disagree by up to
8.8 degrees. Measuring the same quantity from the twist and from the position
field agrees to 1.7 degrees, so it is the timing and not the sensor. The spread
is just under one 200 Hz command interval. That figure was measured when the
command was published at 200 Hz; at 50 Hz one interval is 20 ms, so the same
spread is a fraction of an interval rather than most of one.

That is why `second_order_deployed_aligned` exists, refitting the delay and
nothing else. Separating it from the dynamics says how much of the
disagreement is *when the command is considered to have landed* and how much is
*a different plant*. The answer turns out to be almost entirely the former —
which is also the single largest improvement found at this stage. Letting a
full refit absorb it silently would have reported a different plant where there
is only a different timing convention.

Because the offset moves between runs, no fitted delay can remove it, and what
is left is a floor: 0.20 mm of position error at a 200 ms horizon on any one
run. `frequency-response.csv` and the figure beside it put this measurement,
the archive and the deployed model on the same axes; `repeatability.csv` turns
the jitter into millimetres.

## Which numbers still hold

The inertial feedforward's gain was corrected in commit `0f7b36e`: it had been
running at fitted weights (-0.75 on Y), and ran at unity from then on.

* **Measured at the old gain, so not usable for how much the inertial
  feedforward is worth, or for ranking it:** every table in
  `results/feedforward_combinations/README.md`; the closed-loop gains in
  `results/RESULTS.md`, `results/acceleration_v2` and `results/seed_study`; and
  stages 4 and 5 and `rotation_gate.md` in `../multisine_xyz`. They remain good
  for mechanism and timing.
* **The 12.5 % and "about 10 %" of tool RMS at 5 Hz under [Results](#results)**
  were also measured at the old gain, on the rigid mount. Do not use them as a
  ceiling for the feedforward.
* **Valid but small:** the unity-gain result, 14.43 -> 13.15 mm on four valid
  pairs, sd 0.39 (`../multisine_xyz/inertia-gain-unity-pairs.csv`).

## Files

| | |
|---|---|
| `profiles.py` | the excitation catalogue, the splits, the arm poses and the holdout checks |
| `arm_state.py` | the arm pose as the deployed feedforward expresses it |
| `collect.launch`, `collect.py`, `run_collect.sh` | the bringup and the collector |
| `dataset.py` | alignment, features, targets, splits, normalisation |
| `models.py` | every competing model except the Transformer |
| `transformer.py` | the Transformer, the only file that needs PyTorch |
| `scoring.py` | the single scoring path, pooling and paired comparison |
| `train.py` | acceptance, the identification check, the window sweep, the fits |
| `evaluate.py` | holdout error tables |
| `plots.py` | the figures, as PNG and editable SVG |
| `inference.py` | running a fitted model online, and the arithmetic that turns its prediction into an acceleration |
| `closed_loop.launch`, `closed_loop.py`, `run_closed_loop.sh` | the paired end-effector trials |
| `base_imu.xacro` | the deployed description plus a read-only source of the base's own acceleration, for the ceiling group |
| `closed_loop_analysis.py` | pairing, the error tables and the closed-loop figures |
| `dynamics.py` | the rigid-body model of the gantry and the arm it carries, from the expanded URDF |
| `dynamics_feedforward.py` | the explicit feedforward: the plant, its output stage, online and offline |
| `train_dynamics.py` | identification, the identifiable range, and the held-out comparison |
| `calibrate_dynamics.py` | the explicit model's output timing, fitted on archived trials |
| `plot_dynamics.py` | the frequency response, the held-out errors and the traces |
| `test_dynamics.py` | the rigid-body checks and the feedforward's online/offline equality |
| `video_*.{py,sh}` | the side-by-side recording |
