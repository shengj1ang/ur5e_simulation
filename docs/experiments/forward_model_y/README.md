# Y-axis forward model

Stage 1 of [docs/FORWARD_MODEL.zh-CN.md](../../FORWARD_MODEL.zh-CN.md): can a
small model say where the gantry base will be a fraction of a second from now,
and does it beat the explicit models already in the repository?

Only the **Y axis** is here. Offline prediction is stage 1; the closed-loop
end-effector comparison is stage 2, and stage 3 takes apart why it came out
the way it did. X, Z, yaw, multi-axis excitation, training at a second arm
pose and online adaptation are later stages.

Nothing in this directory changes any control code or configuration: the
bringups read the deployed configuration files unchanged, and the only things
driven are the gantry velocity controller and the acceleration topic the
inertial feedforward reads. `base_imu.xacro` is the one file that touches the
robot description, and it does so by including the deployed one and appending
a read-only plugin.

## The two questions, kept apart

| Task | What the model is given at sample *k* | Models entered |
|---|---|---|
| **history only** | the base's own position and velocity up to *k*, nothing else | `const_velocity`, `linear_ar`, `mlp_nar` |
| **known command** | the same, plus the velocity commands already scheduled ahead | `linear_arx`, the `second_order_*` family, `mlp_narx` |

They are trained and scored separately and never pooled. Being told the future
command is a different, easier question, and a table that mixes the two says
nothing about either.

Both are asked for the same thing: the **position increment** and the
**velocity** of `base_link` at 25, 50, 100 and 200 ms ahead.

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

`collect.py --dry-run` prints the catalogue without starting anything, and
`--only NAME` or `--split train` drives part of it. `train.py --quick` cuts the
epochs down for a smoke test.

The [training-data follow-up](results/acceleration_augmentation/README.md)
adds two batches of Y-axis multisine and pulse runs and compares the same
residual models on the original holdout data. The
[seed and network-width study](results/seed_study/README.md) compares a wider
MLP across three training seeds and fresh offline and closed-loop conditions.

## What was recorded

One Gazebo bringup, the arm held at the SRDF `init` pose by
`arm_joint_controller` throughout, so the load on the gantry is the same in
every run. No Cartesian controller runs: it would be a second actuator working
on the same structure and its reaction would end up in the labels.

68 runs, one per catalogue entry, each driven from rest and returned to rest.
Per run, three raw streams, unfiltered and unresampled:

| File | Source | Columns |
|---|---|---|
| `command.csv` | the collector itself | `t` sim time the command was **published**, `vy_command` the value published |
| `base.csv` | `/base_pose_ground_truth` (p3d, 200 Hz) | `t`, `x y z`, `qx qy qz qw`, `vx vy vz`, `wx wy wz`, pose and twist of `base_link` in `world` |
| `joints.csv` | `/joint_states` (50 Hz) | `t`, `y_position`, `y_velocity`, `y_effort` |

`runs.csv` is the manifest: family, split, holdout, waveform parameters, the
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

Splits are over **whole runs**, never over windows. 43 train, 7 validation,
18 test. The test runs are six distinct kinds of holdout:

| Holdout | What it withholds | What it answers |
|---|---|---|
| `repeat` | nothing — the condition *is* in training | how much the score moves between two runs of the same thing |
| `new_seed` | the random phase | same distribution, unseen realisation |
| `frequency` | 2.5 Hz | a frequency between trained ones |
| `amplitude` | 0.25 m/s peak | an amplitude between trained ones |
| `waveform` | the whole `chirp` family | a kind of motion never trained on |
| `rhythm` | mid-run frequency changes | catching up after the rhythm changes |

`repeat` is the one to read first. It is not a generalisation test: it drives a
training condition a second time, so its error is the run-to-run floor. A model
that beats another by less than that spread has not been shown to be better.

## How the data becomes model input

`dataset.py` owns every decision that could be got wrong about lining the
streams up, so a mistake there can be fixed without re-running Gazebo.

* Each run is resampled onto a uniform 200 Hz grid with `t = 0` at the first
  commanded sample. The command is held, not interpolated — a zero-order hold
  is what actually reached the axis. The measurements are interpolated linearly.
* Features are **relative**: past positions as differences from the present
  position, and past velocities. The lags are 25 points spread evenly over the
  history window, so comparing a 0.25 s window with a 2 s one compares the span
  of history and not the number of parameters.
* With commands visible, the past commands at the same lags and the future
  commands at 12 points up to 200 ms ahead are added.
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
is just under one 200 Hz command interval.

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

## Files

| | |
|---|---|
| `profiles.py` | the excitation catalogue, the splits and the holdout checks |
| `collect.launch`, `collect.py`, `run_collect.sh` | the bringup and the collector |
| `dataset.py` | alignment, features, targets, splits, normalisation |
| `models.py` | every competing model |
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
