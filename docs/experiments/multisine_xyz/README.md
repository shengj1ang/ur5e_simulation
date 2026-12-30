# XYZ random-phase multisine base disturbance

> The controller code and parameters described here were last in `sim_control/` at
> commit `ac56323`; check it out to re-run this.

Two things live here: the audit and baseline re-run that establish what the
disturbance chain does today, and the verification of the XYZ multisine
generator that replaces the single-tone one as the main waveform.

The generator itself is `sim/sim_bringup/scripts/multisine.py`; it is driven by
`sim/sim_bringup/scripts/gantry_disturbance.py`, the same node and the same
launch file (`sim_bringup/launch/gantry_disturbance.launch`) that drove the
single tone, and configured by `sim/sim_bringup/config/gantry_multisine*.yaml`.
The single-tone path is unchanged and still the default.

The [six-axis experiment guide](six_dof.md) covers the optional model and
rotational configurations added after this baseline and XYZ work.

---

## 1  The chain, with source locations

### 1.1  What the base can actually do

Four gantry joints carry the arm, in a serial stack
(`sim/sim_description/urdf/xacro/main.xacro`):

| joint | type | axis | lines | limit (effort / velocity / travel) |
|---|---|---|---|---|
| `x_joint` | prismatic | world X | 134-140 | 2000 N / 100 m/s / ±5 m |
| `y_joint` | prismatic | world Y | 174-180 | 2000 N / 100 m/s / ±5 m |
| `z_joint` | prismatic | world Z | 214-220 | 2000 N / 100 m/s / -0.5 to 5 m |
| `r_joint` | revolute | world Z | 254-260 | 500 N·m / 100 rad/s / ±6.28 rad |

`world -> base_table -> x_axle -> y_axle -> z_axle -> plate -> base_link`, with
`associate_joint` (262) fixed. Every joint has `rpy 0` and the three prismatic
axes are `(1,0,0)`, `(0,1,0)`, `(0,0,1)`, so **a gantry translation axis index
is also a world axis index**, and the only rotation anywhere between world and
`base_link` is `r_joint` about z. Everything downstream relies on this; it is
why one rotation converts a world acceleration into `base_link`.

All four are `VelocityJointInterface` transmissions (320-370) and are driven by
a `JointGroupVelocityController` over all four, in that order
(`sim/sim_bringup/config/gantry_velocity_controller.yaml:17-23`). There is no
position loop: command a velocity, the axis moves at it; command zero and it
stops where it is.

So: **three translation degrees of freedom and one yaw are modelled and
driven.** Before this round only one axis at a time was driven, and only the
three translation axes ever had an acceleration published for them -
`r_joint` is excluded explicitly (`gantry_disturbance.py:160-162`).

### 1.2  Every signal, and what kind of number it is

| signal | topic / variable | frame | units | kind | source |
|---|---|---|---|---|---|
| gantry velocity command | `/gantry_velocity_controller/command` (`Float64MultiArray`, 4 entries over `AXES`) | world == gantry | m/s, rad/s | **command** | `gantry_disturbance.py:147`, published at `:172-174` |
| base linear acceleration | `/gantry/base_linear_acceleration` (`Vector3Stamped`) | `base_link` | m/s² | **model estimate** - the waveform's own second derivative, passed through a fitted model of the gantry's velocity loop. Never measured. | `gantry_disturbance.py:149`, `:186-194`; filter `BaseResponse` at `:79-130` |
| base pose and twist | `/base_pose_ground_truth` (`Odometry`) | world | m, m/s | **measurement**. The legacy p3d is configured for `base_link`; the recorded child frame is `plate` because Gazebo merges the fixed joint. The six-axis model preserves the `base_link` origin. | `main.xacro`, rate `base_pose_update_rate`, default 50 Hz, bringups pass 200 |
| tool pose and twist | `/ee_pose_ground_truth` (`Odometry`) | world | m, m/s | **measurement** (p3d on `ee_link`, fixed 50 Hz) | `main.xacro:270-279` |
| arm tool state | `/sim_cartesian_velocity_controller_sim/ee_state` | `base_link` | m, m/s | **measurement**, from forward kinematics on measured joint positions; the twist is differentiated from position, not Gazebo's joint velocity | `kinematic_chain_controller_base.h` `readJointStates()`; consumed at `PIDController.cpp:166,178` |
| held target | `/now_equilibrium` (`PoseStamped`) | `base_link` on arrival, latched into world | m | **command** | `PIDController.cpp:338`, latch at `:267-287` |
| Cartesian velocity command | `/sim_cartesian_velocity_controller_sim/command_cart_vel` (`Twist`) | `base_link` | m/s, rad/s | **command** | `PIDController.cpp:688` |
| feedforward twist / acceleration | `model_affect_ee_twist_`, `model_affect_ee_acc_` | world | m/s, m/s² | **estimate**: the base twist carried to the tool, and its backward difference over the *message* interval | `PIDController.cpp:212-214`, `:220-232` |
| loop timing | `/pid_control/sample_age` (`Vector3Stamped`) | - | s | **measurement**: x = base-state age, y = arm-state age, z = control period | `PIDController.cpp:405-414` |
| feedforward diagnostics | `.../inertial_feedforward_state` | `base_link` | N·m, rad | **model** | `cartesian_velocity_controller.cpp:510-518` |

Timestamps: the acceleration carries the node's own `rospy.Time.now()` at the
moment it was computed, the ground-truth topics carry Gazebo's physics stamp,
and `ee_state` carries the controller's. These are *different clocks' views of
the same sim time*, and the offsets between them are not zero - see 2.3 and
4.3, where they turn out to matter.

### 1.3  Disturbance generation to published acceleration

`gantry_disturbance.py`. In the single-tone path (`run_single_tone`, `:303`),
with amplitude `A`, `omega = 2*pi*f` and a raised-cosine envelope `e`:

```
velocity     = e(t) * A*omega*cos(omega*t)                           # commanded
acceleration = e(t) * (-A*omega^2*sin(omega*t)) + e'(t) * A*omega*cos(omega*t)
```

the second line being the product rule, because the envelope is part of the
motion (`:330-341`). Note the envelope multiplies the **velocity** here, so
the realised displacement is not `e(t)*A*sin(omega*t)`.

The acceleration then goes through `BaseResponse` (`:79-130`), a second-order
low pass at 20.61 Hz and damping 0.25, trapezoidally integrated on its output
and its rate. It exists because the node knows what it *asked* the gantry for
and the base does something measurably different: the base overshoots by
15.1 % and lags 12.5° at 8 Hz. The filter leaves the velocity command
untouched, so the disturbance itself is unchanged and older measurements stay
comparable; only the published number changes.

Finally `Driver.send` (`:167-194`) publishes the velocity over all four axes
and rotates the acceleration into `base_link` with
`world_to_base = R(q_base)^T` (`:160-165`), withholding it if no base
orientation has arrived or its stamp is stale by more than 120 ms.

### 1.4  `computeInertialTorque()` - inputs, formula, signs, frames

`sim_control/sim_cartesian_velocity_control/src/cartesian_velocity_controller.cpp:698-789`.

Inputs: `base_acceleration`, a `KDL::Vector` in `base_link` taken from the
topic (`baseAccelerationCallback`, `:673-686`, which rejects any message whose
`frame_id` is not `root_name`); the measured joint positions `joint_msr_.q`;
and the per-axis weights from `inertia_feedforward_gain`
(`loadInertiaWeights`, `:550-628`).

The premise is at `:699-708`: for a **world-fixed tip on a translating root**,
`J*qdd + Jdot*qdot = -a_base`. The torque that follows is affine in `a_base`,
so it is built one base axis at a time:

```
tau_bias  = M(q) * J#(-Jdot*qdot)                                    # :716-720
for axis in x, y, z:
    c          = a_base[axis]
    tau_axis   = M(q) * J#([-e_axis, 0]) + G(q; g = -e_axis)          # :741-749
    tau_axis  *= c
    tau_axis  += (c^2 / |a_base|^2) * tau_bias                        # :750-753
    tau_model += tau_axis
    tau_ff    += gain[axis] * tau_axis                                # :773
```

- `J#` is the damped least-squares inverse (`ik_sigma_min` 0.05, `ik_lambda`
  0.2), **fixed at this configuration**, which is what makes the map linear in
  `a_base`.
- `M(q)` is the joint inertia matrix (`JntToMass`, `:718`).
- `G(q; g = -e_axis)` is the gravity torque for a unit apparent gravity along
  `-e_axis` (`:747`, using one `ChainDynParam` per axis built at `:501-506`).
  **This is the sign to watch**: a base accelerating at `+a` loads every link
  exactly as a gravity field of `-a` would, and KDL's gravity torques are
  linear in the field, so this term is the torque per unit of acceleration
  along that axis.
- The `Jdot*qdot` term has no axis of its own, so it is split between the axes
  by each axis' share of `|a_base|^2` - which leaves a single-axis disturbance
  identical to weighting the whole torque at once (`:704-708`).
- With `inertia_project_translation` set for an axis (`:757-770`), that axis'
  torque is first turned into the servo's equivalent position offset
  `tau/p`, projected onto the disturbance axis, and turned back into a torque,
  which drops the cross-axis and rotational parts. Deployed for x and y.

All of this is in `base_link`, which is `root_name`
(`sim_control/sim_pid_control/config/sim_vel_controller.yaml`), and valid as a
frame for gravity because every joint from world to `base_link` has `rpy 0`.

### 1.5  How the compensation reaches the six joints

`writeVelocityCommands` (`:832-973`), per joint `i` of the six:

1. `q_cmd_(i) += q_dt_cmd_(i)*dt` - the integrated velocity command, clamped
   to within `max_command_lead` (0.1 rad) of the measurement (`:901-925`).
2. `command = q_cmd_(i) + dq_ff_(i)` - plus the gravity/Coriolis position
   feedforward (`:936`).
3. The inertial torque is clipped to `p * 0.025`, i.e. **a 25 mrad equivalent
   position offset** (`:930`), and zeroed entirely if that joint is
   lead-limited (`:933`).
4. The clipped torque becomes a position offset through a spring-damper, the
   backward-Euler inverse of `P + D*s` (`:948`):
   `offset += dt*(torque - p*offset) / (d + p*dt)`, with `p` and `d` read from
   `/gazebo_ros_control/pid_gains/<joint>` at init (`:468-483`).
   `static_inertia_mapping` instead sets `offset = torque/p` (`:946`).
5. `command += offset`, and that is what is written to the joint (`:965`).

The offset is added at the output only, never accumulated into `q_cmd_`, so
the anti-windup in step 1 keeps comparing the reference with the measurement.

Gates, all of which must hold for the correction to act (`:874-877`): a sample
newer than the controller start and no more than 50 ms old, `dt > 0`, the IK
reference unconstrained, and a non-zero weight on some axis.

### 1.6  Where the base disturbance enters the outer loop

`sim_control/sim_pid_control/src/PIDController.cpp:604`:

```
v_cmd = -K_p*e - K_i*int(e) - K_d*xdot - N_p*v_base@ee - N_d*a_base@ee + F_model
```

`v_base@ee` is the base twist carried to the tool, `base_real_twist_` plus
`omega x (R_base_world * arm_real_position_)` (`:212-214`); `a_base@ee` is its
backward difference over the **message** interval, not the control period
(`:220-232`), which is why `N_d` means what it says. With
`regulate_in_world: true` (`pid_params.yaml:234`) the held target is latched
into world once (`:267-287`) and the error is formed there and rotated back
into `base_link` (`:478-483`), so the base moving is an error the feedback
acts on directly rather than something only the feedforward opposes.

Note that this path is **independent of** `/gantry/base_linear_acceleration`:
the outer loop gets the base's motion from `/base_pose_ground_truth`, the
inner inertial feedforward from the topic the disturbance node publishes. Two
different estimates of the same physical thing, and only the second one is a
model.

### 1.7  Existing experiment entries

| entry | what it drives | waveform |
|---|---|---|
| `sim_bringup/launch/gantry_disturbance.launch` | loads the gantry controller, runs the node on a live bringup | single tone, now also multisine |
| `inertia_mapping_200hz/run.sh` + `bench.py` | isolated bringup, paired trials, its own waveform publisher | `PROFILES`: `single_3hz`, `single_5hz`, `multisine` (13 tones, 0.5-8 Hz) |
| `inertia_mapping_200hz/run_verify.sh` + `verify_base_response.py` | one tone at a time, via the node | single tone, 1-8 Hz |
| `inertia_mapping_200hz/run_standard.sh` | standard bringup smoke | none |
| `forward_model_y/run_collect.sh`, `run_closed_loop.sh` | Y-axis forward-model work | its own profiles |

`bench.py` already had a 13-tone multisine (`bench.py:36-40`) with random
phases from a seeded generator, amplitude weights `1/(1+(f/4)^2)`, peak
normalisation, a quintic position envelope and a `--cross-axis` option that
drives a *second* axis **with the same waveform** at a fraction of the
amplitude. What it did not have: independent per-axis waveforms, per-axis
seeds, three axes at once, jerk, or any of it in a configuration file.

---

## 2  Stage 1: baseline re-run

### 2.1  Command and environment

The command is the one `docs/inertial_feedforward_report.html` publishes for
re-running `init` X at both amplitudes:

```
bash docs/experiments/inertia_mapping_200hz/run.sh \
    /home/administrator/ur5e_sim_ws/experiment_results/stage1_baseline_x \
    --compare-tuned-inertia --inertia-phase-balanced \
    --pose init --axis x --inertia-seed 1021949
```

20 trials: 5 blocks (one per 1 ms disturbance sample phase) x 2 peaks
(20 mm/8 s, 30 mm/4 s) x 2 modes (`off`, `dynamic`), order alternating by
block.

Initial pose: SRDF `init`, reached by the trajectory controller before the arm
controller takes over (`bench.py:196-205`). Target: the tool's own pose at
that moment, published on `/now_equilibrium` and latched into world - so the
commanded trajectory is "hold still", and the whole measurement is
disturbance rejection. Analysis window: `FIT_DELAY` 1.5 s after each leg's
start, for 8 s or 4 s. Effective configuration as recorded in the run:
`K_p[x]` 12.0, `K_d[x]` 0.35, `inertia_alignment_threshold` 0.0,
`inertia_feedforward_gain` `[-2.0, -0.75, 1.0]`,
`inertia_project_translation` `[x, y]`, base state 200 Hz, `ff_gravity` and
`ff_coriolis` 1.0.

Environment: Ubuntu 20.04 VM, 4 cores, 7 GB, ROS Noetic, Gazebo 11.15.1,
workspace `~/ur5e_sim_ws` built with `catkin_make`.

### 2.2  Result

Paired `off - dynamic` differences over the 5 blocks, 95 % t intervals,
primary metric `tip_xyz_rms_mm` (the tool's 3-D displacement RMS in world
against its pre-disturbance reference) - the report's own metric and method:

| peak | metric | off | on | delta [95 % CI] | relative |
|---|---|---|---|---|---|
| 20 mm | tip 3-D RMS (mm) | 0.9785 | 0.7502 | +0.2283 [+0.1757, +0.2808] | +23.33 % |
| 20 mm | RMS transfer (%) | 11.211 | 8.541 | +2.670 [+2.264, +3.077] | +23.82 % |
| 20 mm | worst tone (%) | 39.61 | 25.03 | +14.59 [+13.50, +15.68] | +36.83 % |
| 20 mm | tip orientation RMS (mrad) | 2.121 | 1.516 | +0.606 [+0.514, +0.697] | +28.55 % |
| 30 mm | tip 3-D RMS (mm) | 1.5221 | 1.1436 | +0.3784 [+0.3239, +0.4330] | +24.86 % |
| 30 mm | RMS transfer (%) | 11.279 | 8.267 | +3.012 [+2.571, +3.454] | +26.71 % |
| 30 mm | worst tone (%) | 39.75 | 24.68 | +15.07 [+12.77, +17.36] | +37.90 % |
| 30 mm | tip orientation RMS (mrad) | 3.325 | 2.375 | +0.949 [+0.845, +1.054] | +28.55 % |

Health: base rate 200.00 Hz on every trial, `active_pct` exactly 0 / 100,
0 torque clips, 0 joint-speed warnings, peak joint offset 4.08 mrad (well
inside the 25 mrad bound), real-time factor 0.867.

Data: `stage1-baseline-trials.csv`, `stage1-baseline-responses.csv`.

### 2.3  How it compares to the archived report, and why it differs

Against `inertia_mapping_200hz/final-per-axis-recheck-trials.csv` filtered to
`pose=init, axis=x` - the same seed, the same gains, the same threshold:

| | archive | this run |
|---|---|---|
| 20 mm tip RMS off / on (mm) | 0.8213 / 0.6227 | 0.9785 / 0.7502 |
| 20 mm relative improvement | +24.17 % | +23.33 % |
| 30 mm tip RMS off / on (mm) | 1.2664 / 0.9930 | 1.5221 / 1.1436 |
| 30 mm relative improvement | +21.59 % | +24.86 % |
| base RMS, 20 / 30 mm (mm) | 8.118 / 12.678 | 8.180 / 12.657 |
| `fit_start_s`, first three | 238.38, 249.50, 260.62 | 238.38, 249.50, 260.62 |
| real-time factor | 0.996 | 0.867 |

**The effect reproduces; the level does not.** The excitation is identical -
base RMS within 0.8 %, fit windows to the centisecond - and the paired
improvement matches in sign, size and significance. But the tool's RMS is
~19 % higher in *both* modes, so something is degrading rejection uniformly
rather than touching the feedforward.

The one difference visible in the data is the real-time factor, and the
evidence that it is the cause:

1. It is repeatable, not drift. A second run of the same command
   (`--inertia-peak 20` only, `stage1-baseline-repeat-trials.csv`) gave off
   0.9994, on 0.8040, +19.55 % [+0.1581, +0.2327] - the same level, the same
   effect.
2. Within every single group of 5 blocks, RTF and transfer are negatively
   correlated (-0.47, -0.61, -0.68, -0.77 for 20-off, 20-on, 30-off, 30-on),
   across an RTF spread of only 0.016. Lower RTF, worse rejection.
3. The mechanism is measurable. Re-running with
   `UR5E_BENCH_RECORD_TIMING=1` recorded `/pid_control/sample_age`
   (`stage1-pid-sample-age-summary.csv`, 28 379 samples): the base state
   reaches the PID at a mean age of **6.44 ms** where a 200 Hz publisher
   implies ~2.5 ms, and the arm state at **7.87 ms** where 125 Hz implies
   ~4 ms. The control period itself is exactly 4.00 ms, so the PID keeps its
   250 Hz - the extra ~4 ms is transport and scheduling, which is what
   RTF 0.87 means.
4. The sensitivity is already documented. Appendix B of the report measures
   17.3 and 29.7 percentage points of transfer for the 50 -> 200 Hz change in
   base state rate, i.e. for roughly 7.5 ms of mean age; a few ms is the right
   order for the ~1.8-2.0 points seen here.
5. The VM was otherwise idle (load average 0.19 before launch, no stray
   `gzserver`), so this is host-level throughput, not contention from another
   run.

Independently confirmed in 4.3 below, where re-running the *archived*
single-tone verification on this VM today shows the same scale of extra delay.

**Consequence for comparability.** Absolute RMS levels from this VM are not
comparable with the archived report's; paired off/on comparisons within one
session are. Every comparison in this round is paired within a session, and
`rtf` is recorded per trial in all the trial CSVs. Nothing was changed to
obtain the re-run - no fixes were needed.

---

## 3  Stage 2: the generator

### 3.1  Files

| file | purpose |
|---|---|
| `sim/sim_bringup/scripts/multisine.py` | the waveform. No ROS import, so it is testable and plottable on its own. `Envelope` (197), `AxisWaveform` (301), `Multisine` (399), the schema and `validate` (660), `load` (815). Also a CLI: `python3 multisine.py <config> [--csv out.csv]`. |
| `sim/sim_bringup/scripts/gantry_disturbance.py` | the node. `Driver` (132) now sends all four axes and a 3-vector acceleration; `run_multisine` (266); `run_single_tone` (303) is the old waveform, unchanged in behaviour; `main` (368) picks between them on `~config`. |
| `sim/sim_bringup/config/gantry_multisine.yaml` | one axis, reproducing the validated 20 mm / 13-tone excitation |
| `sim/sim_bringup/config/gantry_multisine_xyz.yaml` | all three axes, interleaved bands, 12 mm each |
| `sim/sim_bringup/launch/gantry_disturbance.launch` | `config:=` selects the multisine; `on_exceed:=` overrides the file |
| `sim/sim_bringup/test/test_multisine.py` | 67 unit tests, run by `catkin_make run_tests_sim_bringup` |
| `sim/sim_bringup/test/test_gantry_disturbance.py` | 19 more: the per-axis parameter plumbing and `BaseResponse` itself |
| `verify_multisine.py`, `run_verify_multisine.sh` | the Gazebo verification in 4.2 |
| `identify_base_response.py`, `run_identify.sh` | the per-axis velocity-loop identification in 4.4. `--from-csv` refits an earlier run's measurement without Gazebo. |

### 3.2  The waveform

Per axis, the commanded **displacement** is `p(t) = e(t) * s(t)` with
`s(t) = sum_k a_k sin(w_k t + phi_k)`. All four quantities come from the
product rule in closed form, at any `t`, independent of the publish rate
(`multisine.py:437-465`):

```
p    = e s
p'   = e' s  +   e s'
p''  = e'' s + 2 e' s' +   e s''
p''' = e'''s + 3 e'' s' + 3 e' s'' + e s'''
```

with `s' = sum a_k w_k cos`, `s'' = -sum a_k w_k^2 sin`,
`s''' = -sum a_k w_k^3 cos`.

Note this differs from the single-tone path, where the envelope multiplies the
velocity (1.3). Here the envelope is on the displacement, matching
`bench.window()`.

Three envelopes (`Envelope`, `:197-299`), differing in how many derivatives
vanish at the ends - that is, in which published quantity is continuous at
start and stop:

| shape | `w(u)` | continuous through | steps |
|---|---|---|---|
| `septic` (default) | `35u^4 - 84u^5 + 70u^6 - 20u^7` | jerk | nothing |
| `quintic` | `10u^3 - 15u^4 + 6u^5` | acceleration | jerk, by `60 s(0)/ramp^3` |
| `raised_cosine` | `(1-cos(pi u))/2` | velocity | acceleration, by `pi^2 s(0)/(2 ramp^2)` |

`septic` is the default because jerk is now a limit, and a jerk limit means
nothing if the start itself steps the jerk. `quintic` is kept because it is
what `bench.window()` applies, so an archived run can be reproduced exactly.

### 3.3  Units and configuration

SI throughout: frequencies Hz, amplitudes and the displacement limit m,
phases rad, durations s, rate Hz, limits m/s, m/s², m/s³. Full schema in the
module docstring; both shipped YAMLs are commented key by key. Top level:
`duration`, `ramp_up`, `ramp_down`, `rate`, `envelope`, `normalisation`,
`normalisation_samples`, `limit_samples`, `seed`, `limits`, `on_exceed`,
`axes`. Per axis: `enabled`, `amplitude`, `frequencies`, `weights`, `phase`,
`seed`, `rolloff_hz`.

Unknown keys are an error, not a shrug: a typo in a configuration file would
otherwise run a different experiment than the one written down.

One, two or three axes is just how many axes are enabled. An axis with
settings runs; one with none, or with `enabled: false`, does not.

### 3.4  What normalisation means

`weights` set the tones' amplitudes relative to each other; `amplitude` sets
the size of the result; `normalisation` says which measure of the sum
`amplitude` refers to. One scalar per axis carries it, so normalisation never
changes the waveform's shape, the relative content of its tones, or any other
axis.

- **`peak`** (default): `a_k = amplitude * c_k / max_t |sum c_k sin(w_k t + phi_k)|`,
  the maximum over `normalisation_samples` points on `[0, duration]`.
  `amplitude` is then the peak excursion of the steady waveform - how the
  archived 20 mm and 30 mm disturbances are specified. It is a grid maximum,
  so the continuous peak can be marginally higher; at the 8000-point default
  the gap is under 0.01 %, and the limit check uses its own finer grid over
  the whole run, so nothing depends on this grid being exact.
- **`rms`**: `a_k = amplitude * c_k / sqrt(sum c_k^2 / 2)`. `amplitude` is the
  RMS of the steady part, exactly, for distinct frequencies.
- **`none`**: `a_k = c_k`; the weights are per-tone amplitudes in metres and
  `amplitude` must be absent.

Default weights are `c_k = 1/(1 + (f_k/4)^2)`, the 4 Hz roll-off the archived
runs used. Flat weights would put nearly all of the acceleration in the top of
the band, since a tone's acceleration goes as `f^2` at fixed displacement.

### 3.5  Limits and what happens when they are exceeded

`limits` bounds `|p|`, `|p'|`, `|p''|`, `|p'''|` for each enabled axis,
including ramps. `check_limits` uses `limit_samples` points as a starting
resolution, samples both sides of ramp boundaries, and uses analytical
derivative bounds to cover peaks between samples. The sampled Euclidean norm
is reported for information. `null` disables the corresponding check.

- **`error`** (default): raise `LimitError`, generate nothing. The node logs
  the breach and refuses to start, so a mistyped amplitude is caught before
  anything moves.
- **`scale`**: scale the axis by the tightest ratio of limit to conservative
  upper bound, then check the scaled waveform again. **The peak displacement is then below
  `amplitude`**; the factor is in `LimitReport.scale`, the node logs it as a
  warning, and anything comparing runs has to read it.
- **`warn`**: run as configured and report the breach.

Defaults (`DEFAULT_LIMITS`, `multisine.py:175-187`): displacement 0.040 m,
velocity 0.90 m/s, acceleration 30.0 m/s², jerk 950 m/s³. These bound a
mistyped configuration, not the validated family: the largest disturbance this
repository has measured with - 30 mm peak, 13 tones, 4 s with 1 s ramps - has
to pass whatever phases it draws, and over 200 seeds of exactly that spec the
peaks run 0.365-0.822 m/s, 10.8-27.9 m/s² and 402-851 m/s³. The defaults are
those maxima rounded up by about a tenth, and
`test_multisine.LimitDefaultsTest` fails if one is cut below what the spec can
ask for. Cross-check that the mechanism can take them: 2000 N of effort over
the ~40 kg moving on y is about 50 m/s², so 30 m/s² keeps 40 % in reserve, and
the strokes are ±5 m against a 40 mm limit. What actually bounds the useful
amplitude is the published acceleration - `BaseResponse` was identified over
0.5-8 Hz, so content far above that band is corrected by an extrapolation.

### 3.6  Reproducibility and axis independence

Each enabled axis draws its phases from **its own stream**, a
`SeedSequence(entropy=seed, spawn_key=(axis_index,))`
(`_phases`, `multisine.py:584-608`). Two consequences, both wanted: the same
configuration always gives the same waveform, and changing one axis - its
frequencies, amplitude, weights, or whether it runs at all - cannot move
another axis' phases, because no axis consumes draws from another's stream. A
per-axis `seed` overrides the derivation for that axis alone; a `phase` list
fixes it outright.

### 3.7  Decisions and why

| decision | reason |
|---|---|
| New module, old entry | "Multisine as the main implementation, reusing the old experiment entry": the waveform is new code, but it is driven by the same node, launch file and topics. `config:=` selects it; with `config` empty nothing about the single-tone path changes, and the launch does not even pass the single-tone parameters when `config` is set, so nothing half-applies. |
| `septic` default envelope | Jerk is a configured limit. A `quintic` start steps the jerk by `60 s(0)/ramp^3`, so limiting jerk while using it would be self-contradictory. `quintic` stays available for exact reproduction of archived runs, and the two differ only inside the ramps - over the steady window every archived analysis fits they are identical (`LegacyWaveformTest`). |
| Analytic derivatives, not differences | The published acceleration is a model estimate fed to a feedforward; differencing a 200 Hz velocity command would add quantisation and a half-sample delay to the one signal the inner loop trusts. Closed form also makes the jerk limit meaningful. |
| Jerk computed and limited, not published | No consumer in this repository takes a jerk. The limit exists to keep the commanded acceleration differentiable. |
| `bench.py` left alone | Its inline waveform is what every archived result was measured against. Rewriting it in this round would have changed the Stage-1 baseline under the comparison. `LegacyWaveformTest` instead pins the new generator to reproduce that waveform to 1e-9, so the migration can be made later and shown to be a no-op. |
| Per-axis limits | The URDF limits are per joint; three axes at 20 mm each pass their own limits individually. The resultant is a separate concern and is reported, not enforced. |
| `error` as the default `on_exceed` | A silent `scale` would produce a run whose amplitude is not what the file says, which is worse than a refusal. |
| Interleaved bands in the XYZ config | Three axes sharing one frequency grid are separable only through their phases. Interleaving makes them separable tone by tone, which is what made the separation measurement in 4.2 possible at all. |
| 12 mm per axis in the XYZ config | Three independent 20 mm axes put ~30 mm of resultant excursion into the base, past the largest single-axis stroke anything here has been measured at. At 12 mm the resultant peaks at 15.5 mm. Raising all three is a deliberate step past validated ground, not a default. |
| `r_joint` out of scope | This stage is the translation generator. The axis is rotational, no linear acceleration is published for it, and the node still drives it in the single-tone path as before. |

---

## 4  Verification

### 4.1  Unit tests

```
cd ~/ur5e_sim_ws && catkin_make run_tests_sim_bringup
```

71 tests pass (67 new + the 4 existing `test_wait_for_arm_settle` ones), on the
VM's Python 3.8 / numpy 1.17 and on Python 3.12 / numpy 1.26. What they cover:

- **Fixed seed / reproducibility**: same config, same waveform bit for bit;
  per-axis seed overriding the global one; fixed phase lists used verbatim;
  phases inside `[-pi, pi]`.
- **Axis independence**: changing or disabling one axis leaves the others'
  phases and amplitudes untouched; a one-axis run and a three-axis run command
  the shared axis identically; disabled axes command exactly zero; two axes
  with the same frequencies still get different phases.
- **Every combination**: x, y, z alone; x+y, x+z, y+z; all three. Each is
  checked to move exactly the axes it should.
- **Analytic derivatives**: `p'`, `p''` and `p'''` against central differences
  of the order above, for all three envelopes and for three axes at once -
  the only check that catches a wrong product-rule term. Plus a single tone
  against `sin` by hand, and the steady part against the bare sum.
- **Start/stop boundaries**: `septic` continuous through jerk; `quintic`
  continuous through acceleration and stepping jerk by exactly
  `60 s(0)/ramp^3`; `raised_cosine` stepping acceleration by exactly
  `pi^2 s(0)/(2 ramp^2)`. Continuity is measured by whether the gap across a
  knot shrinks with the sampling interval, not by an absolute threshold, since
  either side of a knot is a different polynomial; a test asserts that this
  check does fail on the two real steps.
- **Limits**: `error` refuses, `warn` reports and runs, `scale` brings every
  quantity inside using the worst of the four and touches only the offending
  axis; peaks cover the ramps; `null` disables; defaults admit the validated
  30 mm family over 40 seeds.
- **Normalisation**: `peak` hits the requested amplitude to 1e-4 relative,
  `rms` exactly, `none` takes weights as metres; scaling is uniform.
- **Legacy waveform**: `pid_tuning.wave()` + `bench.window()` reimplemented
  from those two functions and compared against the generator for both
  validated peaks - position to 1e-12, velocity 1e-11, acceleration 1e-9.
- **Shipped configs**: both load, stay inside their own limits unscaled, are
  reproducible, and the XYZ one drives all three axes.

### 4.2  In Gazebo: generator target vs base response

```
bash docs/experiments/multisine_xyz/run_verify_multisine.sh \
    /home/administrator/ur5e_sim_ws/experiment_results/stage2_verify
```

Standard bringup (`with_moveit_new.launch`, 200 Hz base state), the gantry
velocity controller loaded as the launch file would, then each shipped config
driven through `gantry_disturbance.py` and fitted over the steady window
(ramp + 1 s in, 1 s before the ramp-down, 6 s of fit). All tones of all axes
in one least-squares fit per axis, so no tone's residue lands in another's
estimate. Reference amplitudes come from `multisine.py` reading the same YAML
the node read.

This section is the **first** such run, with one velocity-loop model shared by
all three axes. It is what showed that model to be wrong on X and Z, and 4.4
is the identification and re-verification that followed. Data:
`multisine-verification-shared-model.csv` for this run,
`multisine-verification.csv` for the final one.

| config | axis | stroke ratio (base/commanded) | \|accel ratio - 1\| | \|phase\| | cross-axis leak |
|---|---|---|---|---|---|
| `gantry_multisine` | y | 0.971 - 1.123 | <= 0.027 | <= 9.26° | <= 0.46 % |
| `gantry_multisine_xyz` | x | 0.999 - 1.028 | <= 0.077 | <= 7.13° | <= 4.75 % |
| `gantry_multisine_xyz` | y | 1.014 - 1.118 | <= 0.017 | <= 8.95° | <= 4.04 % |
| `gantry_multisine_xyz` | z | 0.982 - 1.010 | <= 0.150 | <= 6.14° | <= 3.60 % |

Three findings.

**The configured waveform is the waveform the base gets.** Stroke ratios sit
within a few percent of 1 across 0.5-8 Hz, single-axis and three-axis alike.
The deviation that does exist is not noise: on Y it rises monotonically with
frequency to 1.123 at 8 Hz, which is the gantry velocity loop's own overshoot
that `BaseResponse` documents as 15.1 % at 8 Hz, measured independently here.

**The shared velocity-loop model is Y-specific.** X and Z barely overshoot at
all (1.028 and 1.010 at the top of their bands) where Y reaches 1.118. Applying
Y's 20.61 Hz / 0.25 model to all three therefore over-corrects the other two:
the published acceleration comes out 7.7 % high on X at 7 Hz and 15.0 % high on
Z at 8 Hz, against 1.7 % on Y. Below ~3 Hz every axis is within 3.6 %. This is
a property of the gantry and the pre-existing model, not of the new generator -
it was simply not visible while only one axis was ever driven. Identified per
axis and fixed in 4.4.

**The generator's axes are independent; the plant's are not quite.** Driving Y
alone leaves 0.46 % of its stroke on the other two axes. Driving all three,
each tone shows up on the axes it does not belong to at up to 4.75 % of its own
axis' stroke. The generator is exactly independent by construction and by unit
test, so this is coupling in the gantry - which is a serial stack, `z` riding
on `y` riding on `x` - and in the arm's reaction loading all three. A
three-axis identification has to allow for it.

### 4.3  Re-run of a representative Stage-1 experiment

```
bash docs/experiments/inertia_mapping_200hz/run_verify.sh \
    /home/administrator/ur5e_sim_ws/experiment_results/stage1_verify_base
```

The archived single-tone base-response verification, unchanged, 16 runs
(8 tones x correction on/off) through the refactored `gantry_disturbance.py`.
Two purposes: a regression test of the single-tone path after the refactor,
and an independent measurement of the timing offset diagnosed in 2.3. Data:
`stage1-base-response-verification.csv`, against
`inertia_mapping_200hz/base-response-verification.csv`.

**The refactor is clean.** The amplitude ratio reproduces the archive at every
one of the 16 points to within 0.6 percentage points, and the on/off contrast
is intact:

| | archive | this run |
|---|---|---|
| worst \|ratio - 1\|, correction on | 0.0134 | 0.0196 |
| worst \|ratio - 1\|, correction off | 0.1168 | 0.1140 |
| cross-axis leak, worst | 2.8e-4 m/s² | 3.6e-4 m/s² |

**And it closes the Stage-1 question.** The phase is larger today at every
frequency, by an amount that is constant when expressed as a delay:

| | archive, 8 Hz | this run, 8 Hz | extra delay, median over 1-8 Hz |
|---|---|---|---|
| correction on | 2.10° | 7.62° | 2.11 ms (1.52 - 2.55) |
| correction off | 14.27° | 20.57° | 1.99 ms (1.56 - 2.26) |

Frequency-independent, and the *same* in both conditions - so it is not the
`BaseResponse` model, which is the only thing the two conditions differ in.
This is the archived experiment, unmodified, measuring ~2 ms of extra
transport delay on this VM. It is the same quantity the multisine verification
sees as its ~2.8 ms residual (4.2, slightly larger because a multisine run
does more publishing per cycle) and the same quantity
`/pid_control/sample_age` measures as ~4 ms of extra sample age (2.3).

One mechanism, three independent measurements, and it accounts for the Stage-1
level shift without anything in the code having changed.

### 4.4  Per-axis velocity-loop identification

```
bash docs/experiments/multisine_xyz/run_identify.sh \
    /home/administrator/ur5e_sim_ws/experiment_results/stage2_identify
```

4.2 showed one velocity-loop model cannot serve three axes. This measures each
axis on its own and fits it one.

**The node now takes a pair per axis.** `~base_response_frequency` and
`~base_response_damping` accept one number, as every archived command passes,
or a list of three in x/y/z order; `BASE_RESPONSE_PER_AXIS` in
`gantry_disturbance.py` is the default, a zero frequency on an axis publishes
that axis uncorrected, and the launch file passes them as `rosparam` so a list
arrives as a list. `BASE_RESPONSE_FREQUENCY` and `BASE_RESPONSE_DAMPING` stay
as scalars under those names because `bench.py` imports them.

**Measurement.** One axis, one tone, 1 to 8 Hz, correction **off** so the
published acceleration is the commanded one, and

    H_plant(jw) = (j*w * base velocity phasor) / (commanded acceleration phasor)

Same excitation as the archived Y identification: 1.5 m/s² commanded, capped at
5 mm of travel. Data: `base-response-measured.csv`. Gains at 8 Hz:

| axis | gain at 8 Hz | shape |
|---|---|---|
| y | 1.127 | overshoots - the behaviour the model was built for, and within 0.5 % of the 1.132 the archived off-correction run measured |
| x | 1.055 | overshoots, a third as much |
| z | 0.999 | flat to 0.3 % across the whole band, but still lags |

**What can be fitted, and what cannot.** Not three parameters, and not two.
The band is 1 to 8 Hz and the resonance is above 20 Hz, so the response is
nearly flat and the parameters trade against each other. Fitting
(frequency, damping, delay) to *synthetic* data from a known model recovers it
exactly when the data is clean and falls apart when it is not: at 1 % gain and
0.3° phase noise - better than this rig achieves - a 31.5 Hz plant's recovered
frequency scatters by a median 5.8 Hz and its damping by 0.12. Run on the real
data it produced X at 14.4 Hz with a **−9.4 ms** delay, i.e. the measurement
leading the command, which is not physical. Below resonance

    |H| = 1 + (1 - 2*zeta^2)*(W/w)^2 + O((W/w)^4)

so low-band magnitude pins the combination `(1 - 2*zeta^2)/w^2`, not `w` and
`zeta` apart.

So: the **damping is chosen** from a short grid and the **frequency fitted** at
each, against **magnitude only** - magnitude is what this rig measures cleanly,
and it is untouched by the clock offset of 2.3, which corrupts only phase.
Where two dampings' gain errors are within the rig's own scatter, the phase
breaks the tie by *consistency* - the per-tone phase residual read as a delay
should be the same at every tone, since the offset is frequency-independent -
which is a phase score with the unknown offset divided out.

The grid matters: it spans the shapes a second-order low pass can have below
resonance. Under 1/√2 it overshoots, at 1/√2 its gain is maximally flat. The
worst in-band gain error by damping shows each axis picking its own shape, with
a clear minimum rather than a flat valley:

| damping | 0.25 | 0.40 | 0.55 | 0.707 | 0.90 | 1.20 |
|---|---|---|---|---|---|---|
| x | 0.24 % | 0.22 % | 0.36 % | 5.27 % | 6.75 % | 9.56 % |
| y | 0.57 % | 0.41 % | 3.43 % | 11.29 % | 12.68 % | 15.31 % |
| z | 2.45 % | 1.91 % | 1.24 % | **0.27 %** | 1.46 % | 4.43 % |

That is the part Y's model could not express. No 0.25 model reproduces Z at any
frequency, because 0.25 always overshoots and Z does not - which is why the
earlier fixed-damping attempt saturated at its frequency cap and still left
2.45 %.

**Result** (`base-response-fit.csv`), worst in-band gain error of each
candidate:

| axis | chosen model | this | Y's model | no correction |
|---|---|---|---|---|
| x | 20.85 Hz, 0.550 | 0.36 % | 8.94 % | 5.24 % |
| y | 20.61 Hz, 0.25 (archived, kept) | 2.01 % | 2.01 % | 11.26 % |
| z | 27.15 Hz, 0.707 | 0.27 % | 15.12 % | 0.46 % |

**Y keeps the archived model** although a refit reaches 0.57 %. Every archived
result - the whole of `docs/inertial_feedforward_report.html` and the Stage-1
baseline here - was measured with 20.61 / 0.25 on Y, and replacing it changes
the acceleration the inertial feedforward is fed, so those comparisons stop
being like-for-like. 1.4 points of gain error is not worth that. The policy is
`COMPARABILITY_MARGIN_PCT` in the script, stated rather than buried. That the
independent refit lands at 21.70 Hz, 5 % from the archived 20.61, is the
validation that the method works at all.

**Z takes a model rather than nothing.** No correction is close on gain
(0.46 % against 0.27 %) and was briefly deployed, but it asserts zero lag, and
Z lags: in the re-verification it gave Z +20.0° of phase error at 8 Hz against
+6.1° under Y's model. The 0.707 model wins or ties on every score, so there is
no reason to prefer identity. Identity now has to win outright on both gain and
phase consistency to be chosen.

**Re-verification.** 4.2's run, repeated with the per-axis models:

| config | axis | worst \|accel ratio − 1\| | top-tone phase |
|---|---|---|---|
| `gantry_multisine_xyz` | x | 7.69 % → **2.03 %** | +7.13° → −5.57° |
| `gantry_multisine_xyz` | y | 1.66 % → 2.19 % | +8.95° → +9.46° |
| `gantry_multisine_xyz` | z | 14.99 % → **2.75 %** | +6.14° → −5.02° |

Worst over the whole three-axis config: **0.150 → 0.028**, and the phase errors
on X and Z change sign, i.e. slightly over- rather than badly under-corrected.

Re-run again after the phase derivation was made portable, so on different
waveforms from the same seeds, the same configuration gives 0.036 for the
three-axis config and 0.025 for the single-axis one - inside the run-to-run
scatter below, which is the useful check that the per-axis models are a
property of the gantry and not of one phase draw. `multisine-verification.csv`
is that run.
Y is unchanged by construction; its 1.66 → 2.19 % is run-to-run scatter, which
three runs of the unchanged single-axis Y config put at 2.68 %, 2.55 % and
3.68 %. So the residual 2-2.8 % on X and Z is near this rig's own floor, and
pushing it lower would need a better measurement rather than a better model.

---

## 5  Reproducing all of it

The VM holds a plain copy of this checkout, not a git clone, so changes have to
be copied over before they take effect:

```
bash setup/02_build_workspace.sh          # on the VM, re-syncs and rebuilds
```

Then, from `~/ur5e_sim_ws/src/ur5e_simulation`:

```
# unit tests
cd ~/ur5e_sim_ws && catkin_make run_tests_sim_bringup

# the waveform, without Gazebo
python3 sim/sim_bringup/scripts/multisine.py \
    sim/sim_bringup/config/gantry_multisine_xyz.yaml --csv /tmp/xyz.csv

# stage 1 baseline
bash docs/experiments/inertia_mapping_200hz/run.sh <out> \
    --compare-tuned-inertia --inertia-phase-balanced \
    --pose init --axis x --inertia-seed 1021949
# add UR5E_BENCH_RECORD_TIMING=1 to record /pid_control/sample_age

# stage 2 verification in Gazebo
bash docs/experiments/multisine_xyz/run_verify_multisine.sh <out>

# per-axis velocity-loop identification, and a refit of an existing measurement
bash docs/experiments/multisine_xyz/run_identify.sh <out>
python3 docs/experiments/multisine_xyz/identify_base_response.py \
    --from-csv docs/experiments/multisine_xyz/base-response-measured.csv <out>

# whether BaseMotionState's acceleration can feed a feedforward (it cannot)
python3 docs/experiments/multisine_xyz/analyze_angular_acceleration.py \
    ~/ur5e_sim_ws/experiment_results/stage3_six_dof

# on a live bringup, instead of the single tone
roslaunch sim_bringup gantry_disturbance.launch \
    config:='$(find sim_bringup)/config/gantry_multisine_xyz.yaml'

# one velocity-loop model on all three axes, or none at all
roslaunch sim_bringup gantry_disturbance.launch base_response_frequency:=20.61
roslaunch sim_bringup gantry_disturbance.launch base_response_frequency:=0
```

Long runs want `nohup setsid ... &` and polling the log; a non-interactive
`ssh` does not source ROS, so each remote command needs
`source /opt/ros/noetic/setup.bash; source ~/ur5e_sim_ws/devel/setup.bash`
unless it goes through one of the `run_*.sh` scripts, which source it
themselves.

## 6  Data in this directory

| file | what |
|---|---|
| `stage1-baseline-trials.csv` | the 20-trial `init` X baseline, per trial |
| `stage1-baseline-responses.csv` | the same, per tone |
| `stage1-baseline-repeat-trials.csv` | the 20 mm repeat, with timing recorded |
| `stage1-pid-sample-age-summary.csv` | `/pid_control/sample_age` over 28 379 samples |
| `stage1-base-response-verification.csv` | today's re-run of the archived single-tone verification |
| `multisine-verification-shared-model.csv` | the Stage 2 Gazebo verification with one velocity-loop model on all three axes (4.2) |
| `multisine-verification.csv` | the same with the per-axis models (4.4) |
| `base-response-measured.csv` | the measured plant response, per axis per tone, correction off (4.4) |
| `base-response-fit.csv` | the chosen model per axis, with every candidate's score |
| `stage3-six-dof-summary.csv` | the six-axis verification, one row per case ([guide](six_dof.md)) |
| `angular-acceleration-estimator.csv` | pose, twist, pose-rate and differenced acceleration per axis per case, with each one's power split, from the run after the fix |
| `angular-acceleration-bandwidth.csv` | the backward difference's gain and delay against frequency |
| `six_dof_feedforward.md` | the stage 4 derivation and design, not implemented |
| `run_six_dof.sh` | brings up the six-axis model and runs `verify_six_dof.py` against it |

Raw `base.csv`, `ee.csv`, `inertia.csv` and `launch.log` are 10-25 MB per run
and stay on the VM, under
`~/ur5e_sim_ws/experiment_results/{stage1_baseline_x, stage1_timing_x,
stage2_verify, stage1_verify_base, stage2_launch, stage3_six_dof}/`.

## 7  Not done, and what is blocked

- **`bench.py` still uses its own inline waveform.** Deliberate (3.7). The
  migration is pinned as a no-op by `LegacyWaveformTest` but has not been
  made, so a `bench.py` run does not yet exercise the new generator.
- **Residual 2-2.8 % on X and Z after 4.4**, which three repeats of an
  unchanged configuration put at the level of this rig's run-to-run scatter.
  Lowering it needs a better measurement, not a better model: more tones, more
  repeats per tone, or a host at RTF 1.
- **Neither axis' natural frequency or damping is the physical resonance.**
  They are equivalent in-band models over 0.5 to 8 Hz, which is the only band
  `BaseResponse` was ever claimed over, and the band cannot separate the two
  parameters (4.4). Driving the gantry above 10 Hz to find the actual
  resonances would settle it, and would also say whether a second-order form
  is right at all.
- **Only one pair of parameters per *run*, not per *axis*, is reachable from
  the launch file's single-number form.** The list form covers it; a caller
  that wants to change one axis has to pass all three.
- **~2 ms of extra transport delay on this VM**, shown three ways (2.3, 4.2,
  4.3) and reproduced by the archived experiment unmodified, so it is
  diagnosed rather than open. What is *not* separated is how much of it is
  scheduling and how much is a stamp convention; that needs a run on a host at
  RTF 1.0. Consequence: absolute RMS levels and absolute phases from this VM
  are not comparable with the archived report's. Paired within-session
  comparisons are, and every trial CSV here records `rtf`.
- External forces and trajectory tracking remain outside these XYZ trials.
  See [the six-axis guide](six_dof.md) for the subsequent rotation work.
- **The six-axis dynamics feedforward is derived but not implemented.**
  [six_dof_feedforward.md](six_dof_feedforward.md) has the derivation, the
  frames and signs, which terms matter at these amplitudes, the double-counting
  analysis against the four compensations already in the loop, and the KDL
  mapping. It also records a bug that exists today independently of it:
  `sim_vel_controller.yaml`'s `gravity: [0, 0, -9.81]` is documented as valid
  only because nothing between world and `base_link` tilts, which the six-axis
  model made false, so the existing gravity feedforward is wrong by
  `9.81 sin(tilt)` whenever roll or pitch is non-zero - about 0.8 % of gravity
  at the shipped 8 mrad.
