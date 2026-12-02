# Six-axis gantry disturbances

Build the catkin workspace and source its `devel/setup.bash`. Start the
six-axis Gazebo model in one terminal.

```bash
roslaunch sim_bringup with_moveit_new.launch gui:=false headless:=true six_dof_gantry:=true
```

Run the mixed baseline configuration in another terminal on the same ROS master.

```bash
roslaunch sim_bringup gantry_disturbance.launch six_dof_gantry:=true \
  config:="$(rospack find sim_bringup)/config/gantry_multisine_6dof.yaml"
```

Edit `axes` to select translation and `rotation.axes` to select roll, pitch
or yaw. Omit the corresponding block for pure rotation or pure translation.
Each axis accepts its own tones, phase and seed. Both groups share the ramp
times, duration and sample rate. Translation uses metres and rotation uses
radians. The rotational limits apply to the individual joints. Choose small
excursions within the simulated gimbal range. The example commands 6 mm and
8 mrad per enabled axis.

Keep `six_dof_gantry` omitted on both launches for the original four-joint
model. A launch without `config` preserves the legacy single tone with its
original acceleration filter. Translation multisine uses the identified
per-axis filters by default.

## Model, frames and state

The optional model adds pitch and roll between the original yaw plate and the
arm. The two added bodies share the plate pivot and use portions of its
existing mass and inertia. The three tensors sum to the original plate tensor
in the neutral configuration. This is a lumped simulation model with the
original collision geometry. The MoveIt bringup reads the same `robot_description`.

The translation controller expects `[vx, vy, vz]` in m/s. The attitude
controller expects `[yaw, pitch, roll]` in radians. Position servos maintain
the selected attitude under the arm's load. With arm joint PIDs enabled, this
model uses a lower `shoulder_pan_joint` gain to avoid oscillation between the
two nearly coaxial yaw joints. The legacy four-axis model uses its original
gains. The model uses the intrinsic
rotation `Rz(yaw) Ry(pitch) Rx(roll)`. Each instantaneous
joint axis is expressed in `world` before summing its rate contribution.
The acceleration calculation differentiates both the rates and the moving
axes. The command topics `/gantry/target_angular_velocity` and
`/gantry/target_angular_acceleration` therefore carry physical world-frame
vectors for the commanded waveform around the neutral joint angles.

`/gantry/base_motion_state` carries Gazebo pose and twist, plus timestamped
acceleration derived from successive twists. Its frame is `world` and its
reference point is the `base_link` origin. The six-axis model preserves
`associate_joint` in Gazebo so the arm base remains distinct from the
gimbal pivot. This matters for the linear velocity and acceleration under
tilt. `acceleration_valid` is false at startup and after a reset or a sample
gap over 50 ms. This flag describes time continuity only and says nothing
about accuracy. The twist and acceleration are fitted from the pose rather
than taken from Gazebo's reported twist - see "Base acceleration estimate"
for why and for what the fit costs. The Cartesian controller still uses its
legacy translational feedforward input; the six-axis one is derived but not
implemented, in six_dof_feedforward.md.

## Verification

```bash
catkin_make run_tests_sim_bringup
catkin_test_results
python3 docs/experiments/multisine_xyz/verify_six_dof.py /tmp/ur5e-six-axis-check
```

The last command uses a running six-axis Gazebo bringup. It runs pure XYZ,
each of the three rotation axes individually, combined rotation and mixed
motion. The output includes the effective configuration, stamped base states,
command samples, analytic angular-rate targets and a summary of Gazebo motion.
Both absolute TF orientation differences and changes in that difference over
the measurement window are reported.

The ROS Noetic and Gazebo 11 verification passed 95 unit tests and all six
launch cases. In the mixed case, the base's XYZ peak-to-peak displacement was
11.57, 11.07 and 12.08 mm. The roll, pitch and yaw ranges were 14.88, 17.01
and 19.98 mrad. The maximum absolute Gazebo-to-TF orientation difference over
the six cases was 0.124 mrad. The maximum change in that difference was
0.152 mrad. The yaw-only case showed raw angular acceleration peaks up to
53.5 rad/s² in the steady window despite the smooth command, which is what
"Base acceleration estimate" below traces and fixes; after the fix the same
case peaks at 0.871 rad/s², 1.43x its commanded peak. Re-running the six
cases with the fix in place and the portable phase derivation, the maximum
absolute Gazebo-to-TF orientation difference was 0.448 mrad and the maximum
change in it 0.480 mrad, both still far inside the 4 mrad the check allows
but larger than before - the state is now published for the centre of the
fit window, so the TF lookup interpolates across a 35 ms older stamp.
[Verification summary](stage3-six-dof-summary.csv).

The same VM also ran the original X and Z single tones with the original
filter settings and a YAML-driven XY run through `gantry_disturbance.launch`.
The XY run produced 23.52 mm and 25.17 mm peak-to-peak in its commanded axes.
The raw captures and launch logs are under
`~/ur5e_sim_ws/experiment_results/{stage2_launch,stage3_six_dof}` on the
verification VM, 1.7 MB and 6.5 MB, which is why they stay there rather than
in the repository.

## Base acceleration estimate

`BaseMotionState.acceleration` was a first-order backward difference of
consecutive Gazebo twists, and the 53.5 rad/s² yaw peak above was not a
transient in the base's motion - it was that difference amplifying noise in
its input. Two separate defects, found by

```bash
python3 docs/experiments/multisine_xyz/analyze_angular_acceleration.py   ~/ur5e_sim_ws/experiment_results/stage3_final
```

which writes [angular-acceleration-estimator.csv](angular-acceleration-estimator.csv)
and [angular-acceleration-bandwidth.csv](angular-acceleration-bandwidth.csv).
It compares three views of the same motion against the commanded peaks
`multisine.py` computes from the same case YAML the run used, over the window
the verification scored, and splits each signal's power across the tone band
(0.5-3 Hz), 3-10 Hz and above 10 Hz.

**The difference had no out-of-band rejection.** It estimates the acceleration
at `t - T/2`, so against the true acceleration it is `sinc(wT/2)` with a phase
of `-wT/2`: at 200 Hz a pure 2.5 ms delay at every frequency and a gain error
of -0.01 % at the commanded tones, -0.26 % at 8 Hz, -2.55 % at 25 Hz, reaching
-3 dB only near 88 Hz. The bandwidth and delay were never the problem in band.
But white velocity noise is amplified by `sqrt(2)/T` = 283x, which is how
roll and pitch ended up 89-96 % out of band even though their twists were only
1.2 % out of band.

**And r_joint's position loop was the least damped of the three.** Its `d` was
2.0 where roll's was 6.0 at the same `p`, and yaw was the one axis whose
reported rate came out wrong: 0.299 rad/s peak against 0.069 commanded with a
third of its power above 10 Hz, in a broad hump near 80 Hz, where roll and
pitch reported 0.76 and 1.1x commanded and stayed under 2 %. r_joint is also
nearly coaxial with `shoulder_pan_joint`, which is the mode the lowered
`shoulder_pan` gain in `with_moveit_new.launch` exists to keep quiet - so the
least damped loop in the stack sat on the one axis with a partner to ring
against.

A band-by-band comparison against the pose is what separated the two: the
reported rate is 0.96x the pose's own derivative from 0.5 to 3 Hz - exact,
where it matters - and 2.1 to 4.6x it in every band above 3 Hz. The pose
itself carried 0.0 % of its power above 10 Hz on all six axes in all six
cases, with peaks 0.97 to 1.33x commanded, so the pose was the only view worth
differentiating.

### The fix, and what it bought

Two changes: `r_joint`'s `d` raised from 2.0 to 6.0 to match roll
(`config/gantry_velocity_controller_6dof.yaml`), and `base_motion_state.py`
rebuilt to fit a quadratic over a 15-sample symmetric window of the **pose**
and publish its centre, rather than passing Gazebo's twist through and
differencing it. The fit gives position, velocity and acceleration from one
least-squares solve, so they are mutually consistent; being centred, it has
zero phase error and a 35 ms output lag; and the angular fields go through
`gantry_kinematics.angular_motion`, so they carry the world angular velocity
and acceleration with the cross terms rather than Euler angle rates.

Peak against the commanded peak, and the share of power above 10 Hz, on the
driven axes:

| case | signal | axis | before | after |
|---|---|---|---|---|
| yaw | twist | yaw | 0.299 rad/s, 32.2 % | **0.084 rad/s, 0.0 %** |
| yaw | accel | yaw | 53.56 rad/s², x88.0, 99.6 % | **0.871 rad/s², x1.43, 4.6 %** |
| roll | accel | roll | 2.69 rad/s², x8.8, 88.7 % | 0.460 rad/s², x1.78, 25.0 % |
| pitch | accel | pitch | 5.86 rad/s², x13.0, 95.6 % | 0.525 rad/s², x1.27, 1.2 % |
| translation | accel | x/y/z | x1.6/2.6/3.2, 9-27 % | **x0.89/0.98/0.98, 0.0-0.1 %** |
| mixed | accel | roll/pitch/yaw | x13.9/14.3/78.7 | x4.44/1.43/1.68 |

So the field is now usable: the linear acceleration is within 2 % of commanded
with essentially no out-of-band content, and the rotational ones within a
factor of two. The one outlier left is roll in the mixed case, 4.44x with 46 %
above 10 Hz - the only place where translation and all three rotations run at
once, and worth a look before anything leans on roll there.

The window is a trade, and `window` is a parameter. Measured on the recorded
yaw pose against its 0.609 rad/s² commanded peak:

| window | lag | peak / commanded | > 10 Hz | gain at 1.75 Hz | gain at 8 Hz |
|---|---|---|---|---|---|
| 5 | 10 ms | 14.1 | 95.9 % | 0.999 | 0.977 |
| 9 | 20 ms | 3.7 | 41.8 % | — | 0.916 |
| **15** | **35 ms** | **1.7** | **4.5 %** | **0.988** | **0.774** |
| 21 | 50 ms | 1.4 | 0.6 % | 0.977 | 0.592 |
| 31 | 75 ms | 1.2 | 0.0 % | — | 0.283 |

15 is the default: the knee, where the out-of-band share has collapsed and the
lag is still small. It costs 1.2 % of gain at 1.75 Hz, the top tone in the
shipped six-axis configurations, and 23 % at 8 Hz - so it is sized for
rotation work and is too long for a disturbance reaching 8 Hz. Raising the
polynomial order would keep both; the fit is quadratic and that is not
implemented.

For a feedforward input, prefer the analytic
`/gantry/target_angular_acceleration` and `/gantry/base_linear_acceleration`
anyway. `sim_pid_control/config/pid_params.yaml` records what happened when
translation was tried the measured way: world-frame end-effector jitter rose
from 0.006 mm to 6.850 mm peak-to-peak with no disturbance at all. The
derivation for a rotational feedforward, and which terms are worth computing,
is in [six_dof_feedforward.md](six_dof_feedforward.md).

### A seed pins a waveform only within one environment

Found while writing the above, because the committed numbers could not be
reproduced off the VM. `multisine._phases` derives each axis' phase stream with

```python
np.random.SeedSequence(entropy=config['seed'], spawn_key=(index,))
```

and **`spawn_key` is not stable across numpy versions.** Same seed, same
configuration, two numpy versions:

| call | numpy 1.17.4 (the VM) | numpy 1.26.4 |
|---|---|---|
| `default_rng(412195)` | −0.754019 0.088441 0.011977 | same |
| `SeedSequence(entropy=412195)` | −0.754019 0.088441 0.011977 | same |
| `SeedSequence(..., spawn_key=(0,))` | −0.754019 0.088441 0.011977 | −0.437334 −0.672884 0.788354 |
| `SeedSequence(..., spawn_key=(2,))` | 0.882577 −0.868166 −0.391815 | −0.698223 0.107213 0.677881 |

So plain integer seeding is stable and `spawn_key` is not; on 1.17 a
`spawn_key` of `(0,)` is ignored outright. The commanded peak acceleration for
the same `roll.yaml` comes out 0.304984 rad/s² on the VM and 0.258091 rad/s²
elsewhere — 18 % apart, from the phase draw alone.

Consequences, in order of how much they matter:

- Every result in this directory was taken on the VM, so they are consistent
  with each other, and the analysis above is run there for that reason. The
  committed CSVs are the VM's output and repeat byte-for-byte on it.
- `test_multisine.ReproducibilityTest` checks that one configuration gives one
  waveform *within* an interpreter, which it does. Nothing checks across
  environments, so this passed unnoticed.
- The per-axis independence that `spawn_key` was chosen for still holds, and
  `seed_offset` keeps the rotation group's streams distinct from the
  translation group's on both versions. This is a portability defect, not a
  correctness one.
- It will matter for anything that treats a seed as the identity of a
  waveform - holding out frequency combinations and seeds for evaluation, or
  splitting data by seed.

Not fixed here: the repair is a one-line change in `_phases` to a
version-stable derivation, but it changes every waveform and so breaks
comparability with every run already recorded. That is a re-baselining
decision, not a bug fix.
