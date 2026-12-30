# Six-axis base dynamics feedforward

> The controller code and parameters described here were last in `sim_control/` at
> commit `ac56323`; check it out to re-run this.

The simulated Cartesian controller selects `off`, `legacy` or `six_dof` via
`base_feedforward_mode`. The default remains `legacy`. The mode controls
the base inertial offset. The arm's own fixed-base gravity and Coriolis
feedforward remains enabled according to its usual configuration.

## Frames and inputs

`W` is Gazebo world. `B` is the arm root, `base_link`. Its origin is
50 mm above the common gimbal pivot `P`. The controller reads that offset
from the fixed mount joint in the running URDF. All vectors in the
calculation below are expressed in `B`.

- `a_P` comes from the existing model of the prismatic gantry response,
  published as `/gantry/base_linear_acceleration`. It is the uniform
  translation input used by both laws.
- The fitted base state supplies attitude and angular velocity `ω`. Its
  sample timestamp is centred 35 ms behind publication at 200 Hz. The
  controller allows up to 100 ms of age for this state.
- `α` comes from the analytic world-frame target, accepted up to 50 ms
  old. It has an independent timestamp. The fitted and analytic inputs are
  freshness-checked individually and are expressed using the same base
  rotation. This is a feedforward approximation at the test frequencies.
- A rate floor of 0.025 rad/s suppresses the pose differentiator's
  standstill noise. A fresh nonzero acceleration admits the turning
  points of a commanded rotation. A missing attitude uses the original
  translation law. A missing rotation target leaves angular acceleration
  at zero.

In the six-axis model, the outer world-pose PID also receives the
pose-derived twist through `/gantry/base_odometry_fitted`. The original
four-axis bringup still uses `/base_pose_ground_truth`.

## What is added to the translation law

For a point with position `r` relative to the arm base and relative
velocity `v`, define its rotational acceleration about the common pivot.

```text
r_P = r_PB + r
a_rot(r, v) = α × r_P + ω × (ω × r_P) + 2 ω × v
a_B = a_P + a_rot(0, 0)
```

When a rotation is commanded and the XYZ drives are still, the arm base
can still have nonzero linear acceleration. The lever arm in both the tool
and link computations includes `r_PB`, so this motion is counted once.

The requested torques use the following contributions.

1. The uniform translation term uses the very same
   `computeInertialTorque()` call as legacy, including the deployed
   per-axis weights, translation projection and alignment gate.
2. The rotational tool increment is
   `M J# [-a_rot(r_tip, v_tip), -(α + ω × ω_tip_rel)]`. In the difference
   of the rotating and translating cases at identical arm state, the
   `Jdot*qdot` term cancels. The legacy branch retains its original bias.
3. Each link experiences `F = -m a_rot(r_com, v_com)`. Its rotational
   moment increment about the centre of mass is

   ```text
   ω_abs = ω + ω_rel
   M_com = -(I_com (α + ω × ω_rel)
             + ω_abs × (I_com ω_abs) - ω_rel × (I_com ω_rel))
   ```

   KDL returns inertia at the segment origin. `RefPoint(getCOG())`
   moves the tensor to the centre of mass before applying this equation.
   The wrench is then shifted once to the segment origin. The difference
   of Newton–Euler inverse dynamics with the wrenches and without them
   produces the added joint torque.
4. The gravity increment is `G(R_WBᵀ g_W) - G(g_nominal)`, scaled by the
   arm's existing gravity gain. A stationary tilted base can still need
   this correction.

The rotational tool and link terms share `inertia_rotation_gain`, which
defaults to 1. The sum uses the existing limited torque-to-position
mapping. Position lead and joint-velocity limits still apply. The
diagnostics report the four weighted contributions, the bounded torque,
the joint reference before and after the arm's fixed-base feedforward,
the final joint command, and the reason for gating.

The kinematics and wrench code is in
`base_inertial_math.h`.
The mode and torque composition are in
[`cartesian_velocity_controller.cpp`](../../../sim_control/sim_cartesian_velocity_control/src/cartesian_velocity_controller.cpp).

## Run the Stage 4 checks

In a built ROS Noetic catkin workspace, run each mode against a fresh
Gazebo instance. Use the same PID profile, SRDF `init` pose, waveform
configuration and seed for all modes. The stable six-axis profile uses
conservative world-pose gains and disables outer-loop derivative and
kinematic velocity feedforward. The original four-axis settings produced
large oscillations after switching into Cartesian hold even in `off`;
they have been retained for the four-axis experiments.

```bash
for mode in off legacy six_dof; do
  bash docs/experiments/multisine_xyz/run_six_dof_feedforward.sh \
    "$HOME/ur5e_sim_ws/experiment_results/phase4_pair" "$mode"
done
```

The script runs zero command, pure XYZ, roll, pitch, yaw and mixed motion.
Append `--cases zero mixed` to run a subset. `UR5E_STAGE4_ROS_MASTER_URI`
and `UR5E_STAGE4_GAZEBO_MASTER_URI` can select unused ports when another
simulation is running.

The scored interval is the steady portion of the waveform. The reference
is the world pose latched at controller handover. The position metric is
the RMS norm of the world position error. The orientation metric is the
RMS angular distance between unit quaternions. The script saves the
effective YAML, target, base states, end-effector pose and per-joint
commands. The three modes share the same conditions. Each mode starts in
a separate simulation and latches its own measured initial pose.

The exact stationary-base and rotational signs are tested in KDL. In
Gazebo, the zero-command case also checks the fitted base rate and the
dynamic torque outputs. Gazebo can still show sample-to-sample attitude
jitter and static tilt. These are both recorded.

```bash
catkin_make run_tests_sim_bringup run_tests_sim_cartesian_velocity_control
catkin_test_results
bash docs/experiments/inertia_mapping_200hz/run.sh \
  "$HOME/ur5e_sim_ws/experiment_results/phase4_legacy_20mm" \
  --compare-tuned-inertia --inertia-phase-balanced --pose init --axis x \
  --inertia-seed 1021949 --inertia-peak 20
```

## Evidence and limits

The ROS Noetic overlay built successfully, with 104 Python tests and six
KDL tests passing. The analytic cases cover the offset pivot, the
parallel-axis correction, the transport of a link's relative spin and
exactly zero rotational wrench with a stationary base.

The archived X-axis 20 mm test was repeated with the original controller
configuration. Its five off/on pairs gave 0.997 mm versus 0.756 mm of
three-dimensional RMS, a 24.2% reduction. The Stage 1 result was 23.3%.
[Archived-case rerun](stage4-legacy-regression.csv).

The six-axis checks ran 18 cases in Gazebo, one run per mode and stimulus.
Values below are tip position RMS in millimetres. The CSV also records
orientation error, timing, base motion, activation and torque diagnostics.

| Stimulus | Off | Legacy | Six DOF |
|---|---:|---:|---:|
| Zero command | 2.118 | 2.161 | 2.846 |
| XYZ translation | 7.422 | 7.440 | 7.696 |
| Roll | 3.726 | 3.765 | 4.081 |
| Pitch | 4.775 | 4.742 | 4.718 |
| Yaw | 4.474 | 4.440 | 4.889 |
| Translation and rotation | 9.712 | 9.342 | 9.914 |

In the six-axis zero-command window, the rotational tool and link torques
were zero and the fitted angular rate was 3.86 mrad/s RMS. The fitted
attitude varied by 1.33 mrad, and the static tilt correction remained active.
Rotation feedforward was active through the scored roll, pitch, yaw and
mixed windows. None of the scored windows reported a singular IK solution,
velocity limiting or a solver error. [Paired results](stage4-paired-summary.csv).
The recorded joint traces satisfy the torque sum and the final position
equals the nominal position plus its inertial offset at every scored
sample. The original Stage 3 six-case Gazebo motion check also passed with
the fitted state output.

The new mode's mixed position RMS was 6.1% higher than legacy's, and its
orientation RMS was 14.54 mrad versus 13.85 mrad. The pitch result was close
across modes. These runs verify the integration and give a performance
comparison for one pose, one seed and the conservative six-axis PID profile.
They support keeping the new mode opt-in. Performance across seeds,
frequencies, poses and PID profiles is unverified.

The verification VM stores raw logs, controller traces and base and tip
samples in `/home/administrator/ur5e-stage4.y580ywNC/paired-final` and
`/home/administrator/ur5e-stage4.y580ywNC/legacy-regression`. The Stage 3
smoke-test logs are in `/home/administrator/ur5e-stage4.y580ywNC/stage3-regression`.
