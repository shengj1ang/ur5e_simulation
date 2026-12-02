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
gap over 50 ms. This flag describes time continuity. The raw angular
acceleration estimate has high-frequency spikes and needs separate
characterization before use in feedforward. The Cartesian controller still
uses its legacy translational feedforward input.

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
53.5 rad/s² in the steady window despite the smooth command.
[Verification summary](stage3-six-dof-summary.csv).

The same VM also ran the original X and Z single tones with the original
filter settings and a YAML-driven XY run through `gantry_disturbance.launch`.
The XY run produced 23.52 mm and 25.17 mm peak-to-peak in its commanded axes.
The raw captures and launch logs are under
`/home/administrator/ur5e-review.16o0g8kt/{stage2_launch,stage3_six_dof}` on
the verification VM.
