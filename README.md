# ur5e_simulation

**English** · [简体中文](README.zh-CN.md)

Gazebo simulation of a UR5e arm with a Robotiq 85 gripper on a 4-DOF gantry base,
a MoveIt configuration for it, and three different ways of driving the arm:

| Mode | Package | Idea |
|---|---|---|
| Joint trajectory | `sim_moveit_config` | Standard `JointTrajectoryController`, commanded by MoveIt. |
| Cartesian admittance | `sim_admittance_control` | A mass-damper-spring model pulls the end effector to a target pose, with the IMU's acceleration as the disturbance input, and outputs a Cartesian velocity. **It does not respond to external force** (§4.3). |
| Cartesian PID | `sim_pid_control` | Feedforward + feedback pose tracking (`K_p`/`K_i`/`K_d` plus the `N_p`/`N_d` feedforward terms). |

Both Cartesian controllers are *nodes*. Neither talks to Gazebo directly — they
publish a Cartesian velocity twist, and a custom `ros_control` plugin from
`sim_cartesian_velocity_control` resolves it to joint motion through KDL:

```
     admittance / PID node  --command_cart_vel-->  CartesianVelocityControllerSim  -->  Gazebo
            ^                                       (KDL, ros_control plugin)
            |                                                    |
            +----------------------  ee_state  ------------------+
```

On real hardware the plugin claims a `VelocityJointInterface`
(`CartesianVelocityController`); under Gazebo there is no velocity interface, so
the `...Sim` variant integrates the twist and commands a `PositionJointInterface`
instead. That is why every simulation config refers to
`sim_cartesian_velocity_controller_sim`.

> ### ⚠️ Do not refactor the low-level code
>
> `sim_control/` is the upstream original (commit `fe0886c`), restored byte for
> byte on 2026-12-28.
>
> * **Do not refactor, migrate or tidy up that directory** — the controller
>   plugin, the PID and admittance nodes, or their configuration.
> * **New features go on top**: a separate package or node that connects through
>   the existing topics and stock controllers. [§4.4](#44-joint-space-compensation)
>   is the pattern.
> * **If the low level really has to change**, say which files and why it cannot
>   be done above, get agreement first, and keep the change minimal.
>
> An earlier refactor wrote the inertial feedforward, the dynamics model and the
> learned residual into the controller plugin: 30 files and over 5000 lines, with
> a feedforward that existed only in the simulated controller and so could not
> reach the real arm. That version is kept at commit `ac56323`. The experiment
> scripts in `docs/` that depend on it need that commit checked out; their
> recorded data is unaffected.

---

## 1. Verified environment

Everything below was installed and run end-to-end in a VMware virtual machine:

| | |
|---|---|
| OS | Ubuntu 20.04 LTS (focal) |
| ROS | Noetic |
| Simulator | Gazebo 11 |
| Planning | MoveIt 1.1 (`ros-noetic-moveit`) |
| Graphics | VMware SVGA, software GL (`SVGA_VGPU10=0`) |

**Do you have to use 20.04?** For the scripted path, yes. ROS Noetic ships binary
packages for focal only, so `setup/01_install_ros_and_deps.sh` refuses to run on
any other release. The original upstream README also mentioned Ubuntu 18.04 +
Melodic; that combination is not covered by these scripts and was not tested
here. Some leftovers in the tree still point at the Melodic era — the root
`CMakeLists.txt` is the usual catkin toplevel symlink and it still points into
`/opt/ros/melodic` — but nothing in the build uses it, since catkin discovers
packages through their `package.xml`.

---

## 2. What is in the repository

```
sim/
  sim_bringup        launch files that start a whole scene (+ helper scripts)
  sim_description    URDF/xacro of the robot, meshes, RViz configs
  sim_gazebo         Gazebo worlds (one_brick, example, puzzle)
sim_control/
  sim_cartesian_velocity_control  ros_control plugin: Cartesian twist -> joints (KDL)
  sim_admittance_control          admittance controller node + parameters
  sim_pid_control                 Cartesian PID controller node + gains
  sim_general_control             servo/teleop configs (rqt, spacenav)
sim_joint_compensation/           joint-space base-motion compensation; where learned
                                  methods plug in (§4.4)
sim_velocity_guard/               timeout, speed and joint limits for Cartesian velocity
                                  commands (§4.6)
sim_planning/
  sim_moveit_config     MoveIt config: SRDF, kinematics, controller lists, move_group
  sim_general_planning  MoveIt demo nodes (general_arm_planning, x_arm_planning,
                        twelve_monkeys, hex_love)
  mission_mode          mode_switch.srv, shared by the planning nodes
setup/
  01_install_ros_and_deps.sh  phase 1: apt (needs root)
  02_build_workspace.sh       phase 2: workspace + build (no root)
docs/                         images used by this README
```

The robot model is a UR5e with a Robotiq 85 gripper mounted on a gantry with
`x_joint`, `y_joint`, `z_joint` and `r_joint`. The gantry joints use a velocity
interface and were originally driven by a `machine_tool_control` package which is
**not** part of this repository — see [§6](#6-known-issues).

---

## 3. Quick start

Two scripts, in this order. They are idempotent: re-running them is safe and only
does the work that is still missing.

```bash
git clone https://github.com/shengj1ang/ur5e_simulation.git
cd ur5e_simulation
sudo bash setup/01_install_ros_and_deps.sh     # ~2.5 GB download, 15-40 min
bash setup/02_build_workspace.sh               # no sudo
```

Then open a **new** shell (phase 2 appends the environment to `~/.bashrc`) and:

```bash
roslaunch sim_bringup with_moveit_new.launch
```

Gazebo and RViz come up, the robot is spawned as model `sim` next to a cinder
block, and `arm_joint_controller` + `gripper_controller` are running. You can drag
the interactive marker in RViz and hit **Plan & Execute**.

A full log of phase 1 is kept in `/var/log/ur5e_apt_install.log`.

### Phase 1 — `sudo bash setup/01_install_ros_and_deps.sh`

1. Refuses to continue unless `lsb_release -cs` is `focal`.
2. Pins apt to IPv4 (`/etc/apt/apt.conf.d/99force-ipv4`). Many VM DNS setups hand
   out a bogus AAAA record for the Ubuntu/ROS mirrors, which makes every apt call
   stall for minutes before falling back. Delete that file if your network is
   IPv6-native.
3. Installs build tools, adds the ROS apt source with a dedicated keyring
   (`signed-by=`, since `apt-key` is deprecated on focal), and installs
   `ros-noetic-desktop-full` — this is the 2.5 GB part (Gazebo 11 + RViz).
4. Installs the project's own dependencies, mapped one by one from the
   `package.xml` files: `moveit`, `moveit_visual_tools`,
   `pilz_industrial_motion_planner`, `ros-control` / `ros-controllers`,
   `gazebo-ros-control`, `control_toolbox`, `kdl_parser`, `kdl_conversions`,
   `joint_state_publisher_gui`, `pcl_ros`, `pcl_conversions`, `soem`, `rqt_gui`,
   `rqt_joint_trajectory_controller`, plus `catkin_tools` / `rosdep` / `wstool`.
5. `rosdep init`.

### Phase 2 — `bash setup/02_build_workspace.sh`

1. `rosdep update`, as your normal user. A failure here is not fatal —
   `catkin_make` does not need it.
2. Creates `~/ur5e_sim_ws/src` and runs `catkin_init_workspace`. Override the
   location with `WS=~/somewhere_else bash setup/02_build_workspace.sh`.
3. **Copies** this checkout to `$WS/src/ur5e_simulation` (rsync, with `.git`,
   `build` and `devel` excluded) and strips any CR characters from `*.sh`/`*.py`.
   Why a copy: `catkin_make` has to create symlinks inside `src/`, and VMware /
   VirtualBox shared folders (`vmhgfs`, `vboxsf`) do not support symlinks at all,
   so building a shared-folder checkout in place cannot work. If the checkout
   already lives inside the workspace, nothing is copied.
   **Commit in the original checkout, never in the copy** — the copy has no `.git`
   on purpose.
4. Clones the Gazebo mimic-joint plugin into the workspace:
   [`roboticsgroup_upatras_gazebo_plugins`](https://github.com/roboticsgroup/roboticsgroup_upatras_gazebo_plugins).
   This is the maintained fork; the plugin named in the old README does not build
   against Gazebo 11. Nothing is copied into `/usr/lib` any more — it is built as
   a normal workspace package.
5. `rosdep check` (informational), then `catkin_make -j$(nproc)`.
6. Symlinks `libroboticsgroup_gazebo_mimic_joint_plugin.so` →
   `libroboticsgroup_upatras_gazebo_mimic_joint_plugin.so` in `devel/lib`, because
   `robotiq_85_gripper.transmission.xacro` still refers to the historical file
   name. Without the alias the gripper's mimic joints do not follow.
7. Appends an environment block to `~/.bashrc`, once:

   ```bash
   source /opt/ros/noetic/setup.bash
   source ~/ur5e_sim_ws/devel/setup.bash
   export SVGA_VGPU10=0     # VMware's GL driver crashes Gazebo 11 without this
   ```

Re-run phase 2 after editing the sources: it re-syncs and rebuilds incrementally.

**Working on the code from here on:** [docs/WORKFLOW.md](docs/WORKFLOW.md) covers
the host/VM split, which changes need a rebuild and which do not, recipes for the
usual edits (gains, worlds, named poses, a new node), how to drive the robot by
hand, and how to find out what went wrong.

---

## 4. Running things

All commands assume `source ~/ur5e_sim_ws/devel/setup.bash` (the `.bashrc` block
does it for you).

### 4.1 Bringup

```bash
# Gazebo + MoveIt + RViz + trajectory controllers (the main entry point)
roslaunch sim_bringup with_moveit_new.launch

# same, but spawns into example.world and loads the Cartesian velocity controller
roslaunch sim_bringup with_admittance.launch

# just a world, no robot and no controllers - the quickest GL/Gazebo smoke test
roslaunch sim_bringup gazebo_test.launch
roslaunch sim_bringup gazebo_test.launch world:=$(rospack find sim_gazebo)/world/example.world
```

Controllers after `with_moveit_new.launch`:

| Controller | State | Type |
|---|---|---|
| `joint_state_controller` | running | `joint_state_controller/JointStateController` |
| `arm_joint_controller` | running | `position_controllers/JointTrajectoryController`, 6 arm joints |
| `gripper_controller` | running | `position_controllers/JointTrajectoryController` |
| `joint_group_position_controller` | loaded, stopped | `position_controllers/JointGroupPositionController` |

`rosrun rqt_joint_trajectory_controller rqt_joint_trajectory_controller` is the
quickest way to poke individual joints.

### 4.2 MoveIt planning demos

Start these on top of a running `with_moveit_new.launch`:

```bash
roslaunch sim_general_planning x_arm_planning.launch       # pick-and-place state machine
roslaunch sim_general_planning general_arm_planning.launch # equilibrium follower
roslaunch sim_general_planning twelve_monkeys.launch       # path through many object poses
roslaunch sim_general_planning hex_love.launch             # k-means variant of the above
```

The SRDF defines the groups `manipulator` and `endeffector`, with the named states
`init`, `home1`, `back`, `finale`, `1st_reco_start`, `2nd_reco_start`, and
`open`/`close` for the gripper.

What each one actually needs:

* `x_arm_planning` drives the full pre-pick → pick → pre-place → place sequence
  with MoveIt named targets, but the pick pose comes from
  `/object_visual_odometry` and a `mission_mode/mode_switch` service call. Nothing
  in this repository publishes that topic (it came from a vision node), so on its
  own the node moves to `1st_reco_start`, opens the gripper and then waits.
* `general_arm_planning` follows an equilibrium pose and switches between
  `arm_joint_controller` and `sim_cartesian_velocity_controller_sim` itself. It
  reads the arm state from `/sim_cartesian_velocity_controller_sim/ee_state`;
  point it elsewhere (the real robot's controller has no `_sim` suffix) with the
  `arm_state_topic` parameter. It also reads `/base_pose_ground_truth`, which a
  p3d plugin on `base_link` does publish - the gantry is unactuated, so that
  pose drifts rather than staying put (section 6).
* `twelve_monkeys` and `hex_love` are self-contained: they only publish a
  `nav_msgs/Path` and markers for RViz, so they need no controllers at all.

### 4.3 Cartesian control

Each of these loads `sim_cartesian_velocity_controller_sim` and starts its
controller node:

```bash
roslaunch sim_general_planning unity.launch   # PID control + planning node
roslaunch sim_general_planning adm.launch     # admittance control + planning node

# or just the controllers, on top of a running bringup:
roslaunch sim_pid_control pid_controller.launch
roslaunch sim_admittance_control admittance_controller.launch
```

Two things to know:

* These launch files use `controller_manager load`, which **loads but does not
  start** the controller. Start it explicitly:

  ```bash
  rosrun controller_manager controller_manager list
  rosrun controller_manager controller_manager start sim_cartesian_velocity_controller_sim
  ```

* `arm_joint_controller` and `sim_cartesian_velocity_controller_sim` claim the
  same six joints, so only one of them can run. If the start above is rejected,
  stop the trajectory controller first — MoveIt execution stops working until you
  switch back:

  ```bash
  rosrun controller_manager controller_manager stop arm_joint_controller
  ```

  `roslaunch sim_bringup init_pose_start_controllers.launch` is meant to do both
  steps for you — set the arm to the pose in
  `sim_bringup/config/initial_pose.yaml`, then switch from
  `arm_joint_controller` to the Cartesian controller. Only the switch actually
  happens; the pose part is a no-op (§6).

Topics:

| Topic | Direction | Meaning |
|---|---|---|
| `/sim_cartesian_velocity_controller_sim/command_cart_vel` | in | commanded end-effector twist |
| `/sim_cartesian_velocity_controller_sim/ee_state` | out | current end-effector state |
| `/imu2` | in | acceleration used by the admittance controller |
| `/ft_sensor/data` | in | external wrench; the admittance node reads it but does not use it |

The kinematic chain used by the plugin is `base_link` → `ee_link` at 125 Hz
(`sim_vel_controller.yaml` in each control package).

**Limits of the original controllers:**

* Use them only with `joint_pid_gains:=false`, the bringup's default. The
  simulated variant re-integrates from the measured position every cycle and has
  no setpoint of its own. On servo joints the arm collapses even with the PID
  node running: the end effector was measured more than 60 mm off.
* Keep the PID or admittance node running in the default mode too. With nobody
  commanding, the end effector was measured sinking at about 8.5 mm/s.
* The hardware variant, `CartesianVelocityController`, has **no command timeout
  and no joint limit check**: if the commanding node exits or the network drops,
  the arm keeps moving at the last twist it received. Always put the guard from
  [§4.6](#46-safety-limits) in front of it, and set the safety limits in the UR
  control box.
* **Admittance control does not respond to external force.** The node subscribes
  to `/ft_sensor/data`, but computes its acceleration only from the pose error,
  the damping and the acceleration on `/imu2`. With 50 N applied, the end effector
  did not react at all. It does hold a pose and follow `/now_equilibrium` (with
  `frame_id` set to `adm`), about 5 mm off in steady state.
* The IK is undamped. Do not start near a singularity, which includes the fully
  extended pose the bringup leaves the arm in.

### 4.4 Joint-space compensation

`sim_joint_compensation` holds the end effector still in the world while the
base moves. It is a 50 Hz node above the controllers: it reads the base odometry
and the joint angles, works out joint targets, and sends them as a
`JointTrajectory` to the stock trajectory controller. It changes no controller
and does not go through the Cartesian velocity controller.

```
base odometry ─┐
joint angles ──┴─> predictor ─> one IK step per cycle + joint residual ─> trajectory controller ─> arm
```

Usage, with a bringup running and the arm moved to a well-conditioned pose such
as `init`:

```bash
roslaunch sim_joint_compensation joint_compensation.launch
rosservice call /joint_compensator/enable "data: true"    # holds the present tool pose
rosservice call /joint_compensator/enable "data: false"
```

| Topic (under `/joint_compensator/`) | Content |
|---|---|
| `status` | `enabled`, `disabled` or `fault: reason` |
| `nominal`, `residual` | the joint target from the kinematics, and the joint residual a learned method added |

**Plugging in a learned method.** Subclass `Predictor` in `predictors.py`,
implement `step(history, lead)`, add it to `PREDICTORS`, and select it with
`predictor:=name`. A predictor can return two things: how far the base will have
moved `lead` seconds from now, and a joint residual (clipped to ±0.025 rad). It
never touches ROS or a controller, and an invalid output falls back to
extrapolation. There are two so far: `extrapolate` (the base keeps its present
velocity; the default) and `base_forward` (the Y-axis base forward model trained
earlier, with the other axes extrapolated). No joint residual model has been
trained yet.

**Protection.** Compensation stops when base or joint data is more than 0.06 s
old, the following error is too large, or a joint target leaves its limits. The
arm stays at its last target and compensation resumes only after another enable.

**Results in simulation.** End-effector position error in the world, RMS, mm:

| Disturbance (along Y, 8 s) | Joints locked | Original PID | `extrapolate` | `base_forward` |
|---|---|---|---|---|
| 1 Hz | 22.1 | 17.2 | 0.65 (0.50–0.92) | 0.67 (0.39–0.92) |
| 3 Hz | 7.4 | 4.1 | 1.26 (0.99–1.59) | 0.90 (0.74–1.20) |
| mixed | 14.4 | 11.0 | 0.60 (0.58–0.62) | 0.58 (0.51–0.68) |

The last two columns use `lead_s` 0.02 and are means of three runs (minimum and
maximum in brackets); the first two are single runs. The original PID can only be
tested on kinematic joints and the other three columns are on servo joints, so
it is not a strictly like-for-like comparison; `extrapolate` on kinematic joints
gave 1.02 / 1.32 / 0.80 in a single run.

* The learned base model has no clear advantage yet: the ranges overlap. It may
  be slightly better at 3 Hz, but three runs do not settle it.
* **Do not raise `lead_s` freely.** The arm's reaction moves the base, and
  predicting further ahead amplifies that. On servo joints with no disturbance at
  all, `extrapolate` was stable at 0.03 and oscillated by itself at 0.05;
  `base_forward` was stable at 0.02 and oscillated at 0.03.
* With the node killed in the middle of the 1 Hz disturbance, the arm stopped at
  its last target and did not move on.

To reproduce (`sim_test.launch` starts a headless Gazebo):

```bash
roslaunch sim_joint_compensation sim_test.launch
rosrun sim_joint_compensation evaluate_hold.py /tmp/hold --methods locked,extrapolate:0.02,base_forward:0.02
```

**Not tested on the real arm.** `real:=true` loads `config/real.yaml` and uses
`ur_robot_driver`'s `/scaled_pos_joint_traj_controller`. Start `lead_s` at 0 and
raise it in small steps with the base at rest, stopping well short of any
oscillation. Set the base odometry topic with `base_odom:=` and check that
`base_twist_frame` matches it.

Realistic rocking of the tracked base, filters for motion-capture data and a demo: [docs/experiments/realistic_rocking](docs/experiments/realistic_rocking/README.zh-CN.md) (Chinese).

### 4.5 Tuning

| File | What |
|---|---|
| `sim_control/sim_pid_control/config/pid_params.yaml` | `K_p`/`K_i`/`K_d`, feedforward `N_p`/`N_d`, `workspace_limits`, `arm_max_vel`, loop rate |
| `sim_control/sim_admittance_control/config/admittance_params.yaml` | `mass_arm`, `damping_arm`, `stiffness_arm`, `equilibrium_point_spring`, `workspace_limits` |
| `sim_planning/sim_moveit_config/config/sim_trajectory_control.yaml` | trajectory controller tolerances and publish rates |
| `sim/sim_bringup/config/initial_pose.yaml` | joint values for the initial-pose helper |
| `sim/sim_bringup/config/gazebo_joint_pid_gains.yaml` | per-joint PID gains for gazebo_ros_control, i.e. how stiff the arm is (§6) |
| `sim/sim_bringup/config/gantry_velocity_controller.yaml` | the only controller for the four gantry axes; used to inject a base disturbance (§4.4) |
| `sim_control/*/config/sim_vel_controller.yaml` | the Cartesian controllers' chain and state publish rate |
| `sim_joint_compensation/config/sim.yaml`, `real.yaml` | lead, limits and protection thresholds of the joint-space compensation (§4.4) |
| `sim_velocity_guard/config/sim.yaml`, `real.yaml` | timeouts, speed and joint limits for Cartesian velocity commands (§4.6) |

All gain matrices are 6×6, written out row-major as a flat list.

One knob lives in a launch file rather than a YAML. `base_pose_update_rate` on
`with_moveit_new.launch` (default 200.0) sets how fast the `base_link` p3d
plugin publishes `/base_pose_ground_truth`; it is a xacro argument, so it takes
effect at spawn and changing it means restarting the bringup.

### 4.6 Safety limits

> **Everything here is software protection, not a safety function. It does not
> replace the UR control box's safety settings or the emergency stop, and it has
> not been tested on the real arm.**

**Cartesian velocity control (PID, admittance)** is protected by
`sim_velocity_guard`, a separate node between the commanding node and the
original controller. It changes nothing in `sim_control/`:

```bash
roslaunch sim_velocity_guard velocity_guard.launch          # real:=true on the real arm
roslaunch sim_pid_control pid_controller.launch CMD_TOPIC_ARM:=/velocity_guard/command
# once the Cartesian velocity controller is running:
rosservice call /velocity_guard/enable "data: true"
```

`admittance_controller.launch` takes the same `CMD_TOPIC_ARM` argument.
**Without that argument the commands go straight to the controller and nothing is
protected.** Until enabled the guard sends zero velocity; its state is on
`/velocity_guard/status`.

| Limit | Simulation | Real arm | When it trips |
|---|---|---|---|
| Command timeout | 0.1 s | 0.1 s | stop |
| Joint state timeout | 0.1 s | 0.1 s | stop |
| NaN or infinity in the command | — | — | stop |
| Joint outside its limits | ±3.0 rad | ±3.0 rad | stop (slowed on the way there) |
| Tool linear speed | 1.0 m/s | 0.25 m/s | whole twist scaled down, direction kept |
| Tool angular speed | 2.0 rad/s | 0.5 rad/s | same |
| Joint speed, also near singularities | 3.0 rad/s | 0.5 rad/s | same |

"Stop" sends zero velocity and then switches to the trajectory controller, which
holds the position (`scaled_pos_joint_traj_controller` on the real arm; it has to
be loaded already). It does not resume by itself: switch back to the Cartesian
velocity controller, then enable again. If a joint is already outside its limits,
bring it back with the trajectory controller first. The values are in
`sim_velocity_guard/config/`; narrow the real arm's joint limits to fit the cell.

Measured in simulation with the tool moving at 80 mm/s:

| Case | Result |
|---|---|
| Commands stop, no guard | 250 mm in 3 s and still moving |
| Commands stop, with the guard | stopped in about 0.2 s after 9 mm; does not move again when commands return |
| The guard itself killed | roslaunch restarts it; stopped after 0.77 s and 63 mm |
| Joint limits narrowed to ±0.08 rad, driven at them | stops at 0.080 rad |

With the guard in between, the original PID's tracking error is about the
same (RMS, means of two runs each): 18.2 → 18.8 mm at 1 Hz and 12.6 → 11.3 mm for
the mixed disturbance.

**Remaining risk:** if the guard itself crashes there is about 1 s without
protection until roslaunch restarts it, and the arm keeps its last velocity: up
to about 25 cm at the real arm's speed limit. Only a timeout inside the original
controller would close that gap, and that is a low-level change.

**The joint-space compensation (§4.4)** has its own data timeouts, joint limits,
speed limit and following-error check. It sends position targets, so the arm stops
if the node crashes, and it does not need this guard.

**Before using the real arm, check at least these in the teach pendant's safety
settings:** joint position and joint speed limits, TCP speed and force limits,
safety planes around the workspace, and a working emergency stop. Keep the control
box's limits wider than those in `real.yaml`, so that the software normally stops
first and the control box is the last line of defence.

---

## 5. Other demos

### twelve_monkeys

Find a reasonable manipulation path through a large set of object poses:

1. Assume an ellipse with the start and end poses as its foci.
2. Take the *k* nearest object poses.
3. Rank them by distance to the start and end poses.
4. Done.

Blue points: object poses · pink arrows: manipulation poses · green: the path.

![result](docs/img.png)

### hex_love

The same problem solved with k-means instead.

![result](docs/hex_love.png)

---

## 6. Known issues

* **`machine_tool_control` is not in this repository.** `with_moveit_new.launch`
  used to include it unconditionally, which made bringup fail with
  `resource not found` in a plain checkout. The include is now opt-in:

  ```bash
  roslaunch sim_bringup with_moveit_new.launch use_machine_tool:=true
  ```

  Pass that only once the package is in your workspace. Without it the gantry
  joints (`x_joint`, `y_joint`, `z_joint`, `r_joint`) have no controller, and an
  unactuated joint does not stay put: over a long session they creep (measured
  `x_joint` +1.46 m, `y_joint` +4.95 m, `r_joint` -9.35 rad after a few hours),
  which slowly carries the arm base with them. Anything that feeds the base
  motion forward — `sim_pid_control`'s `N_p`/`N_d` terms — reacts to that creep.

* **`No p gain specified for pid` spam on startup.** `gazebo_ros_control` prints
  this for every joint whose `/gazebo_ros_control/pid_gains/...` parameter is
  missing. It is not fatal — with a `PositionJointInterface` Gazebo sets the joint
  position directly. The dynamics parameters in this repository were deliberately
  left alone; add a `pid_gains` block if you want the warnings gone.

* **Gazebo dies immediately under VMware/VirtualBox.** You need
  `export SVGA_VGPU10=0` (phase 2 puts it in `~/.bashrc`). Check the GL stack with
  `glxinfo | grep "OpenGL renderer"`.

* **`bad interpreter: ...^M` or strange xacro parse errors.** A CRLF working tree.
  `.gitattributes` forces `eol=lf` for everything but binary assets; if your
  checkout predates it, refresh it with `git rm --cached -r .` followed by
  `git reset --hard`. Phase 2 also strips CRs from the copy it builds.

* **`puzzle.world` needs a model this machine may not have.** It references
  `model://puzzle_ball_joints`, which is not in the repository and comes from
  Gazebo's online model database; without it the world opens with nothing but the
  ground plane and `Error Code 12 Msg: Unable to find uri[model://puzzle_ball_joints]`
  in the log. `one_brick.world` (cinder block) and `example.world` (ground plane
  only) both load as they are.

* **`/base_pose_ground_truth` moves, and the controllers' feedback does not see
  it.** `main.xacro` carries a second `libgazebo_ros_p3d.so` plugin on
  `base_link`, so the topic is published at `base_pose_update_rate` - 200 Hz by
  default now, 50 Hz when the numbers below were measured - and carries the arm
  base's pose and twist in `world`. Measured: the PID node's callback fires 1410 times
  in one run, with the base motion carried to the end effector coming out at
  about (0.22, 0.06, -0.07) mm/s - the unactuated gantry creeping, `z_joint`
  sinking from -0.0009 m to -0.0025 m over 38 s.

  That matters because `ee_state` reports the end-effector pose in `base_link`,
  so the feedback loop is blind to the base moving: the arm holds its pose
  relative to a base that is itself drifting. The `N_p` and `N_d` feedforward
  terms exist for exactly this, and they are live.

  (Both p3d plugins are also named `p3d_base_controller`. Both load and both
  topics publish, so this is cosmetic, but a duplicate plugin name is not
  something to copy.)

* **The arm's joints have two models, and the default is kinematic.** By default
  Gazebo places each joint exactly at its command, so the arm has no dynamics and
  an external force barely moves it. Passing `joint_pid_gains:=true` to the
  bringup loads `sim_bringup/config/gazebo_joint_pid_gains.yaml` and makes every
  joint a torque-limited servo: about 2810 N/m at the end effector in the `init`
  pose, with 29 mm of sag under its own weight. The original Cartesian controllers
  work only with the first; the joint-space compensation (§4.4) works with both.

  The gantry's effort limits (2000 on x/y/z, 500 on r) and the arm's ±3.0 rad
  joint limits were set for the servo model and stay in both.

* **Nothing in the bringup can set the arm's startup pose.** Two mechanisms try
  to and neither works, so the arm always comes up at the URDF's own zero pose,
  fully extended, which is the elbow singularity.

  `init_pose_start_controllers.launch` calls `/gazebo/set_model_configuration`,
  the service reports `success: True`, and the arm does not move. Measured: arm
  at the SRDF `init` pose, `initial_pose.yaml` asking for `elbow_joint: 0.0`,
  arm still at `elbow_joint 1.5700` afterwards. Only the controller switch in
  that script has an effect.

  The `-J <joint> <value>` arguments the spawner passes in
  `with_moveit_new.launch` are a no-op as well. That is easy to miss, because
  the file asks for 0 on all six arm joints, which is where the arm would be
  anyway. Measured by asking for something else: spawning with
  `-J shoulder_lift_joint 1.57 -J elbow_joint 1.57 -J wrist_2_joint 1.57
  -J wrist_3_joint 1.57` leaves every one of those joints at 0.000.

  Both have the same cause: `gazebo_ros_control`'s
  `DefaultRobotHWSim` keeps a position command for every joint of a
  `PositionJointInterface` and writes it to Gazebo every cycle, whether or not
  any controller is running (by default there are no
  `/gazebo_ros_control/pid_gains`, so that write is kinematic). Whatever that
  command holds wins over any teleport.

  To place the arm, drive it there with a controller: send a trajectory to
  `arm_joint_controller` and switch afterwards (docs/WORKFLOW.md §5).

  `init_pose_start_controllers.launch` also takes the arm away from MoveIt,
  which is what it is for — it switches from `arm_joint_controller` to the
  Cartesian velocity controller — but MoveIt execution stops working until you
  switch back (`controller_manager start arm_joint_controller`).

* **The Cartesian IK is undamped, and the arm starts at a singularity.** The
  original uses `KDL::ChainIkSolverVel_pinv_givens`, a plain pseudo-inverse.
  Measured from the fully extended pose, a 0.02 m/s command along x solved to a
  joint velocity norm of 1.84 rad/s, enough to fling the uncontrolled gantry.
  Move the arm to a well-conditioned pose such as `init` with
  `arm_joint_controller` before starting the Cartesian controller.

* **In the kinematic model, the joint velocities Gazebo reports are not the
  velocities of the joints.** `SetPosition()` moves a joint without setting its
  velocity, so what `GetVelocity()` returns is unrelated to the motion: an
  `elbow_joint` moving at 0.1424 rad/s reported 0.00022 rad/s. This affects
  `/joint_states` velocities and the twist in the original controller's
  `ee_state`; do not use either as feedback. The joint-space compensation reads
  positions only.

* **Parallel builds used to fail** with
  `mission_mode/mode_switch.h: No such file or directory`. The four executables in
  `sim_general_planning` now declare
  `add_dependencies(... ${catkin_EXPORTED_TARGETS})`, so message generation runs
  first. If you add a node that includes a generated header, do the same.

* **`warehouse_ros_mongo` is disabled.** The warehouse launch files in
  `sim_moveit_config` reference it, but the dependency is commented out in
  `package.xml` because it does not build out of the box.

---

## 7. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `ERROR: expected Ubuntu 20.04 (focal)` | ROS Noetic has no packages for your release. Use 20.04. |
| apt hangs for minutes per command | IPv6 mirror resolution. Phase 1 writes the IPv4 pin for you. |
| `ROS_DISTRO: unbound variable` while sourcing | `set -u` plus ROS's own profile scripts. Phase 2 lifts `nounset` around the `source` call. |
| `catkin_make` fails creating symlinks | You are building inside a VMware/VirtualBox shared folder. Let phase 2 copy the sources to `$HOME` instead. |
| Gripper fingers do not follow the driven knuckle | The mimic plugin alias is missing. Re-run phase 2 and look for `mimic plugin alias:` in its output. |
| `Could not find the planner configuration 'pilz...'` | `ros-noetic-pilz-industrial-motion-planner` is not installed (phase 1, step 4). |
| MoveIt plans but the robot does not move | Something else is holding the arm joints, or `arm_joint_controller` was stopped. Check `rosrun controller_manager controller_manager list`. |

---

## 8. Repository conventions

* **LF line endings everywhere.** The checkout is routinely used from Windows and
  Linux at the same time (shared folder, WSL, network mount), so `.gitattributes`
  forces `eol=lf` regardless of `core.autocrlf`. `*.stl`, `*.png` and `*.jpg` are
  binary; `*.dae` stays text.
* **Commit in the original checkout**, not in `$WS/src/ur5e_simulation` — that copy
  is a build snapshot without a `.git`.

---

## 9. Credits

Upstream project by Archer Wang (archer7wang@outlook.com) —
<https://github.com/wangarcher/ur5e_simulation>. This fork adds the scripted
Ubuntu 20.04 / ROS Noetic setup, the Python 3 and parallel-build fixes, and this
documentation.
