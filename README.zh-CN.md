# ur5e_simulation

[English](README.md) · **简体中文**

UR5e 机械臂 + Robotiq 85 夹爪 + 四自由度龙门底座的 Gazebo 仿真，配套 MoveIt
配置，并提供三种驱动机械臂的方式：

| 方式 | 所在包 | 原理 |
|---|---|---|
| 关节轨迹 | `sim_moveit_config` | 标准 `JointTrajectoryController`，由 MoveIt 下发轨迹。 |
| 笛卡尔导纳控制 | `sim_admittance_control` | 用质量-阻尼-弹簧模型把末端拉向目标位姿，并把 IMU 测到的加速度作为扰动输入，输出笛卡尔速度。**不响应外力**（见 4.3）。 |
| 笛卡尔 PID 控制 | `sim_pid_control` | 前馈 + 反馈的位姿跟踪（`K_p`/`K_i`/`K_d` 加上 `N_p`/`N_d` 前馈项）。 |

两个笛卡尔控制器都是**普通节点**，它们并不直接和 Gazebo 打交道：节点只发布笛卡尔
速度（twist），由 `sim_cartesian_velocity_control` 里的自定义 `ros_control`
插件用 KDL 解算成关节运动。

```
     导纳 / PID 节点  --command_cart_vel-->  CartesianVelocityControllerSim  -->  Gazebo
          ^                                   (KDL，ros_control 插件)
          |                                                |
          +----------------------  ee_state  --------------+
```

在真实硬件上，这个插件申请的是 `VelocityJointInterface`
（`CartesianVelocityController`）；而 Gazebo 这边没有速度接口，所以 `...Sim`
变体把速度积分后用 `PositionJointInterface` 下发。这就是为什么所有仿真配置里用的
都是 `sim_cartesian_velocity_controller_sim`。

> ### ⚠️ 底层代码不要随便重构
>
> `sim_control/` 是上游原版（提交 `fe0886c`），2026-12-28 已逐字节还原。
>
> * **不要重构、迁移或“顺手优化”这个目录**，包括控制器插件、PID、导纳控制及其配置。
> * **新功能放在上层**：写成独立的包或节点，通过已有话题和标准控制器接入，做法见
>   [§4.4](#44-关节空间补偿)。
> * **确实要改底层时**，先说明改哪些文件、为什么上层做不到，得到同意后再改，并且只做
>   最小改动。
>
> 之前的重构把惯性前馈、动力学模型和学习残差写进了控制器插件，改了 30 个文件、5000 多行，
> 而且前馈只在仿真控制器里生效，用不到真机上。那一版代码保留在提交 `ac56323`，
> `docs/` 里依赖它的实验脚本需要先检出那个提交才能运行，已有的实验数据不受影响。

---

## 1. 已验证的环境

以下环境在 VMware 虚拟机里完整装过、跑通过：

| | |
|---|---|
| 操作系统 | Ubuntu 20.04 LTS (focal) |
| ROS | Noetic |
| 仿真器 | Gazebo 11 |
| 规划 | MoveIt 1.1（`ros-noetic-moveit`） |
| 图形 | VMware SVGA，软件 GL（`SVGA_VGPU10=0`） |

**是否必须用 20.04？** 走脚本这条路的话，是的。ROS Noetic 只为 focal 提供二进制
包，所以 `setup/01_install_ros_and_deps.sh` 在别的发行版上会直接拒绝执行。原始
README 里还提到过 Ubuntu 18.04 + Melodic，但这套脚本不覆盖那个组合，这边也没有
测过。仓库里还留着一些 Melodic 时代的痕迹——根目录的 `CMakeLists.txt` 是 catkin
的 toplevel 软链，指向的还是 `/opt/ros/melodic`——不过编译并不会用到它，catkin
是通过各个包的 `package.xml` 来发现包的。

---

## 2. 仓库结构

```
sim/
  sim_bringup        启动整个场景的 launch 文件（以及辅助脚本）
  sim_description    机器人的 URDF/xacro、网格模型、RViz 配置
  sim_gazebo         Gazebo 世界文件（one_brick、example、puzzle）
sim_control/
  sim_cartesian_velocity_control  ros_control 插件：笛卡尔速度 -> 关节（KDL）
  sim_admittance_control          导纳控制节点 + 参数
  sim_pid_control                 笛卡尔 PID 控制节点 + 增益
  sim_general_control             伺服/遥操作配置（rqt、spacenav）
sim_joint_compensation/           关节空间的基座运动补偿，学习方法从这里接入（见 4.4）
sim_velocity_guard/               笛卡尔速度指令的超时、限速和关节限位保护（见 4.6）
sim_planning/
  sim_moveit_config     MoveIt 配置：SRDF、运动学、控制器列表、move_group
  sim_general_planning  MoveIt 演示节点（general_arm_planning、x_arm_planning、
                        twelve_monkeys、hex_love）
  mission_mode          mode_switch.srv，被上面几个规划节点共用
setup/
  01_install_ros_and_deps.sh  第一阶段：apt 安装（需要 root）
  02_build_workspace.sh       第二阶段：建工作空间并编译（不需要 root）
docs/                         README 里用到的图片
```

机器人模型是一台 UR5e 配 Robotiq 85 夹爪，装在带 `x_joint`、`y_joint`、`z_joint`、
`r_joint` 的龙门上。龙门这几个关节用的是速度接口，原本由 `machine_tool_control`
包驱动，而这个包**不在**本仓库里——见 [§6](#6-已知问题)。

---

## 3. 快速开始

两个脚本，按顺序跑。脚本是幂等的：重复执行是安全的，只会补做还缺的那部分。

```bash
git clone https://github.com/shengj1ang/ur5e_simulation.git
cd ur5e_simulation
sudo bash setup/01_install_ros_and_deps.sh     # 约 2.5 GB 下载，15-40 分钟
bash setup/02_build_workspace.sh               # 不要加 sudo
```

然后**新开一个终端**（第二阶段会把环境写进 `~/.bashrc`），执行：

```bash
roslaunch sim_bringup with_moveit_new.launch
```

Gazebo 和 RViz 会起来，机器人以模型名 `sim` 生成在一块水泥砖旁边，
`arm_joint_controller` 和 `gripper_controller` 处于 running 状态。在 RViz 里拖动
交互标记，点 **Plan & Execute** 就能规划执行。

第一阶段的完整日志留在 `/var/log/ur5e_apt_install.log`。

### 第一阶段 — `sudo bash setup/01_install_ros_and_deps.sh`

1. 先检查 `lsb_release -cs`，不是 `focal` 就直接退出。
2. 把 apt 钉在 IPv4（`/etc/apt/apt.conf.d/99force-ipv4`）。很多虚拟机的 DNS 会给
   Ubuntu/ROS 镜像返回一个无效的 AAAA 记录，导致每次 apt 都要卡几分钟才回落到
   IPv4。如果你的网络原生支持 IPv6，删掉这个文件即可。
3. 安装基础编译工具，用独立 keyring 添加 ROS 软件源（focal 上 `apt-key` 已废弃，
   所以改用 `signed-by=`），然后安装 `ros-noetic-desktop-full`——2.5 GB 主要就是
   这一步（含 Gazebo 11 和 RViz）。
4. 安装本项目自己的依赖，这些是逐条从各个 `package.xml` 里对出来的：`moveit`、
   `moveit_visual_tools`、`pilz_industrial_motion_planner`、
   `ros-control` / `ros-controllers`、`gazebo-ros-control`、`control_toolbox`、
   `kdl_parser`、`kdl_conversions`、`joint_state_publisher_gui`、`pcl_ros`、
   `pcl_conversions`、`soem`、`rqt_gui`、`rqt_joint_trajectory_controller`，以及
   `catkin_tools` / `rosdep` / `wstool`。
5. `rosdep init`。

### 第二阶段 — `bash setup/02_build_workspace.sh`

1. 以普通用户身份执行 `rosdep update`。这一步失败不致命，`catkin_make` 并不需要它。
2. 创建 `~/ur5e_sim_ws/src` 并执行 `catkin_init_workspace`。想换位置就用
   `WS=~/别的路径 bash setup/02_build_workspace.sh`。
3. 把当前这份代码**复制**到 `$WS/src/ur5e_simulation`（用 rsync，排除 `.git`、
   `build`、`devel`），并清掉 `*.sh`/`*.py` 里的 CR 字符。
   为什么要复制：`catkin_make` 必须在 `src/` 里建软链，而 VMware / VirtualBox 的
   共享文件夹（`vmhgfs`、`vboxsf`）完全不支持软链，所以直接在共享目录里编译是不
   可能成功的。如果这份代码本来就在工作空间里，就不会复制。
   **提交代码请在原始 checkout 里做，不要在副本里做**——副本故意不带 `.git`。
4. 把 Gazebo 的 mimic joint 插件克隆进工作空间：
   [`roboticsgroup_upatras_gazebo_plugins`](https://github.com/roboticsgroup/roboticsgroup_upatras_gazebo_plugins)。
   这是还在维护的那个 fork；旧 README 里提到的那个插件在 Gazebo 11 上编不过。现在
   也不再往 `/usr/lib` 里拷 .so 了——它就是工作空间里一个普通包。
5. `rosdep check`（只是提示性输出），然后 `catkin_make -j$(nproc)`。
6. 在 `devel/lib` 里把 `libroboticsgroup_gazebo_mimic_joint_plugin.so` 软链到
   `libroboticsgroup_upatras_gazebo_mimic_joint_plugin.so`，因为
   `robotiq_85_gripper.transmission.xacro` 里引用的还是旧文件名。没有这个软链，
   夹爪的 mimic 关节不会跟动。
7. 往 `~/.bashrc` 里追加一段环境配置（只追加一次）：

   ```bash
   source /opt/ros/noetic/setup.bash
   source ~/ur5e_sim_ws/devel/setup.bash
   export SVGA_VGPU10=0     # 不加这句，VMware 的 GL 驱动会让 Gazebo 11 崩溃
   ```

改完源码后重跑第二阶段即可：它会重新同步并增量编译。

**接下来怎么改代码**：见 [docs/WORKFLOW.zh-CN.md](docs/WORKFLOW.zh-CN.md)——讲清楚了
Windows 与虚拟机这两边的关系、哪些改动要重新编译哪些不用、常见改动（增益、场景、预设
姿态、新增节点）的具体做法、怎么手动指挥机械臂，以及出问题时怎么自己查。

---

## 4. 运行

以下命令都假设已经 `source ~/ur5e_sim_ws/devel/setup.bash`（`.bashrc` 里那段已经
帮你做了）。

### 4.1 启动仿真

```bash
# Gazebo + MoveIt + RViz + 轨迹控制器（主入口）
roslaunch sim_bringup with_moveit_new.launch

# 同上，但场景是 example.world，并且会加载笛卡尔速度控制器
roslaunch sim_bringup with_admittance.launch

# 只开一个世界，不加载机器人也不加载控制器——验证 GL / Gazebo 最快的办法
roslaunch sim_bringup gazebo_test.launch
roslaunch sim_bringup gazebo_test.launch world:=$(rospack find sim_gazebo)/world/example.world
```

`with_moveit_new.launch` 起来之后的控制器：

| 控制器 | 状态 | 类型 |
|---|---|---|
| `joint_state_controller` | running | `joint_state_controller/JointStateController` |
| `arm_joint_controller` | running | `position_controllers/JointTrajectoryController`，6 个臂关节 |
| `gripper_controller` | running | `position_controllers/JointTrajectoryController` |
| `joint_group_position_controller` | 已加载，未启动 | `position_controllers/JointGroupPositionController` |

想单独试某个关节，最快的办法是
`rosrun rqt_joint_trajectory_controller rqt_joint_trajectory_controller`。

### 4.2 MoveIt 规划演示

这些都是在 `with_moveit_new.launch` 已经跑起来的基础上再启动：

```bash
roslaunch sim_general_planning x_arm_planning.launch       # 抓取-放置状态机
roslaunch sim_general_planning general_arm_planning.launch # 平衡点跟随节点
roslaunch sim_general_planning twelve_monkeys.launch       # 在大量物体位姿中找操作路径
roslaunch sim_general_planning hex_love.launch             # 上面那件事的 k-means 版本
```

SRDF 里定义了 `manipulator` 和 `endeffector` 两个组，预设姿态有 `init`、`home1`、
`back`、`finale`、`1st_reco_start`、`2nd_reco_start`，夹爪有 `open`/`close`。

这几个节点各自真正需要什么：

* `x_arm_planning` 会用 MoveIt 的预设姿态走完 预抓取 → 抓取 → 预放置 → 放置 整套
  流程，但抓取位姿来自 `/object_visual_odometry` 话题和一次
  `mission_mode/mode_switch` 服务调用。本仓库里没有任何东西发布那个话题（它原本来自
  一个视觉节点），所以单独跑它只会走到 `1st_reco_start`、把夹爪打开，然后一直等。
* `general_arm_planning` 跟随一个平衡点位姿，并且会自己在 `arm_joint_controller`
  和 `sim_cartesian_velocity_controller_sim` 之间切换。它从
  `/sim_cartesian_velocity_controller_sim/ee_state` 读臂的状态；要换成别的话题
  （真机上的控制器没有 `_sim` 后缀），用 `arm_state_topic` 参数指定。它还需要
  `/base_pose_ground_truth`，这个话题由挂在 `base_link` 上的 p3d 插件发布，确实有数据——
  龙门没有控制器，所以那个位姿是在漂，而不是不动（见第 6 节）。
* `twelve_monkeys` 和 `hex_love` 是自包含的：它们只往 RViz 发
  `nav_msgs/Path` 和 marker，完全不需要控制器。

### 4.3 笛卡尔控制

下面这些都会加载 `sim_cartesian_velocity_controller_sim` 并启动对应的控制节点：

```bash
roslaunch sim_general_planning unity.launch   # PID 控制 + 规划节点
roslaunch sim_general_planning adm.launch     # 导纳控制 + 规划节点

# 或者在已经起好的仿真之上，只跑控制器：
roslaunch sim_pid_control pid_controller.launch
roslaunch sim_admittance_control admittance_controller.launch
```

有两点需要注意：

* 这些 launch 用的是 `controller_manager load`，也就是**只加载、不启动**。要手动
  启动：

  ```bash
  rosrun controller_manager controller_manager list
  rosrun controller_manager controller_manager start sim_cartesian_velocity_controller_sim
  ```

* `arm_joint_controller` 和 `sim_cartesian_velocity_controller_sim` 申请的是同样
  那 6 个关节，所以同一时间只能有一个在跑。如果上面的 start 被拒绝，先把轨迹控制器
  停掉——注意这期间 MoveIt 的执行功能会失效，等你切回来才恢复：

  ```bash
  rosrun controller_manager controller_manager stop arm_joint_controller
  ```

  `roslaunch sim_bringup init_pose_start_controllers.launch` 会把这两步一起做掉：
  本意是先把臂摆到 `sim_bringup/config/initial_pose.yaml` 里的姿态，再从
  `arm_joint_controller` 切到笛卡尔控制器。

相关话题：

| 话题 | 方向 | 含义 |
|---|---|---|
| `/sim_cartesian_velocity_controller_sim/command_cart_vel` | 输入 | 末端速度指令 |
| `/sim_cartesian_velocity_controller_sim/ee_state` | 输出 | 末端当前状态 |
| `/imu2` | 输入 | 导纳控制用的加速度 |
| `/ft_sensor/data` | 输入 | 外部力/力矩。导纳节点会读取，但没有用于计算 |

插件使用的运动链是 `base_link` → `ee_link`，频率 125 Hz（见各控制包里的
`sim_vel_controller.yaml`）。

**原版控制器的使用限制：**

* 只能在 `joint_pid_gains:=false`（bringup 的默认值）下使用。仿真版每个周期都从实测位置
  重新积分，没有自己的设定点。关节带伺服时，即使 PID 节点在运行，机械臂也会塌下去：实测
  末端偏离 60 mm 以上。
* 默认模式下也要让 PID 或导纳节点保持运行。没有节点发指令时，末端实测以约 8.5 mm/s 下沉。
* 真机版 `CartesianVelocityController` **没有指令超时，也不检查关节限位**：上位节点退出或
  断网后，机械臂会按最后一条速度指令一直运动。用它时必须串上 [§4.6](#46-安全限制) 的保护
  节点，并设好 UR 控制柜的安全限制。
* **导纳控制不响应外力。** 节点订阅了 `/ft_sensor/data`，但计算加速度时只用了位姿误差、阻尼和
  `/imu2` 的加速度。实测加 50 N，末端没有任何反应。它能保持位姿、跟随 `/now_equilibrium`
  （`frame_id` 要写 `adm`），稳态偏差约 5 mm。
* IK 不带阻尼，不要在奇异位形附近启动，包括 bringup 刚起来时的完全伸直位姿。

### 4.4 关节空间补偿

`sim_joint_compensation` 在基座晃动时让末端在世界系里保持不动。它是一个 50 Hz 的上层节点：
读基座里程计和关节角，算出关节目标，以 `JointTrajectory` 发给现成的轨迹控制器。它不改
控制器，也不经过笛卡尔速度控制器。

```
基座里程计 ─┐
关节角 ─────┴─> 预测器 ─> 每周期一步逆运动学 + 关节残差 ─> 轨迹控制器 ─> 机械臂
```

用法（先启动 bringup，并把机械臂开到 `init` 之类条件良好的位姿）：

```bash
roslaunch sim_joint_compensation joint_compensation.launch
rosservice call /joint_compensator/enable "data: true"    # 以当前末端位姿为目标
rosservice call /joint_compensator/enable "data: false"
```

| 话题（`/joint_compensator/` 下） | 内容 |
|---|---|
| `status` | `enabled`、`disabled` 或 `fault: 原因` |
| `nominal`、`residual` | 运动学给出的关节目标、学习方法加上去的关节残差 |

**接入学习方法。** 在 `predictors.py` 里继承 `Predictor`，实现 `step(history, lead)`，再加入
`PREDICTORS`，用 `predictor:=名字` 选用。预测器可以返回两样东西：基座在 `lead` 秒后的位姿
变化，以及关节残差（限幅 ±0.025 rad）。它接触不到 ROS 和控制器，输出无效时自动退回外推。
目前有两个：`extrapolate`（假设基座速度不变，默认）和 `base_forward`（之前训练的 Y 向基座
前向模型，其余方向用外推）。还没有训练过关节残差模型。

**保护。** 基座或关节数据超过 0.06 s 没更新、跟踪误差过大或关节目标超限时停止补偿，机械臂
停在最后的目标上，需要重新 enable 才会恢复。

**仿真结果。** 末端在世界系的位置误差，RMS，mm：

| 扰动（Y 向，8 s） | 锁住关节 | 原版 PID | `extrapolate` | `base_forward` |
|---|---|---|---|---|
| 1 Hz | 22.1 | 17.2 | 0.65（0.50–0.92） | 0.67（0.39–0.92） |
| 3 Hz | 7.4 | 4.1 | 1.26（0.99–1.59） | 0.90（0.74–1.20） |
| 混合频率 | 14.4 | 11.0 | 0.60（0.58–0.62） | 0.58（0.51–0.68） |

后两列用 `lead_s` 0.02，是 3 次的平均值（括号里是最小和最大）；前两列只测了一次。原版 PID
只能在运动学关节上测，其余三列在伺服关节上测，所以它和后两列不是严格的同条件对比；
`extrapolate` 在运动学关节上单次测得 1.02 / 1.32 / 0.80。

* 学习的基座模型目前没有明确优势：两列的范围互相重叠，3 Hz 上可能略好，3 次还不够下结论。
* **`lead_s` 不能随意加大。** 机械臂的反作用会推动基座，预测得越远放大得越厉害。伺服关节上
  没有任何扰动时，`extrapolate` 在 0.03 稳定、0.05 自激振荡；`base_forward` 在 0.02 稳定、
  0.03 就振荡。
* 1 Hz 扰动中强行杀掉节点，机械臂停在最后的目标上，没有继续运动。

复现（`sim_test.launch` 启动无界面的 Gazebo）：

```bash
roslaunch sim_joint_compensation sim_test.launch
rosrun sim_joint_compensation evaluate_hold.py /tmp/hold --methods locked,extrapolate:0.02,base_forward:0.02
```

**真机还没有测过。** `real:=true` 会加载 `config/real.yaml`，并改用 `ur_robot_driver` 的
`/scaled_pos_joint_traj_controller`。`lead_s` 从 0 开始，在基座静止时小步增加，远离振荡就停；
还要用 `base_odom:=` 指定基座里程计话题，并确认 `base_twist_frame` 与它一致。

### 4.5 参数在哪里调

| 文件 | 内容 |
|---|---|
| `sim_control/sim_pid_control/config/pid_params.yaml` | `K_p`/`K_i`/`K_d`、前馈 `N_p`/`N_d`、`workspace_limits`、`arm_max_vel`，1 kHz 控制周期 |
| `sim_control/sim_admittance_control/config/admittance_params.yaml` | `mass_arm`、`damping_arm`、`stiffness_arm`、`equilibrium_point_spring`、`workspace_limits` |
| `sim_planning/sim_moveit_config/config/sim_trajectory_control.yaml` | 轨迹控制器的容差和发布频率 |
| `sim/sim_bringup/config/initial_pose.yaml` | 初始位姿辅助脚本用的关节值 |
| `sim_control/*/config/sim_vel_controller.yaml` | 笛卡尔控制器的运动链和状态发布频率 |
| `sim_joint_compensation/config/sim.yaml`、`real.yaml` | 关节空间补偿的提前量、限幅和保护阈值（见 4.4） |
| `sim_velocity_guard/config/sim.yaml`、`real.yaml` | 笛卡尔速度指令的超时、限速和关节限位（见 4.6） |
| `sim/sim_bringup/config/gazebo_joint_pid_gains.yaml` | gazebo_ros_control 的逐关节 PID 增益，也就是机械臂有多硬（见第 6 节） |
| `sim/sim_bringup/config/gantry_velocity_controller.yaml` | 龙门四轴唯一的控制器，用来注入基座扰动（见 4.4） |

所有增益矩阵都是 6×6，按行优先展平成一个一维列表写的。

有一个旋钮不在 YAML 里而在 launch 文件里：`with_moveit_new.launch` 的
`base_pose_update_rate`（默认 200.0）决定挂在 `base_link` 上的 p3d 插件以多快的频率
发布 `/base_pose_ground_truth`。它是 xacro 参数，在模型生成时生效，所以改它要重启整个
bringup，光重启控制器不够。

### 4.6 安全限制

> **下面都是软件保护，不是安全功能，不能代替 UR 控制柜的安全设置和急停。真机上还没有测过。**

**笛卡尔速度控制（PID、导纳）** 用 `sim_velocity_guard` 保护。它是串在控制节点和原版控制器
之间的独立节点，不改 `sim_control/`：

```bash
roslaunch sim_velocity_guard velocity_guard.launch          # 真机加 real:=true
roslaunch sim_pid_control pid_controller.launch CMD_TOPIC_ARM:=/velocity_guard/command
# 启动笛卡尔速度控制器后：
rosservice call /velocity_guard/enable "data: true"
```

导纳控制的 `admittance_controller.launch` 用同一个 `CMD_TOPIC_ARM` 参数。**不加这个参数，
指令会直接发给控制器，保护不起作用。** 使能之前只发零速度，状态在 `/velocity_guard/status`。

| 限制 | 仿真 | 真机 | 触发后 |
|---|---|---|---|
| 指令超时 | 0.1 s | 0.1 s | 停止 |
| 关节状态超时 | 0.1 s | 0.1 s | 停止 |
| 指令含 NaN 或无穷大 | — | — | 停止 |
| 关节超出限位 | ±3.0 rad | ±3.0 rad | 停止（接近限位时先减速） |
| 末端线速度 | 1.0 m/s | 0.25 m/s | 整体按比例减小，方向不变 |
| 末端角速度 | 2.0 rad/s | 0.5 rad/s | 同上 |
| 关节速度（含奇异位形附近） | 3.0 rad/s | 0.5 rad/s | 同上 |

“停止”是先发零速度，再切到轨迹控制器保持位置（真机上是 `scaled_pos_joint_traj_controller`，
要事先加载好）。停止后不会自动恢复：先把控制器切回笛卡尔速度控制器，再重新使能。如果关节
已经超限，先用轨迹控制器把它移回限位以内。数值在 `sim_velocity_guard/config/` 里改，真机的
关节限位要按现场空间收窄。

仿真实测，末端以 80 mm/s 运动时：

| 情况 | 结果 |
|---|---|
| 指令中断，没有保护 | 3 秒走了 250 mm，仍在运动 |
| 指令中断，有保护 | 约 0.2 秒停下，走了 9 mm；指令恢复后也不会自己再动 |
| 保护节点自己被强行杀掉 | roslaunch 自动重启它，0.77 秒后停住，走了 63 mm |
| 关节限位收窄到 ±0.08 rad，朝限位运动 | 停在 0.080 rad |

原版 PID 串上保护后跟踪误差基本不变（各两次平均，RMS）：1 Hz 扰动 18.2 → 18.8 mm，混合扰动
12.6 → 11.3 mm。

**剩余风险：** 保护节点自己崩溃后，到 roslaunch 把它重启之前约有 1 秒没有保护，机械臂会按
最后的速度继续走，真机限速下最多约 25 cm。要消除这段空档，只能在原版控制器里加超时，
那属于改底层。

**关节空间补偿（§4.4）** 自带数据超时、关节限位、限速和跟踪误差检查，发的是位置目标，节点
崩溃后机械臂停住，不需要这个保护节点。

**上真机前，在 UR 示教器的安全设置里至少确认：** 关节位置和关节速度限制、TCP 速度和力限制、
安全平面（把工作区围起来），以及急停可用。控制柜的限位要比 `real.yaml` 里的更宽，这样平时由
软件先停，控制柜作为最后一道保护。

---

## 5. 其他演示

### twelve_monkeys

在一大堆物体位姿中找一条还算合理的操作路径：

1. 假设有一个以起点位姿和终点位姿为焦点的椭圆。
2. 取最近的 k 个物体位姿。
3. 按到起点和终点的距离排序。
4. 完成。

蓝点：物体位姿 · 粉色箭头：操作位姿 · 绿色：操作路径。

![result](docs/img.png)

### hex_love

同一个问题，换成 k-means 来做。

![result](docs/hex_love.png)

---

## 6. 已知问题

* **`machine_tool_control` 不在本仓库里。** `with_moveit_new.launch` 原来会无条件
  include 它，结果在干净的 checkout 里启动会直接报 `resource not found`。现在这个
  include 改成了可选项：

  ```bash
  roslaunch sim_bringup with_moveit_new.launch use_machine_tool:=true
  ```

  只有当这个包确实在你的工作空间里时才需要加这个参数。不加的话，龙门那几个关节
  （`x_joint`、`y_joint`、`z_joint`、`r_joint`）就没有控制器——而没有控制器的关节
  并不会待着不动：长时间开着会慢慢漂移（实测跑几个小时后 `x_joint` +1.46 m、
  `y_joint` +4.95 m、`r_joint` -9.35 rad），机械臂基座就跟着被带走。任何把底座运动
  作为前馈输入的东西（`sim_pid_control` 的 `N_p`/`N_d` 项）都会去响应这个漂移。

* **启动时刷屏的 `No p gain specified for pid`。** 只要某个关节缺
  `/gazebo_ros_control/pid_gains/...` 参数，`gazebo_ros_control` 就会打这条。它不
  致命——用 `PositionJointInterface` 时 Gazebo 是直接设置关节位置的。本仓库里的动力
  学参数被有意保留原样；想消掉这些警告，自己加一段 `pid_gains` 配置即可。

* **在 VMware/VirtualBox 下 Gazebo 一起来就挂。** 需要
  `export SVGA_VGPU10=0`（第二阶段已经写进 `~/.bashrc`）。可以用
  `glxinfo | grep "OpenGL renderer"` 看一下 GL 栈。

* **`bad interpreter: ...^M` 或者莫名其妙的 xacro 解析错误。** 说明工作区是 CRLF。
  `.gitattributes` 已经对除二进制资源以外的所有文件强制 `eol=lf`；如果你的 checkout
  比这个配置更早，用 `git rm --cached -r .` 再 `git reset --hard` 刷新一遍。第二阶段
  也会把它复制出去的那份里的 CR 清掉。

* **`puzzle.world` 依赖一个本机可能没有的模型。** 它引用了
  `model://puzzle_ball_joints`，这个模型不在仓库里，要从 Gazebo 的在线模型库下载；
  拿不到的话，世界里除了地面什么都没有，日志里会出现
  `Error Code 12 Msg: Unable to find uri[model://puzzle_ball_joints]`。
  `one_brick.world`（水泥砖）和 `example.world`（只有地面）都是开箱能加载的。

* **`/base_pose_ground_truth` 是在动的，而控制器的反馈看不见它。** `main.xacro` 里还有
  第二个 `libgazebo_ros_p3d.so` 插件挂在 `base_link` 上，所以这个话题按 `base_pose_update_rate`
  发布——现在默认 200 Hz，下面这些数测的时候是 50 Hz——内容是
  臂基座在 `world` 下的位姿和速度。实测：一次运行里 PID 节点的回调触发了 1410 次，底盘运动
  搬到末端之后约为 (0.22, 0.06, -0.07) mm/s——没有控制器的龙门在缓慢爬行，`z_joint` 在 38 秒
  里从 -0.0009 m 沉到 -0.0025 m。

  这件事要紧，是因为 `ee_state` 报的是末端在 `base_link` 下的位姿，于是反馈回路对"基座在动"
  完全无感：机械臂相对于一个本身在漂的基座保持住了位姿。`N_p` 和 `N_d` 这两个前馈项正是
  为此存在的，而且它们是活的。

  （两个 p3d 插件的 `name` 都叫 `p3d_base_controller`。两个都加载了、两个话题都在发，所以
  这只是写法问题，但重名插件不是值得照抄的东西。）

* **臂关节有两种模型，默认是运动学式的。** 默认情况下 Gazebo 直接把关节放到指令位置，
  机械臂没有动力学，外力几乎推不动它。给 bringup 传 `joint_pid_gains:=true` 会加载
  `sim_bringup/config/gazebo_joint_pid_gains.yaml`，让每个关节变成力矩受限的伺服：
  `init` 位姿上末端刚度约 2810 N/m，自重下坠 29 mm。原版笛卡尔控制器只能用前一种，
  关节空间补偿（§4.4）两种都能用。

  龙门的 effort 上限（x/y/z 为 2000，r 为 500）和臂关节 ±3.0 rad 的限位是为伺服模式设的，
  两种模式都保留。

* **bringup 里没有任何一种办法能设定机械臂的启动位姿。** 有两处尝试去设，两处都无效，
  于是机械臂每次都停在 URDF 自己的零位——完全伸直，也就是肘部奇异位形。

  `init_pose_start_controllers.launch` 调 `/gazebo/set_model_configuration`，服务返回
  `success: True`，而机械臂并没有动。实测：机械臂停在 SRDF 的 `init` 位姿，
  `initial_pose.yaml` 要求 `elbow_joint: 0.0`，跑完之后机械臂仍然在 `elbow_joint 1.5700`。
  这个脚本里真正生效的只有控制器切换那一步。

  `with_moveit_new.launch` 里 spawner 传的 `-J <关节> <值>` 同样是空操作。这一点很容易
  看漏，因为那个文件给六个臂关节要的都是 0，而机械臂本来就在 0。换个值就看得出来了：
  用 `-J shoulder_lift_joint 1.57 -J elbow_joint 1.57 -J wrist_2_joint 1.57
  -J wrist_3_joint 1.57` 启动，这几个关节实测全是 0.000。

  两者的成因相同：`gazebo_ros_control` 的 `DefaultRobotHWSim` 为 `PositionJointInterface` 的每个关节
  持有一个位置指令，并且每个周期都把它写进 Gazebo——不管有没有控制器在运行（默认没有
  配 `/gazebo_ros_control/pid_gains`，所以这个写入是运动学式的）。那个指令里存着什么，
  什么就压过任何传送。

  要摆位，只能用控制器把它开过去：给 `arm_joint_controller` 发一条轨迹，之后再切
  （见 docs/WORKFLOW.md §5）。

  `init_pose_start_controllers.launch` 同时会把臂从 MoveIt 手里拿走——这正是它的用途，
  从 `arm_joint_controller` 切到笛卡尔速度控制器——但在你切回去之前
  （`controller_manager start arm_joint_controller`），MoveIt 的执行功能是不可用的。

* **笛卡尔 IK 不带阻尼，而机械臂启动时就在奇异点上。** 原版用的是
  `KDL::ChainIkSolverVel_pinv_givens`，纯伪逆。实测从完全伸直的位形给 x 方向 0.02 m/s，
  解出的关节速度范数是 1.84 rad/s，足以把没有控制器的龙门甩出去。启动笛卡尔控制器之前，
  先用 `arm_joint_controller` 把机械臂开到 `init` 之类条件良好的位姿。

* **运动学模式下，Gazebo 报出来的关节速度不是关节的速度。** `SetPosition()` 只搬关节、
  不设置速度，`GetVelocity()` 返回的数和真实运动无关：实测 `elbow_joint` 以 0.1424 rad/s
  运动时只报 0.00022 rad/s。`/joint_states` 的速度和原版控制器 `ee_state` 的 twist 都受
  影响，不要拿它们当反馈。关节空间补偿只用位置。

* **并行编译以前会失败**，报
  `mission_mode/mode_switch.h: No such file or directory`。现在
  `sim_general_planning` 里那四个可执行目标都声明了
  `add_dependencies(... ${catkin_EXPORTED_TARGETS})`，消息生成会先跑。以后你新增的
  节点如果 include 了生成的头文件，照着加一句。

* **`warehouse_ros_mongo` 被停用了。** `sim_moveit_config` 里的 warehouse 相关 launch
  仍然引用它，但 `package.xml` 里的依赖是注释掉的，因为它开箱编不过。

---

## 7. 排错

| 现象 | 原因 / 处理 |
|---|---|
| `ERROR: expected Ubuntu 20.04 (focal)` | ROS Noetic 没有你这个发行版的包，请用 20.04。 |
| 每条 apt 命令都要卡好几分钟 | IPv6 镜像解析问题。第一阶段已经帮你写了 IPv4 钉定。 |
| source 时报 `ROS_DISTRO: unbound variable` | `set -u` 和 ROS 自己的 profile 脚本冲突。第二阶段在 `source` 前后临时关掉了 `nounset`。 |
| `catkin_make` 建软链失败 | 你在 VMware/VirtualBox 共享文件夹里编译。让第二阶段把代码复制到 `$HOME` 下再编。 |
| 夹爪手指不跟着主动关节动 | mimic 插件的软链没建上。重跑第二阶段，看输出里有没有 `mimic plugin alias:`。 |
| `Could not find the planner configuration 'pilz...'` | 没装 `ros-noetic-pilz-industrial-motion-planner`（第一阶段第 4 步）。 |
| MoveIt 规划成功但机器人不动 | 关节被别的控制器占着，或者 `arm_joint_controller` 被停掉了。用 `rosrun controller_manager controller_manager list` 看一下。 |

---

## 8. 仓库约定

* **全仓库统一 LF 换行。** 这份代码经常是 Windows 和 Linux 同时在用（共享文件夹、
  WSL、网络挂载），所以 `.gitattributes` 不管 `core.autocrlf` 怎么设都强制
  `eol=lf`。`*.stl`、`*.png`、`*.jpg` 按二进制处理；`*.dae` 仍按文本处理。
* **在原始 checkout 里提交**，不要在 `$WS/src/ur5e_simulation` 里提交——那只是一份
  用来编译的快照，没有 `.git`。

---

## 9. 致谢

上游项目作者 Archer Wang（archer7wang@outlook.com）——
<https://github.com/wangarcher/ur5e_simulation>。本 fork 增加了 Ubuntu 20.04 /
ROS Noetic 的脚本化安装、Python 3 与并行编译相关修复，以及这份文档。
