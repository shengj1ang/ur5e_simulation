# UR5e 末端抗扰仿真待办

> 文中的控制器代码和参数已从 `sim_control/` 移除，最后保留在提交 `ac56323`，复现请切到该提交。

原任务已完成 Gazebo 龙门平移扰动下的世界系末端定点保持。默认使用指令模型和分轴动力学位置补偿。测量前馈与 Y 向权重已做针对性复验，余下各项可在工况扩展或误差指标收紧时再做。 [验收报告](../inertial_feedforward_report.html#final-recheck) · [文献与全文](README.md)

## 已有证据

当前默认配置用世界系 PID、运动学前馈和分轴动力学位置补偿。VM 上用相同扰动种子重新运行了两个姿态、三个平移轴、20 和 30 mm 共 12 个工况。每个工况有五组前馈开关配对。10 个工况的三维位移 RMS 降低 4.96% 至 45.10%，`init` Y 向两个幅值的均值升高 1.75% 和 2.26%，配对 95% 区间均跨零。复测沿用原验收波形种子，比较的是相同激励下的可重复性。 [复测逐段数据](../experiments/inertia_mapping_200hz/final-per-axis-recheck-trials.csv) · [控制器模型](../../sim_control/sim_cartesian_velocity_control/src/cartesian_velocity_controller.cpp#L698) · [当前参数](../../sim_control/sim_pid_control/config/sim_vel_controller.yaml#L57)

同一批数据中的 30 mm、8 Hz 沿扰动轴传递率，`init` Y 由 36.65% 升至 37.23%，取料起始 Y 由 20.44% 降至 12.18%。第一个变化很小。后续权重对照使用一批新波形，并增加了一个中间姿态。三个姿态共用这批新波形。静态模型中，`init` Y 的惯性项和等效重力项也近乎相消。闭环频响有助于进一步区分模型净力矩、位置伺服和采样相位各自的影响。 [现有权重试验](../inertial_feedforward_report.html#per-axis-weights) · [模型灵敏度讨论](../inertial_feedforward_report.html#discussion)

报告的加速度来源试验已经对比过指令、修正指令和基座速度求导。早期试验在有指令的工况下未检出三种输入的末端误差差异。后续复验将扰动指令与测量前馈输入分开，检验惯性支路只读基座测量时的收益。 [加速度来源逐段试验](../experiments/inertia_mapping_200hz/acceleration-source-trials.csv) · [现有速度求导实现](../experiments/inertia_mapping_200hz/acceleration_sources.py#L15)

## 前两项复验

200 Hz Gazebo 对照中，速度求导和模型级连杆加速度都降低了取料起始姿态的多频误差。连杆加速度比默认指令模型进一步降低 15.6% 的三维位移 RMS，脉冲下两者的差值区间跨零。Y 向符号对照覆盖了两个原姿态和一个中间姿态，支持保留当前全局默认值。若考虑让测量前馈替代默认输入，优先用另一个姿态和留出的波形种子做配对验证。 [115 段复验与数据](../experiments/inertia_mapping_200hz/sensor_gain_followup/README.md)

## 每项的取舍方法

- **基线固定。** 以当前默认控制器为性能基线，同时保留关闭惯性前馈的对照。保持外环 PID、扰动、初始姿态和采样条件一致，每次只改一个因素。仿真真值独立记录，纯传感器组的控制器只读带时间戳的模拟量。
- **先筛选再复验。** 用现有两个姿态和 20、30 mm 先筛选，沿用五组换序配对。候选有收益后，再用新种子和未参与调参的姿态复验。比较不同扰动幅值时，以幅值各自的配对结果为单位。
- **明确实际收益。** 以相对于世界系目标的三维位移 RMS 为主指标，同时记录最大位置误差、转角 RMS 和峰值。短脉冲另报回稳时间，所有工况记录关节限速、力矩饱和、补偿有效比例和控制周期。通过相同配置的重复试验估计波动，试验前确定能接受的最小改善和最差工况退化量。若收益与波动同量级，或某个关键工况的退化超出预设范围，就保留原配置并跳过该候选。
- **最终验证覆盖输入和模型误差。** 用未见波形、相位独立的双轴及三轴扰动、非周期脉冲复验保留项，再逐项对被控对象施加负载或质心偏差、关节阻尼变化、传感器噪声、延迟和丢样。控制器使用名义模型。优先看最差工况，然后再看典型工况的 RMS 改善。

## 已完成对照与可选试验

### 1. 让惯性前馈使用实测基座加速度

- [x] 在取料起始姿态 Y 向 30 mm 扰动下，对照指令模型、基座速度求导、Gazebo 模型级连杆加速度和关闭惯性前馈。测量支路取用仿真运动数据，实际 IMU 噪声、丢样和延迟仍待验证。 [测量复验](../experiments/inertia_mapping_200hz/sensor_gain_followup/README.md#基座测量能否恢复前馈收益) · [Solà 全文](Sola-2017-Error-State-Kalman-Filter.pdf)
- [ ] 如需覆盖基座外力，给基座连杆独立施力，核对它确实引起基座运动，并做同波形开关对照。若优先评估默认输入替换，先用留出种子和新姿态验证已知运动下的测量性能。

### 2. 找到适合不同姿态和频带的补偿量

- [x] 在 `init`、取料起始和两者间关节插值 20% 的姿态，对照零权重、±0.75 和投影开关。正权重的收益只在本次测试的 `init` 姿态出现。 [权重复验](../experiments/inertia_mapping_200hz/sensor_gain_followup/README.md#y-向增益是否可以按姿态调整)
- [ ] 分别测量基座扰动到末端误差的闭环频响和小幅独立补偿输入到末端误差的闭环频响。对多轴辨识使用可区分的输入激励，记录三维平移和三维小角误差。在线性近似可用的工况，用 `e(jω) ≈ H_d(jω)d(jω) + H_u(jω)u(jω)` 判断当前补偿在何处减小总误差。 [Dirkx 全文](Dirkx-2020-Multivariable-FRF-Identification.pdf) · [Pintelon 全文](Pintelon-2020-Best-Linear-Approximation-in-Feedback.pdf)
- [ ] 从最简单的候选开始。若收益只随姿态变化，试少数姿态点的连续增益调度，并在证据较弱的区域平滑减小补偿。若频率和相位也影响结果，再试低阶、因果、带限的补偿滤波器。只有交叉轴误差仍占显著比例才增加跨轴项。若联合拟合位移和转角，用任务各自允许的误差归一化。用留出的姿态、扰动方向和波形验证，再按共同指标决定是否保留。 [Mae 全文](Mae-2025-Sampled-Data-MIMO-Feedforward.pdf)

### 3. 把旋转基座与运动跟踪纳入试验

- [ ] 利用现有 `r_joint` 先测纯偏航，再测偏航和平移叠加。先比较世界系运动学补偿，再叠加移动基座逆动力学。将加速度的参考点统一到机械臂根部，处理角加速度、向心项和基座转动与关节运动的耦合。用零角速度和零角加速度恢复平移结果，验证坐标系、符号和力矩量级。 [龙门偏航关节](../../sim/sim_description/urdf/xacro/main.xacro#L254) · [From 全文](From-2011-Seaborne-Manipulators.pdf)
- [ ] 从定点依次扩到低速直线和圆形世界系轨迹，在加速度层区分目标加速度、基座运动和机械臂自身运动。只有偏航或轨迹跟踪有稳定收益，才把新增模型保留在相应工况。对可预测的龙门动作，可额外比较短时预见补偿，未知脉冲继续只用即时测量。 [Woolfrey 论文第 4 章](Woolfrey-2020-Moving-Platform-Manipulators-Thesis.pdf)

### 4. 用力矩接口做对照

- [ ] 如果频响显示位置伺服带来的误差仍突出，在独立仿真启动配置里比较现有的力矩到关节位置补偿与直接加到关节驱动力矩的补偿。让两组尽量共享反馈律、关节限位、力矩上限和采样周期，记录实际施加力矩及饱和时间。若直接扭矩有独立收益，再考虑以任务空间逆动力学和约束二次规划统一跟踪与限幅。 [Gazebo Noetic 关节接口](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/noetic-devel/gazebo_ros_control/src/default_robot_hw_sim.cpp) · [Meng 预印本](Meng-2026-Ship-Borne-Manipulator-TSID-Preprint.pdf) · [Khatib 全文](Khatib-1987-Operational-Space-Formulation.pdf)

### 5. 单独评估工具端外力恢复

- [ ] 用独立的 Gazebo 扰动在末端连杆施加短时力、力矩脉冲。基座惯性和工具端外力分别注入，再做叠加。比较当前反馈与增加关节扰动观测器后的恢复，记录估计外力对应的关节扰动力矩、末端峰值和回稳时间。观测器使用实际关节状态与施加力矩，并扣除已经建模的基座作用。若加入后降低了峰值或回稳时间，且静止噪声和原基座扰动工况保持在允许范围内，再保留该支路。 [Gazebo 外力接口](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/noetic-devel/gazebo_msgs/srv/ApplyBodyWrench.srv) · [Chen 全文](Chen-2000-Robotic-Manipulator-Disturbance-Observer.pdf)
