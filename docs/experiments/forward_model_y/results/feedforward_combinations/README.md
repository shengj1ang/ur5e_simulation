# Y 轴加速度模型与关节前馈的组合试验

用同一台六轴 Gazebo 装置和同一套 PID，交叉比较三项选择。

| 部分 | 比较的设置 |
| --- | --- |
| Y 轴加速度基线 | 20.61 Hz 二阶模型、带原输出滤波的显式动力学模型 |
| 残差 | 不加残差、岭回归、MLP-128、MLP-256 |
| 六关节前馈 | 原平移补偿、加入转动和倾斜重力的六轴补偿 |

二阶模型沿用上一轮 107 段训练的三个检查点。显式动力学的三种残差在相同的 107 段训练数据和 15 段验证数据上重新拟合。两种 MLP 各用 11、29、47 三个训练种子，只按验证误差选出检查点。加速度基线与关节前馈参数在闭环前冻结。六轴补偿沿用指令触发门控。

开跑前抽取两组多正弦随机种子。每一组各跑纯 Y 平移和同一 Y 波形叠加滚转、俯仰、偏航的工况。每个工况运行 16 个组合，每个组合跑一次。两种前馈各用一次独立的 Gazebo 启动。每次先通过轨迹控制器回到同一个取料姿态，切回笛卡尔控制后锁定末端的世界参考，按相同的起始时机播放指令。组内轮换顺序，逐次记录扰动前的末端误差。末端位置 RMS 用四种工况的等权均值汇总。

实验用滑台 `z_axle` 的世界系 Y 速度作为残差输入。滑台在旋转枢轴上游，其速度提供平移量，基座姿态仍用于把前馈向量变换到机械臂坐标系。这样可以分别计算平移项和旋转引起的运动。每次运行记录加速度输入和发布值、滑台与末端轨迹、门控状态和恢复时间。

初次完整运行后，为消除连续试验留下的振荡，把扰动前最后 0.5 秒的末端位置 RMS 大于 3 mm 的格子全部列入独立重测。每次重测从新的 Gazebo 实例开始，沿用原种子、波形、启动相位、权重和 PID。按顺序取第一次通过静止检查的重测结果，保留初次结果和重测记录，以便复核这项处理对排名的影响。

## 结果

64 个格子都完成了。12 个格子独立重测后均通过静止检查，最终数据的扰动前末端 RMS 中位数为 1.49 mm，最大 2.84 mm。同一工况各次实测滑台速度 RMS 的最大相对差为 0.69%。六轴前馈在纯平移时的旋转门控开启率为 0%，在混合工况为 99.84%–99.92%。正式矩阵耗时 36 分 18 秒，独立重测耗时 11 分 51 秒。 [最终 64 次记录](trials.csv) · [初次矩阵](initial-trials.csv) · [12 次重测](recheck-trials.csv)

旧版使用 4 年前控制方案的 Noetic 移植复现（`3888830`），沿用原 PID 和 50 Hz 基座反馈，换用当前六轴滑台。原运动学伺服四次扰动前的末端 RMS 为 0.22–0.27 mm。旧台架先前两次纯 Y 的均值 23.425 mm 也保留备查。 [两套伺服的逐次实测](historical-replay.csv) · [旧台架纯 Y 数据](historical-pure-y.csv) · [旧版来源](../../../../video/README.md#老代码是哪一版)

### 有限力矩伺服

| 关节前馈 | 加速度基线 | 残差 | 全部位置 RMS（mm） | 纯平移（mm） | 混合（mm） | 姿态 RMS（°） | 最坏位置峰值（mm） |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| **4 年前版本（未通过静止检查）** | — | — | 119.669 | 126.356 | 112.981 | 42.027 | 357.601 |
| **新版纯反馈** | — | — | **25.603** | **25.043** | **26.163** | **1.405** | **68.566** |
| 六轴 | 二阶 | MLP-128 | **26.840** | **25.548** | 28.131 | **1.507** | **70.432** |
| 六轴 | 显式 | 岭回归 | 26.989 | 26.616 | 27.363 | 1.549 | 73.540 |
| 六轴 | 二阶 | 岭回归 | 27.029 | 26.742 | **27.316** | 1.534 | 72.896 |
| 六轴 | 显式 | MLP-128 | 27.406 | 27.096 | 27.716 | 1.586 | 73.751 |
| 六轴 | 二阶 | MLP-256 | 27.766 | 27.279 | 28.253 | 1.582 | 82.561 |
| 六轴 | 显式 | MLP-256 | 27.790 | 27.896 | 27.683 | 1.581 | 75.929 |
| 平移 | 显式 | MLP-128 | 27.930 | 27.324 | 28.536 | 1.598 | 77.509 |
| 六轴 | 二阶 | 无残差 | 28.149 | 28.424 | 27.874 | 1.616 | 77.799 |
| 六轴 | 显式 | 无残差 | 28.179 | 28.127 | 28.231 | 1.661 | 74.697 |
| 平移 | 二阶 | 岭回归 | 28.602 | 27.992 | 29.212 | 1.670 | 75.179 |
| 平移 | 显式 | 岭回归 | 28.972 | 27.748 | 30.197 | 1.735 | 76.395 |
| 平移 | 显式 | MLP-256 | 29.076 | 27.930 | 30.222 | 1.704 | 83.489 |
| 平移 | 显式 | 无残差 | 29.099 | 27.246 | 30.952 | 1.730 | 76.178 |
| 平移 | 二阶 | MLP-128 | 29.350 | 28.047 | 30.652 | 1.744 | 79.400 |
| 平移 | 二阶 | MLP-256 | 29.605 | 28.563 | 30.646 | 1.790 | 82.875 |
| 平移 | 二阶 | 无残差 | 29.729 | 27.836 | 31.623 | 1.760 | 79.487 |

![各组合在纯 Y 平移和混合扰动下的末端误差](../../../../img/ur5e-report-feedforward-combinations.png)

新版纯反馈的均值是 25.60 mm。16 个前馈组合里，四工况均值最低的是 **二阶＋MLP-128＋六轴前馈**，为 26.84 mm。固定六轴前馈和二阶模型，只加 MLP-128，则从 28.15 降到 26.84 mm，下降 4.7%。

单看带旋转的两条波形，**二阶＋岭回归＋六轴**为 27.32 mm，**显式＋岭回归＋六轴**为 27.36 mm，两者很接近。仅用平移前馈时，独立补测后的最低值是显式＋MLP-128，平均 27.93 mm。 [评分汇总](summaries.csv) · [显式残差训练记录](explicit-fit-models.csv)

本轮只有两个随机种子和一个标称取料姿态。两种前馈各自锁定静止参考，配对试次的世界系目标位置相差 4.4–13.6 mm。同一前馈模式内的对照更适合衡量更换加速度模型或残差的收益。两种 MLP 只修正 Y 轴加速度。原始轨迹、冻结权重和运行日志位于仿真机的 `/home/administrator/ur5e_sim_ws/experiment_results/y_feedforward_combinations_20261205`。 [种子记录](draw.json) · [权重校验](model-sha256.json)

旧版补测的原始数据在同一目录下的 `historical_native_servo.2wEFDXE1` 和 `historical_same_plant.dLyviPVk`。每个试次包含基座、末端、实际角度和扰动指令的轨迹，以及确认旧控制器已加载的运行记录。

再次用当前力矩伺服运行未重新调参的旧控制器。纯 Y 平移、平移＋旋转和四工况平均的末端位置 RMS 分别为 **126.36、112.98、119.67 mm**。扰动前 RMS 为 4.50–237.60 mm，四次均超过 3 mm 静止门槛。原始轨迹与运行日志保存在 `historical_force_recheck.IZcnhZVV`。 [复测逐次数据](historical-force-recheck.csv)

### 直接位置伺服

| 版本 | 纯 Y 平移（mm） | 平移＋旋转（mm） | 四工况均值（mm） |
| --- | ---: | ---: | ---: |
| 4 年前版本 | 22.989 | 23.303 | 23.146 |
| 新版纯反馈 | 16.868 | 17.622 | 17.245 |
| 二阶＋MLP-128＋六轴前馈 | 17.277 | 18.031 | 17.654 |
| 显式＋岭回归＋六轴前馈 | 17.210 | 17.981 | 17.596 |
| 二阶＋岭回归＋六轴前馈 | 17.288 | 18.118 | 17.703 |
| 显式＋MLP-128＋六轴前馈 | 17.230 | 17.978 | 17.604 |
| 二阶＋MLP-256＋六轴前馈 | 17.240 | 18.209 | 17.725 |
| 显式＋MLP-256＋六轴前馈 | 17.215 | 18.090 | 17.653 |
| 显式＋MLP-128＋平移前馈 | 17.232 | 18.150 | 17.691 |
| 二阶＋无残差＋六轴前馈 | 17.320 | 18.018 | 17.669 |
| 显式＋无残差＋六轴前馈 | 17.208 | 18.099 | 17.653 |
| 二阶＋岭回归＋平移前馈 | 17.284 | 18.238 | 17.761 |
| 显式＋岭回归＋平移前馈 | 17.185 | 18.085 | 17.635 |
| 显式＋MLP-256＋平移前馈 | 17.301 | 18.117 | 17.709 |
| 显式＋无残差＋平移前馈 | 17.304 | 18.188 | 17.746 |
| 二阶＋MLP-128＋平移前馈 | 17.222 | 18.153 | 17.687 |
| 二阶＋MLP-256＋平移前馈 | 17.231 | 18.064 | 17.648 |
| 二阶＋无残差＋平移前馈 | 17.267 | 18.100 | 17.683 |

两种伺服的新版纯反馈均通过扰动前静止检查。八次原始轨迹和运行日志保存在 `feedback_only_both_servos.tx0Bs8iD`。直接位置伺服的前馈矩阵使用有限力矩伺服的 PD 系数计算位置指令修正，Gazebo 的手臂关节保持直接位置执行。 [新版纯反馈逐次实测](feedback-only-servos.csv) · [前馈位置换算参数](../../reference_pd_6dof.yaml)

16 个前馈组合在直接位置伺服下各做了四次，均通过 3 mm 静止检查。控制器诊断记录确认每次都施加了关节位置修正。原始轨迹在同一目录下的 `direct_feedforward_matrix.8ZxqBXqS`。 [汇总](direct-position-summaries.csv) · [逐次数据](direct-position-trials.csv)

## 复现

使用包括六轴和指令门控的 ROS Noetic 工作区。`ARCHIVE` 指向原来 67 段训练的 `collection_67`，`FRESH` 指向 [种子试验](../seed_study/README.md) 的 `fresh` 原始数据。`OUT` 使用新目录。

```bash
cd docs/experiments/forward_model_y
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 train_explicit_residuals.py "$ARCHIVE" "$FRESH" \
  results/dynamics_y/model_dynamics.json "$OUT/explicit_fit" --jobs 3
```

把显式模型和 `explicit_fit/selected.json` 中的三个残差放在 `MODELS/explicit`，把上一轮的三个冻结残差放在 `MODELS/second_order`。残差文件名按 `model_ridge.json`、`model_mlp128.json`、`model_mlp256.json` 保存，显式基线沿用 `model_dynamics.json`。在同一目录运行：

```bash
export UR5E_STAGE4_VERIFIER="$PWD/compare_combinations.py"
export UR5E_STAGE4_MODEL="/opt/ros/noetic/bin/xacro $PWD/combination_carriage.xacro"
export UR5E_STAGE4_ROTATION_GATE=commanded
for mode in legacy six_dof; do
  bash ../multisine_xyz/run_six_dof_feedforward.sh "$OUT/closed_loop" "$mode" \
    --models "$MODELS" --seeds 1154169960 1665784629
done
python3 analyze_combinations.py "$OUT/closed_loop" "$OUT/summary"
```

在 `OUT/draw.json` 保存此次使用的种子，格式为 `{"seeds":[1154169960,1665784629]}`。独立重测与最终评分使用同一个 `MODELS` 目录，复现这一批时把它设为 `OUT/models`。

```bash
bash recheck_combinations.sh "$OUT" ../multisine_xyz/run_six_dof_feedforward.sh
python3 analyze_combinations.py "$OUT/closed_loop" "$OUT/summary_rechecked" \
  --rechecks "$OUT/rechecks"
```

旧版补测使用已经编译的 `~/ur5e_old_ws`（[准备方法](../../../../video/README.md#老代码是哪一版)）。从同一个 `session.json` 重放四条指令，每次重新启动 Gazebo。第一条命令使用旧版原有的运动学位置伺服，第二条命令使用当前力矩伺服。脚本保存滑台、滚转／俯仰／偏航、末端和指令轨迹，并核对 Gazebo 加载的旧控制器插件和进程。

```bash
SESSION="$OUT/closed_loop/six_dof/session.json"
UR5E_HISTORICAL_JOINT_PID_GAINS=false bash run_historical_combinations.sh "$OUT/historical_native_servo" "$SESSION"
bash run_historical_combinations.sh "$OUT/historical_current_servo" "$SESSION"
```

新版纯反馈基线在两种关节伺服下分别重放四个工况。`joint_pid_gains=false` 使用旧版的直接位置伺服，六轴滑台的驱动参数保持与原矩阵一致。动力学前馈依赖关节 PD 增益，两种伺服的纯反馈对照都使用 `off`。

```bash
for joint_pid_gains in true false; do
  UR5E_STAGE4_JOINT_PID_GAINS="$joint_pid_gains" \
    bash ../multisine_xyz/run_six_dof_feedforward.sh "$OUT/feedback_only_$joint_pid_gains" off \
    --models "$MODELS" --seeds 1154169960 1665784629
done
```

重新编译 `sim_cartesian_velocity_control` 后，可用同一批冻结权重重跑直接位置伺服的前馈矩阵。配置文件只装载到笛卡尔控制器的参考参数命名空间。Gazebo 手臂关节继续使用 `joint_pid_gains=false`。

```bash
export UR5E_STAGE4_JOINT_PID_GAINS=false
export UR5E_STAGE4_REFERENCE_PD_FILE="$PWD/reference_pd_6dof.yaml"
for mode in legacy six_dof; do
  bash ../multisine_xyz/run_six_dof_feedforward.sh "$OUT/direct_position" "$mode" \
    --models "$MODELS" --seeds 1154169960 1665784629
done
python3 analyze_combinations.py "$OUT/direct_position" "$OUT/direct_position_summary"
```

原始补测把两颗种子放在独立 Gazebo 实例中。分开运行时使用 `--only-seed 1` 和 `--only-seed 2`，分别输出到 `seed_1` 和 `seed_2` 子目录。汇总时加上 `--seed-split`。
