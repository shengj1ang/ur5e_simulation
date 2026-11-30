# 桁架 Y 轴模型重训结果

本轮重训了两个任务。已知指令时，用部署的二阶响应作为基础，直接学习加速度残差。仅有运动历史时，用近端高频和长历史两种采样尺度训练 MLP，并根据近期拟合误差混合在线估频的振荡模型。两条路线独立评分。

## 已知指令的加速度预测

训练、验证、测试沿用完整运行切分，各有 43、7、18 段。加速度参考由基座速度中心窗求导，再按 35 Hz 低通得到。输入端只使用当前及历史的测量值，指令侧沿用已排定波形。校准后的二阶对照也用相同的低通，并从训练集拟合一个增益和一个时移。

| 模型 | 全部 18 段 RMSE（m/s²） | 排除重复工况的 13 段 | 留出的 4 段扫频 |
| --- | ---: | ---: | ---: |
| 当前二阶模型 | 0.1208 | 0.1238 | 0.1325 |
| 低通且重新校准的二阶模型 | 0.0413 | 0.0446 | 0.0273 |
| 原网络接法 | 0.6745 | 0.6977 | 0.7840 |
| 原网络加中心差分 | 0.1665 | 0.1766 | 0.2037 |
| 大 MLP 加速度残差 | 0.0334 | 0.0364 | 0.0197 |
| **岭回归加速度残差** | **0.0283** | **0.0311** | **0.0187** |

岭回归残差在 7 段验证集略优于两层 128 单元的 MLP（0.0178 对 0.0179 m/s²），因此选它做闭环复验。加速度损失按训练集残差尺度归一化，表中 RMSE 使用 m/s²。 [逐运行结果](acceleration-errors.csv) · [训练与验证损失](figures/training-loss.png) · [留出工况对照图](figures/held-out-acceleration.png)

## 仅用历史的 200 ms 位置预测

约 4.9 万参数的 MLP 读取不同采样密度的两秒历史。振荡模型从近期速度反推频率，在拟合可信时分担预测。混合阈值在验证集确定。下表所有候选都用同一评估时间网格及目标。

| 工况 | 原 MLP（mm） | 加宽 MLP（mm） | 混合模型（mm） |
| --- | ---: | ---: | ---: |
| 全部 18 段 | 7.744 | 7.191 | **6.595** |
| 排除重复工况的 13 段 | 8.601 | 7.898 | **7.173** |
| 留出频率 2.5 Hz | 13.793 | 7.683 | **5.555** |
| 留出扫频 | **8.652** | 10.131 | 8.982 |
| 运行中变频 | **4.629** | 6.641 | 6.723 |

未见单频的误差降低约 60%。扫频和突然变频仍是下一轮需要单独验证和改进的工况。 [按时域对照图](figures/history-forecast.png) · [逐运行结果](history/history-errors.csv)

## 第一轮闭环复验

在未参与这一轮模型训练的 `1st_reco_start` 取料姿态运行 30 次。每个工况的三种输入各五次配对。同一对使用同一目标、扰动和控制参数。加速度以同次试验的 Gazebo 连杆加速度为参照，末端以世界系定点目标为参照。

| 工况 | 默认加速度 RMSE（m/s²） | 新模型加速度 RMSE（m/s²） | 默认末端 RMS（mm） | 新模型末端 RMS（mm） | 配对差的 95% 区间（mm） |
| --- | ---: | ---: | ---: | ---: | --- |
| 5 Hz | 0.759 | 0.612 | 0.357 | 0.347 | [−0.041, +0.022] |
| 0.5–8 Hz 留出扫频 | 0.491 | 0.452 | 0.599 | 0.597 | [−0.019, +0.015] |

5 Hz 的前馈幅值比从原网络中心差分的 0.911 回到 1.003，相位超前仍有 8.0°。末端平均误差下降很小，两个区间都跨零。这一轮确认了加速度改善，末端收益仍需复核。 [加速度与末端叠图](figures/paired-acceleration-and-tool.png) · [配对区间](closed-loop/paired-intervals.csv) · [逐次前馈误差](closed-loop/closed-loop-acceleration.csv)

## 输出时间校准

用前一阶段归档的 3 Hz 和 5 Hz 默认控制器试次拟合输出端的固定增益和时延。8 次用于拟合，最后两个试次验证，不使用上表 30 次复验确定参数。校准选择 3.25 ms 延迟和 0.988 增益，归档留出试次的加速度 RMSE 从 0.387 降到 0.284 m/s²。

## 冻结校准后的闭环复验

冻结参数后另开一个 Gazebo 会话，在取料姿态做 20 次试验。默认控制器和校准模型在每个工况各跑五次配对。扫频波形没有用于训练残差或校准时间。两轮的绝对 RMS 受会话差异影响，因此只在同一轮内计算改善。

| 工况 | 默认加速度 RMSE（m/s²） | 校准模型加速度 RMSE（m/s²） | 默认末端 RMS（mm） | 校准模型末端 RMS（mm） | 末端改善对数 | 配对差的 95% 区间（mm） |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 5 Hz | 0.809 | 0.527 | 0.387 | **0.347** | **5/5** | [−0.085, +0.005] |
| 0.5–8 Hz 留出扫频 | 0.502 | 0.395 | 0.632 | **0.600** | **4/5** | [−0.087, +0.021] |

5 Hz 下前馈超前从 12.5° 降到 3.1°，末端平均 RMS 降低 10.4%。扫频下降 5.2%。两个末端差值区间仍跨零。 [闭环加速度和末端误差叠图](figures/timed-acceleration-and-tool.png) · [配对区间](closed-loop-timed/paired-intervals.csv) · [逐次前馈误差](closed-loop-timed/closed-loop-acceleration.csv) · [校准权重](model_accel_timed.json)

[Gazebo 摄像对比 MP4](forward-model-v2-gazebo-comparison.mp4)在同一次仿真启动内重录两种工况。左侧是默认控制器，右侧是校准模型，两侧左下角都是夹爪特写，红杆固定在世界坐标系中。前 9 秒是 5 Hz，随后 15 秒是扫频。字幕用这次录像的误差，5 Hz 为 0.399 对 0.356 mm，扫频为 0.669 对 0.630 mm。 [录像片段时间戳](gazebo-video-segments.csv)

[三版本 Gazebo 对比 MP4](forward-model-three-versions-gazebo.mp4)从左到右是四年前版本、近期基线和新模型。左栏沿用仓库的历史控制复现环境，按同一取料姿态和扰动指令单独录制。中、右栏取自上一段同次启动的录像，共用近期控制器。5 Hz 段的末端 RMS 依次为 1.004、0.399、0.356 mm，扫频段为 20.085、0.669、0.630 mm。历史与近期之间含仿真模型和控制器的变化，中、右之间仅切换前馈输入。 [录像实测数据](forward-model-three-versions-gazebo.csv) · [历史版本来源](../../../../video/README.md#老代码是哪一版)

[测量轨迹回放 MP4](forward-model-v2-comparison.mp4)用前一轮闭环试验的末端轨迹回放 5 Hz 和留出扫频。每段选取配对 RMS 差值最接近中位数的试次，片头的均值和改善对数来自全部五对。

## 冻结模型的跨工况试验

沿用上面的校准权重和近期默认控制器。已有的 5 Hz 单频和扫频各保留五对。新增试验在取料姿态一测试未见的 2.5 Hz、6.5 Hz 和 0.30 m/s 往返换向，换向间隔为 0.75 s。再把同一条扫频放到取料姿态二，检验换姿态后是否有效。新增四个工况各四对，整个测试用同一份模型参数。

图中改善率先在每对试次内算 `100 × (默认误差 − 新模型误差) / 默认误差`，再按工况平均。加速度误差以 Gazebo 连杆测量为参考，末端对同一世界系目标评分。每行同时给出两组 RMS、改善对数和 95% 配对区间。

六个工况共 26 对，任意一对的基座速度 RMS 差异都小于 0.72%。未见频率 6.5 Hz 的末端 RMS 从 0.299 降到 0.259 mm，平均配对改善 13.6%，95% 区间为 4.8% 至 22.4%。未见频率 2.5 Hz 和换向各改善约 0.7%。扫频换到取料姿态二后，前馈加速度误差平均降低 11.4%，末端配对改善均值接近零。 [泛化图](generalization/generalization.png) · [逐工况摘要](generalization/generalization-summary.csv) · [26 对原始指标](generalization/generalization-pairs.csv)

## 复现

在实验目录运行。`RAW` 指向原来的 68 段采集数据，`FIT` 和 `HIST` 是新的输出目录。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -m unittest test_acceleration_model
python3 train_acceleration.py "$RAW" "$FIT" --legacy results/model_mlp_narx.json
python3 train_history.py "$RAW" "$HIST" --legacy results/model_mlp_nar.json
cp results/model_mlp_narx.json results/second-order-fits.json "$FIT/"
UR5E_FM_BASE_IMU=1 bash run_closed_loop.sh "$PAIRED" --models "$FIT" \
    --repeats 5 --conditions tone_5hz,sweep_0.5_8hz \
    --groups deployed,learned_centred,accel_ridge
python3 plot_acceleration.py "$FIT" "$FIGURES" --history "$HIST" --closed-loop "$PAIRED"
```

`ARCHIVE` 指向原相位对照的 `cl_phase2` 目录，内含逐次测量加速度。用它校准一次后冻结参数，再启动新一轮配对验证。

```bash
python3 calibrate_acceleration.py "$ARCHIVE" "$FIT/model_accel_ridge.json" "$FIT/model_accel_timed.json"
UR5E_FM_BASE_IMU=1 bash run_closed_loop.sh "$TIMED" --models "$FIT" \
    --repeats 5 --conditions tone_5hz,sweep_0.5_8hz --groups deployed,accel_timed
python3 plot_acceleration.py "$FIT" "$TIMED_FIGURES" --history "$HIST" \
    --closed-loop "$TIMED" --candidate accel_timed
python3 video_replay.py "$TIMED" forward-model-v2-comparison.mp4
```

录制 Gazebo 镜头时，`CAMERA` 使用新的输出目录，`FIT` 包含校准权重和二阶参数。然后用 `video_assemble.py` 的 `--condition` 与 `--close-up-inset` 参数分别剪出两个工况。

```bash
UR5E_VIDEO_UPDATE_RATE=145 UR5E_VIDEO_SETTLE_WALL=5 UR5E_VIDEO_MODELS="$FIT" \
    bash video_session.sh "$CAMERA" tone_5hz,sweep_0.5_8hz 1st_reco_start 8 deployed accel_timed
```

若已按历史版本说明准备 `~/ur5e_old_ws`，用同一录制入口补拍旧版，再拼接三栏。

```bash
UR5E_VIDEO_VARIANT=historical UR5E_VIDEO_UPDATE_RATE=145 \
    UR5E_VIDEO_SETTLE_WALL=5 UR5E_VIDEO_MODELS="$FIT" \
    bash video_session.sh "$HISTORICAL_CAMERA" tone_5hz,sweep_0.5_8hz 1st_reco_start 8 none
python3 video_threeway.py "$HISTORICAL_CAMERA" "$CAMERA" forward-model-three-versions-gazebo.mp4
```

冻结模型的泛化图使用前一轮校准后的闭环数据 `TIMED` 及两个新会话。

```bash
UR5E_FM_BASE_IMU=1 bash run_closed_loop.sh "$GENERAL_PICK" --models "$FIT" \
    --repeats 4 --pose 1st_reco_start --groups deployed,accel_timed \
    --conditions holdout_2p5hz,holdout_6p5hz,holdout_reversal_075
UR5E_FM_BASE_IMU=1 bash run_closed_loop.sh "$GENERAL_POSE" --models "$FIT" \
    --repeats 4 --pose 2nd_reco_start --groups deployed,accel_timed --conditions sweep_0.5_8hz
python3 plot_generalization.py "$TIMED" "$GENERAL_PICK" "$GENERAL_POSE" "$GENERAL_FIGURES"
```
