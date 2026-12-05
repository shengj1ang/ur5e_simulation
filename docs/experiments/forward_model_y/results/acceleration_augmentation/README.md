# 12 月 5 日 Y 轴补采实验

原来的 43 段训练数据按顺序加入两批各 12 段的数据。每批包含 8 段随机相位多正弦和 4 段平滑脉冲，覆盖不同频率组合、随机种子、振幅、脉宽和间隔。24 段均在 Gazebo 中完成，基座采样率中位数均为 200 Hz，采集未触发位移保护。原来的 7 段验证和 18 段测试完整保留。

三轮都沿用 $36\to128\to128\to1$ 的 MLP、随机种子和训练设置，也在对应训练集上拟合岭回归。两种方法都用最近 80 ms 的运动信息预测二阶估计的剩余误差。离线表将每段的平方误差按采样点数汇总，单位为 m/s²。

## 加速度预测

| 训练段数 | 训练窗口数 | MLP 全部留出测试 | 岭回归全部留出测试 | MLP 新种子多正弦 | 岭回归新种子多正弦 |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 43 | 19,659 | 0.03341 | 0.02831 | 0.07594 | 0.06614 |
| 55 | 26,615 | **0.02898** | **0.02783** | **0.06300** | **0.06037** |
| 67 | 33,571 | 0.03196 | 0.02930 | 0.06374 | 0.06070 |

加 12 段后，MLP 的整体测试误差下降 13.3%，两段留出种子的多正弦误差下降 17.0%。同批训练的岭回归在两项上仍略好。加到 67 段时，两种方法的整体测试误差都比 55 段时高。两批的频谱和脉冲参数不同，这个结果同时反映训练数据量和覆盖范围的变化。 [完整离线评分](evaluation.csv)

两种扩充版 MLP 的验证误差都高于原版，55 段版在扩充版中最低，因此用它做闭环试验。闭环里的岭回归沿用 43 段版作为原实验参照。

## Gazebo 末端表现

换一个未见过的多正弦频率组合和种子 311，再换一种训练时没用过的脉冲节奏。两种工况各跑 3 组配对，每组比较原岭回归、原 MLP 和扩充版 MLP。控制器和前馈设置一致。

| Y 轴工况 | 原岭回归 RMS（mm） | 原 MLP RMS（mm） | 55 段 MLP RMS（mm） | 55 段 MLP 对原 MLP |
| --- | ---: | ---: | ---: | --- |
| 新随机相位多正弦 | **0.328** | 0.361 | 0.348 | 平均下降 3.6%，3/3 次改善 |
| 新平滑脉冲 | 0.240 | 0.239 | **0.231** | 平均下降 3.3%，2/3 次改善 |

两种扰动下，三组实测基座速度 RMS 的最大相对差分别为 0.12% 和 0.32%。按 0.2 mm 误差带计，各组在相同配对内的恢复时间一致，落在 2–14 ms。扩充训练数据后，末端 RMS 相比原 MLP 有小幅下降。新 MLP 在脉冲下的平均误差略低于原岭回归，单个配对的变化有好有坏。多正弦下原岭回归的平均误差仍最低。闭环只测了一个姿态、两种 Y 轴波形和三个重复。 [18 次闭环记录](closed-loop-trials.csv)

![训练段数与加速度 RMSE，以及新多正弦和脉冲下的末端位置 RMS](../../../../img/ur5e-report-training-data-comparison.png)

左图汇总原有 18 段留出测试。右图每条浅灰线连接一组配对试验，放大的点表示三次试验的均值。

原始轨迹、检查点和分析输出保存在仿真机的 `/home/administrator/ur5e_sim_ws/experiment_results/y_augmentation_20261205`。`added` 保存采集数据，`fit_43`、`fit_55`、`fit_67` 保存权重和离线评分，`closed_loop` 保存逐次闭环轨迹。

## 复现

在 ROS Noetic 仿真虚拟机的 `docs/experiments/forward_model_y` 目录运行。`RAW` 是原始 68 段数据目录，`OUT` 指向新输出目录。`LEGACY` 和 `BASE_FITS` 来自原实验，用于旧模型参照和闭环加载。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
bash run_collect.sh "$OUT/added" --augment-training
python3 train_augmentation.py "$RAW" "$OUT/added" "$OUT" --legacy "$LEGACY"
```

`BEST` 指向新增数据版本中 `validation_rmse_mps2` 最小的拟合目录。闭环在取料姿态一，每种工况配对 3 次，轮换三组出场顺序。末端恢复沿用原实验标准，扰动结束后 3 秒内位置误差连续 0.5 秒小于 0.2 mm。

```bash
mkdir "$OUT/closed_loop_models"
cp "$BEST/model_accel_mlp.json" "$OUT/closed_loop_models/"
cp "$OUT/fit_43/model_accel_mlp.json" "$OUT/closed_loop_models/model_accel_mlp_original.json"
cp "$OUT/fit_43/model_accel_ridge.json" "$OUT/closed_loop_models/"
cp "$BASE_FITS" "$OUT/closed_loop_models/second-order-fits.json"
UR5E_FM_BASE_IMU=1 bash run_closed_loop.sh "$OUT/closed_loop" \
  --models "$OUT/closed_loop_models" --repeats 3 --pose 1st_reco_start \
  --conditions holdout_multisine_311,holdout_pulse_031 \
  --groups accel_ridge,accel_mlp_original,accel_mlp
python3 closed_loop_analysis.py "$OUT/closed_loop" --baseline accel_mlp_original
```
