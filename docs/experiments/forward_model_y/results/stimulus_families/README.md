# 单频与平衡脉冲补测

这组补测沿用多正弦对照的 16 个动力学前馈组合和取料姿态 `1st_reco_start`。Y 轴单频为 1.48 Hz 和 3.17 Hz，指令峰值均为 0.20 m/s。平滑脉冲宽度为 0.30 s 和 0.15 s，对应间隔为 1.2 s 和 1.5 s，峰值均为 0.30 m/s。每条 Y 轴波形分别做纯平移与叠加三轴旋转，混合工况的旋转指令沿用原多正弦实验。 [原多正弦实验](../feedforward_combinations/README.md)

| 扰动 | 关节伺服 | 原始仿真目录中的汇总路径 | 前馈试次 |
| --- | --- | --- | ---: |
| 单频 | 有限力矩 | `single/summary` | 64 |
| 单频 | 直接位置 | `single/direct_summary` | 64 |
| 平衡脉冲 | 直接位置 | `pulse_balanced/direct_summary` | 64 |

原始仿真目录是 `~/ur5e_sim_ws/experiment_results/y_stimulus_families_20261206`。归档保留原有数值，并在两份 CSV 中增加了 `stimulus` 与 `servo` 两列。三组都通过 3 mm 扰动前静止检查，逐次记录也确认有前馈位置修正。 [48 条组合汇总](summaries.csv) · [192 次实测](trials.csv)

原脉冲的短脉宽波形存在约 +22.5 mm 的指令净行程，调整间隔后重跑了平衡版本。有限力矩的平衡脉冲重测在摆位时出现轨迹目标中止，已记录的 13 次中有 11 次起始末端偏移超过 50 mm。现有试验脚本会等待目标返回，静止检查只衡量是否稳住了锁定位置。这批有限力矩脉冲数据留在仿真机的 `pulse_balanced/aborted-limited-posebug`。 [摆位实现](../../closed_loop.py#L674)
