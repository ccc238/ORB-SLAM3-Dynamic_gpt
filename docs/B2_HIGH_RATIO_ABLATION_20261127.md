# B2 第一步：逐点残差分析与运动比例门槛消融

本步骤只处理 B2 的证据判别和高残差比例门槛，不增加跨时间尺度测量，
也不修改 B4 的动态进入计数。第一阶段的模糊证据撤销静止规则保持开启。
结果目录：`results/b2_gate_step1_20261127/`。

## 数据与核验

保存了第一阶段程序和库到 `baseline_runtime/`，并保存修改前的源码和配置。
使用这一冻结程序重新运行四条序列各前 180 帧，开启逐点 CSV。
共导出 349377 条候选记录，其中 107285 条有可用的逐点几何与归一化残差。
后者不等于全部通过实例级可靠性检查的点数，不把它们当作独立真值样本。

原 63 个助手目视参考样本逐一核验时间戳、检测框和轨迹身份后复用标签。
39 个 S/D 参考样本中，17 个 S、16 个 D 的本帧证据足以进入三区判别，
用于残差分布比较；其余样本仍保留在状态评价中，没有因测量失败而从评价分母删除。
没有独立人工复核或独立真值测试，所有门槛扫描属于开发实验。

逐点数据完整性检查：

- 所有可判别实例的有效点数与 summary 一致。
- 逐点重新计算的原始和归一化残差中位数与 summary 一致。
- 以 3.5 为点级门槛重新计算的高残差比例与 summary 一致。
- 原规则经生产 B4 回放后，四条序列的全部状态及 Ns/Nd/Nr 与采集日志完全一致。

数据和审计结果见 `point_counts.json`、`point_analysis_final/summary.json`；
逐样本统计见 `point_analysis_final/reviewed_point_statistics.csv`。
分布图对每个实例时刻等权，避免特征较多的人物支配统计，见
`point_analysis_final/point_residual_distributions.png`。

## 逐点分析发现

在本帧证据可判别的参考样本中：

| 统计量（各实例统计量的中位数） | 静止参考，17 例 | 运动参考，16 例 |
|---|---:|---:|
| 原始残差中位数 / m | 0.00733 | 0.01862 |
| 点级归一化残差 ≥ 3.5 的比例 | 0 | 0.01112 |
| 点级归一化残差 ≥ 1.5 的比例 | 0.00820 | 0.06273 |

当前比例门槛 0.10 明显高于这些运动参考样本的典型值。
原始残差中位数也经常不足 0.020 m，因此取消比例门槛仍不能解决全部漏检。
归一化残差超过 3.5 的点落在分布尾部；仅稍微降低比例门槛通常不足以形成连续运动证据。

## 固定逐点证据的门槛扫描

扫描点级门槛 0.4、0.8、1.5、2.5、3.5，以及比例门槛 0.07、0.10、0.15。
另外预设“取消运动比例硬否决”方案，保持点级门槛 3.5。
每个方案都重新计算高残差比例、B2 的运动/静止/模糊判定，并调用生产 B4 回放。
所有测量失败门控、原始/归一化中位数门槛和 B4 参数保持不变。

| 方案 | 全部检测行的 B2 运动证据数 | 18 个 S 参考输出 S / D / P | 21 个 D 参考输出 S / D / P |
|---|---:|---|---|
| 原规则：点级 3.5，比例 0.10 | 2 | 13 / 0 / 5 | 5 / 0 / 16 |
| 只降低比例到 0.07 | 4 | 13 / 0 / 5 | 5 / 0 / 16 |
| 点级 1.5，比例 0.10 | 25 | 12 / 0 / 6 | 3 / 6 / 12 |
| 点级 0.4，比例 0.10 | 36 | 4 / 0 / 14 | 1 / 13 / 7 |
| 取消运动比例硬否决，点级仍为 3.5 | 36 | 13 / 0 / 5 | 3 / 9 / 9 |

这是重新采集后的固定证据结果，与前一轮日志的具体计数存在运行差异。
完整 16 个方案见 `point_analysis_final/sweep.csv`，不把扫描中的最好数字作为独立验证。

直接降低点级门槛还会改变静态判定使用的比例，静止参考更容易变为 P。
将点级门槛改为与运动中位数门槛相同的 0.4，还会让比例 0.10 在中位数通过时
几乎自动通过，因此不作为最终门槛选择。
点级 0.4 与取消运动比例硬否决都产生 36 条运动证据，但前者得到更多 D；
这个差异还包含“静止更新减少、动态累积较少被打断”的作用，不能全部解释为新增运动测量。
选择“只取消运动比例硬否决”进行完整重跑，可单独检验比例硬否决的影响，
不会同时改变静止接受区域。

## 代码和配置修改

1. `include/Deep/DynamicDetector.h`：新增 `useHighRatioMovingGate`，默认 true。
2. `src/Deep/DynamicDetector.cc`：解析 `B2.Geometry.UseHighRatioMovingGate`；
   增加独立点级配置 `B2.Geometry.HighResidualNormThreshold`，缺失时回退到旧
   `B2.Geometry.Decision.MovingThreshold`，保持旧 YAML 行为。
3. `src/B2MotionEvidence.cc`：开关只控制运动条件中的比例硬否决。
   比例仍计算并用于静止判定；可靠性检查仍在运动判定之前完成。
4. summary CSV 末尾追加 `moving_gates_evaluated`、三个门槛通过标志、
   比例门槛是否开启和点级门槛值；metadata 记录新配置。
   这些诊断字段描述 background-MAD 分支，在 AUC 模式下可对应查看 legacy 决策。
5. 统一配置显式填写点级门槛 3.5、比例门槛开关 1，保持原有默认判别行为。
   新增完整消融配置 `configs/b2_motion_gate/no_high_ratio_veto.yaml`，算法层面仅把开关改为 0。
   该配置同时采用实验的 BGR 输入、180 帧、不等待时间戳、无界面和逐点 CSV 设置，
   输出到独立结果目录，便于直接复现实验条件。
6. 新增采集和分析脚本；已有参考/轨迹评价脚本支持 `--baseline`，
   以此次逐点采集作为对照，避免混入第一阶段修复的效果。

新增配置的运动判定为：可靠性检查通过，原始残差中位数 ≥ 0.020 m，
归一化残差中位数 ≥ 0.40；只有开关为 1 时，再要求高残差比例 ≥ 0.10。
这并未放宽位姿、身份、背景参考、匹配数和深度有效性检查。

## 完整 RGB-D 对照结果

对照为本次重新采集逐点数据的第一阶段规则；候选为仅取消运动比例硬否决。
两组各四条序列、各 180 帧，共处理 1440 帧，两组均全部保持正常跟踪。
样本时间戳、框及轨迹身份核验为 63/63。

| 原目视参考样本 | 本次对照 S / D / P | 完整候选重跑 S / D / P |
|---|---|---|
| 基本静止，18 例 | 13 / 0 / 5 | 13 / 0 / 5 |
| 明显运动，21 例 | 5 / 0 / 16 | 2 / 10 / 9 |

运动参考样本中，确认 D 从 0/21 增至 10/21（47.6%）；误判 S 从 5/21
降为 2/21（9.5%）。静止参考保留为 S 仍为 13/18，没有观察到静止参考被判 D。
这些是原开发片段的参考统计，不是独立真值下的端到端召回率。

全部检测输出（未逐行标注）中，B2 运动证据从 2 条增加为 35 条，
B4 D 从 0 条增加为 233 条；后者不能全部自动计为正确识别。
33 条 B2 运动证据的高残差比例仍低于 0.10，说明候选确实执行了取消硬否决的路径。
新增日志同时验证这些运动行仍通过原始和归一化中位数门槛。

轨迹采用 evo APE 平移 RMSE、无尺度 SE(3) 对齐、0.02 秒匹配容差：

| 序列 | 本次对照 / m | 候选 / m |
|---|---:|---:|
| sitting_static | 0.00861 | 0.00857 |
| sitting_xyz | 0.01465 | 0.01576 |
| walking_static | 0.01081 | 0.00999 |
| walking_xyz | 0.01892 | 0.01397 |

各组各序列仅运行一次，存在异步优化差异，不能据此断言稳定的轨迹精度收益。
候选在本次参考样本上改善了 D 输出，但仍有 9 个运动参考输出 P、2 个输出 S。
统一配置继续保留原规则；候选以独立配置交付，不将门槛扫描当作独立标定结论。

完整结果见 `sequence_summary.json`、`no_high_ratio/evaluation.json` 和
`no_high_ratio/checked_reference_comparison.csv`。四项回归测试全部返回 0：
`b2_reliability_test`、`b4_state_machine_test`、`b4_evidence_expiry_test`、
`identity_state_integration_test`。测试记录见 `tests.json` 和各测试日志。
最终编译记录为 `build_serial.log`；并行编译因内存压力主动停止后，使用 `-j1` 完成。

## 复现入口

```bash
cmake --build build_static_quality --target ablation_sequence b2_reliability_test replay_b4_evidence -j1
python3 tools/run_b2_gate_experiment.py \
  --reference results/instance_state_diagnosis_20261127/end_to_end \
  --build-dir build_static_quality --variant baseline \
  --output results/b2_gate_new_collection
/home/aaa/.venvs/orbslam-evo/bin/python tools/analyze_b2_gate_experiment.py \
  results/b2_gate_new_collection \
  --references results/instance_state_20261127_094429/reviewed_samples.csv \
  --replay build_static_quality/bin/replay_b4_evidence \
  --output results/b2_gate_new_analysis
python3 tools/run_b2_gate_experiment.py \
  --reference results/instance_state_diagnosis_20261127/end_to_end \
  --build-dir build_static_quality --variant no_high_ratio \
  --output results/b2_gate_new_ablation
/home/aaa/.venvs/orbslam-evo/bin/python tools/evaluate_b4_ambiguity_validation.py \
  results/instance_state_20261127_094429 results/b2_gate_new_ablation \
  --baseline results/b2_gate_new_collection
```

所有输出目录必须为新目录。实际运行的各 run 保留配置、程序、库、模型及输入身份记录。
