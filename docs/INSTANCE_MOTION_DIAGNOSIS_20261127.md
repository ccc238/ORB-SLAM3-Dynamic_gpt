# 实例运动状态判别：原因定位与第一阶段改进

实验来源：`results/instance_state_20261127_094429/`，四条 TUM RGB-D 序列各前 180 帧。
参考标签由助手目视给出，未经独立人工复核；以下不是独立测试集精度。
原实验文件保持原样，新分析位于 `results/instance_state_diagnosis_20261127/`。

## 已定位的三层原因

### 1. B4 将几何模糊和测量失败合并为冻结

路径：`B2MotionEvidence::ComputeInstanceDecisions()` → `B3Fusion::Fuse()` →
`B4TemporalStateMachine::ConvertB3ToB4Evidence()` → `UpdateB4State()`。

旧实现中，`GEOM_UNCERTAIN` 在 B3 被标记为 `fusion_reliable=false`，B4
统一转换为 `UNRELIABLE`，直接返回，保持状态和静止计数。
因此“当前测量已经不能确认静止”仍可能输出 S，并允许下游使用。

可核验案例：walking_static、黑衣人物、track 0（帧 80 的 instance 1）：

| 帧 | 当前 B3 | 距最后可靠证据 / s | 原 B4 |
|---|---|---:|---|
| 78 | 静止 | 0.073934 | S |
| 79 | 模糊 | 0.058186 | S |
| 80 | 模糊 | 0.094101 | S |
| 83 | 模糊 | 0.226187 | S，计数已过期 |
| 85 | 模糊 | 0.293974 | S |
| 86 | 静止 | 0.326039 | 有效期先将 S 撤销为 P，再从 1 累积静止 |

`MaxGapSeconds=0.20` 只清计数；`MaxStaticAgeSeconds=0.30` 才撤销 S。
因此计数已清零并不等于状态已撤销。期间偶发可靠静止还会刷新时间，反复延长 S。
帧 80 的 `dynamic_frontend.csv` 实例行还记录了 `allow_fine=1`、
`allow_map=1`、`fine_S_feature_uses=5`；静态沿用确实到达了精筛动作路径。
地图准入允许不等于已经创建地图点。

原始全部检测输出中，B3 模糊但 B4 为 S 的行数分别为 9、12、40、48，共 109。
这些行没有逐一标注运动真值，不能把 109 行全部称为误判。

### 2. B2 运动证据的三重门槛几乎没有同时通过

当前配置要求：

- 原始三维残差中值 ≥ 0.020 m；
- 归一化残差中值 ≥ 0.40；
- 高残差点比例 ≥ 0.10。

最后一项统计的是点级归一化残差 ≥ **3.5** 的比例，读取
`B2.Geometry.Decision.MovingThreshold`，不是实例中值门槛 0.40。
这是现有配置的明确语义，不应未经验证就把两个阈值合并。

| 序列 | 通过测量门控、进入三区判别的行数 | 原始门槛通过 | 中值归一化门槛通过 | 高残差比例门槛通过 | 最终运动证据 |
|---|---:|---:|---:|---:|---:|
| walking_static | 323 | 55 | 19 | 0 | 0 |
| walking_xyz | 175 | 79 | 18 | 7 | 2 |

各门槛统计相互重叠，不代表独立的失败归因。walking_static 的高残差比例条件
本身就阻断了全部可靠运动输出。walking_xyz 还存在背景参考不足等测量失败。

### 3. 相邻帧小残差被接受为静止，少量运动证据又不能形成 D

walking_xyz 帧 60、格衫人物 track 1：有效匹配 83 个，原始中值
0.015051 m，小于静态门槛 0.018 m；背景中值 0.018927 m；归一化中值
为 0；高残差比例 0.036145，小于静态门槛 0.06。它满足全部静态条件。

归一化使用 `max(0, residual-background_median)/background_sigma`，
0 仅表示没有超出背景基线，不证明真实运动为零。相邻帧间隔约 0.035933 s，
厘米量级位移本来就可能对应可见运动。当前日志不足以进一步分离背景位姿误差、
匹配采样偏差和时间尺度的贡献，不能据此认定其中某个环节必然错误。

所有 1408 条检测实例输出中，仅 walking_xyz 的帧 34、43（track 1）给出运动证据。
帧 35、42 等又给出静止证据，重置动态计数。默认 `DynamicEnterCount=3` 因而
无法达到。直接把动态进入计数降为 1，仍解决不了绝大部分运动证据缺失。

## 已实现的修改

新增 `B4.RevokeStaticOnAmbiguous`，C++ 默认 0 保留旧配置行为，
`configs/unified_rgbd.yaml` 显式设为 1，用于本阶段改进实验。

- 将 `GEOMETRY_STATE_UNCERTAIN` 单独转换为 B4 `AMBIGUOUS`，仅作用于动态语义管理对象。
- S 遇到可信身份下的几何模糊，立即转 P，日志为 `S_TO_P_AMBIGUOUS`。
- 模糊证据清除静止确认和静止恢复计数，随后需要重新积累 6 次可靠静止证据。
- 模糊证据不产生运动计数、不刷新可靠证据时间；D 保持 D。
- 位姿弱、匹配不足、身份不可信等测量失败继续使用原冻结和有效期规则。
- 身份门控先限制本帧证据权限，不能借由模糊证据绕过关联可靠性。

这修复的是“不再满足静止条件时继续沿用静止”。它没有把模糊伪装成已确认运动。
粗筛仍可能使用本帧更新前的历史状态，当前更新影响精筛、地图准入和后续帧；
不能声称本帧全部计算阶段都已经排除了该人物。

## 固定证据回放结果

工具：`tools/replay_b4_evidence.cc` 调用生产 B4 实现，
`tools/diagnose_instance_state.py` 读取原 B3、身份关联和逐帧时间日志。
回放包含无检测帧。关闭新开关后，四条序列的全部检测行在状态及
静止/动态/恢复计数上与原 B4 日志完全一致；再开启开关比较。
结果和源码/输入哈希见 `verified_replay/summary.json`。

| 目视参考样本 | 原 S / D / P | 改进后 S / D / P |
|---|---|---|
| 基本静止，18 例 | 17 / 0 / 1 | 13 / 0 / 5 |
| 明显运动，21 例 | 12 / 0 / 9 | 3 / 0 / 18 |

运动误判静止率从 57.1% 降为 14.3%；静止保留率从 94.4% 降为 72.2%。
39 个 S/D 参考样本的待定率从 25.6% 升至 59.0%，D 识别率仍为 0。
109 条“本帧模糊但仍输出 S”的记录降为 0。
这证明状态机制按预期变化，同时暴露静止保留的代价；不是完整 SLAM 重跑精度。

## 完整 RGB-D 重跑结果

`end_to_end/` 中四条序列均重跑 180 帧，共 720 帧，全部为正常跟踪状态，
每条均保存 180 个相机位姿。检测实例总数仍为 1408；几何模糊而输出 S 的行数为 0。
当前模糊实例行没有被放行精筛或地图准入。帧 80 的具体案例变为 P，
`fine_S_feature_uses=0`、`allow_fine=0`、`allow_map=0`。

完整重跑改变了精筛和后续位姿，B2 证据也可能改变，结果应与固定证据回放分开报告。
原 63 个参考样本已逐一核验时间戳、检测框及 track ID，全部一致后才复用原标签。
仍然是相同开发片段上的助手目视参考，不是独立真值测试。

| 目视参考样本 | 原 S / D / P | 完整重跑 S / D / P |
|---|---|---|
| 基本静止，18 例 | 17 / 0 / 1 | 13 / 0 / 5 |
| 明显运动，21 例 | 12 / 0 / 9 | 4 / 0 / 17 |

运动误判静止率从 57.1% 降为 19.0%；静止保留率从 94.4% 降为 72.2%；
39 个 S/D 参考样本的待定率从 25.6% 升至 56.4%。动态识别仍未得到改善。

轨迹以 evo APE 平移误差评价，使用无尺度 SE(3) 对齐，时间匹配容差 0.02 秒：

| 序列 | 原 ATE RMSE / m | 完整重跑 ATE RMSE / m |
|---|---:|---:|
| sitting_static | 0.01076 | 0.00909 |
| sitting_xyz | 0.01402 | 0.01199 |
| walking_static | 0.01238 | 0.00986 |
| walking_xyz | 0.03661 | 0.01692 |

这里只各运行一次，SLAM 有线程和优化差异，不能把单次下降归结为稳定的因果收益。
完整数据见 `end_to_end/summary.json`、`end_to_end/evaluation.json` 和
`end_to_end/checked_reference_comparison.csv`；各 run 保留程序、库、配置及模型身份记录。

## 编译、回归和复现

`build_static_quality` 已完成 `ablation_sequence`、`b4_state_machine_test`、
`b4_evidence_expiry_test`、`identity_state_integration_test` 编译。
三项测试全部返回 0，覆盖模糊撤销、重新静止确认、可靠时间不刷新、
动态状态保持、身份门控、旧配置兼容、有效期和精筛/地图准入。
编译日志与结果记录见 `build.log`、`checks.json`。

固定证据回放（输出目录必须尚不存在）：

```bash
cmake -S . -B build_static_quality
cmake --build build_static_quality --target replay_b4_evidence -j2
python3 tools/diagnose_instance_state.py \
  results/instance_state_20261127_094429 \
  --replay build_static_quality/bin/replay_b4_evidence \
  --output results/instance_state_diagnosis_new_replay
```

完整序列重跑（使用原实验配置副本，仅新增开启模糊撤销）：

```bash
python3 tools/validate_b4_ambiguity_sequences.py \
  results/instance_state_20261127_094429 \
  --build-dir build_static_quality \
  --output results/instance_state_diagnosis_new_sequences
/home/aaa/.venvs/orbslam-evo/bin/python tools/evaluate_b4_ambiguity_validation.py \
  results/instance_state_20261127_094429 \
  results/instance_state_diagnosis_new_sequences
```

下一阶段应使用独立标注片段，检查点级残差分布、深度条件背景参考和多时间尺度位移，
分别校准运动证据与静止确认，再评估 D 召回、静止保留和轨迹精度。
不应在这 39 个参考样本上挑选阈值后，再把相同样本作为独立验证。
