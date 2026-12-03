# B2 高残差比例消融

`no_high_ratio_veto.yaml` 是完整的 RGB-D 开发实验配置，基于统一配置生成。
算法配置只将 `B2.Geometry.UseHighRatioMovingGate` 从 1 改为 0。
运行设置采用本次实验的 BGR 输入（`Camera.RGB=0`）、前 180 帧、不等待时间戳、
无 Viewer、保存逐点 CSV，输出到 `results/b2_motion_gate` 下的新目录。
运行入口：`python3 tools/run_config.py configs/b2_motion_gate/no_high_ratio_veto.yaml`。

新配置项：

| 配置项 | 默认值 | 作用 |
|---|---:|---|
| `B2.Geometry.HighResidualNormThreshold` | 回退到 `B2.Geometry.Decision.MovingThreshold`，再回退 3.5 | 定义逐点高残差；独立于实例残差中位数门槛 |
| `B2.Geometry.UseHighRatioMovingGate` | 1 | 是否要求运动候选满足高残差点比例门槛 |

关闭比例门槛后，`background_mad` 的运动候选仍须通过全部测量可靠性检查，
且原始残差中位数 ≥ 0.020 m、归一化残差中位数 ≥ 0.40。
比例仍然计算和记录；静态判定继续要求比例 ≤ 0.06。
这里的点级门槛保持 3.5，保证消融不会同时改变静态规则。

这两个选项控制 background-MAD 分支；`depth_matched_auc` 的最终决策规则不受其替换。
新日志尾部的 `moving_gates_evaluated` 与各 gate pass 字段描述 background-MAD 分支，
在 AUC 模式下可与 `legacy_geometry_state` 一起检查。
只有 `moving_gates_evaluated=1` 时，三个 pass 字段才表示门槛通过情况。

统一配置保留比例门槛开启。消融配置用于评估候选方案，实验结果不构成独立标注测试集验证。
