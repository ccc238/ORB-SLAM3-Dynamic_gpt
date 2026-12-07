# 阶段 2：上游有效背景支持与弱位姿对容错

依据 `bg_support_funnel_report.md`、`upstream_bg_depth_diag.md` 与阶段 1 代码。
本次修改为默认关闭的实验实现；没有开展新数据集试跑或宣称 ATE/RPE 改善。

## 行为边界

B4 静止确认仍默认为 6，B4 状态机、P/D 建图许可、MapAdmission、fine 策略、
关键帧门禁的实现和冻结 YAML 均未修改。原始 B2 全局参考门槛仍为 50，
阶段 2 配置启用时还会拒绝低于 50 的全局参考配置。局部分箱 30 不替代全局 50。

所有 Stage2 行为和记录开关默认 0。省略全部 Stage2 配置时沿用原支持定义、
原匹配、原深度和原 B2 判定路径。记录开关独立于行为开关，可先运行 record_only。
新库和测试产物保存在独立 build 目录，不覆盖冻结运行程序。

## 改进逻辑

### 背景关联补匹配

`Stage2.BackgroundRetry.Enable=1`：原运动模型投影匹配及其原重试完成后、原 <20
早退和粗筛优化之前，对尚未关联的背景特征尝试补充已有 MapPoint 关联。

种子必须来自上一帧语义背景、非外点、非坏点，且达到 MinMapObservations；
同一 MapPoint 只尝试一次，当前已经关联的 MapPoint 不再使用。
当前目标必须是语义背景并位于本帧全部原始实例掩膜的外扩区之外。
只在已初始化的正常 RGB-D 跟踪路径尝试，恢复、重定位、新地图和 VO 路径跳过。
保留原有匹配及其索引，额外候选采用投影窗口、相邻 octave、双向最佳/次佳描述子比例、
Hamming 上限及已有有效深度时的右目坐标一致性。随后仍经过原粗筛和优化。

这条路径只重用已有地图点，不新增特征或地图点，不给 P/D、边界、UNKNOWN 目标加关联。
它不能补出 LastFrame 中根本不存在的地图种子；seeds/projected/comparisons/added
分别记录种子、有效投影、实际描述子比较和新增关联，不冒充完整匹配器拒绝链。

### 将二维位姿支持与三维测量支持分开

`Stage2.CoarseMapSupport.Enable=1`：粗位姿背景重投影样本仍要求非坏点、有效前向
地图投影、非外点和掩膜外背景；缺当前 RGB-D 深度的点额外要求较充分的已有地图观测。
这样可以使用真实的 3D MapPoint → 2D 特征约束验证粗位姿，不把 -1 当三维测量。

原样本数、内点比例、覆盖和重投影阈值保持不变，不绕过粗跟踪失败、恢复或关键帧检查。
记录 sensor_matches/samples 与 map_only_matches/samples；前者仍采用原深度范围。
MapPoint Observations 是原实现的观测计数（可能含双目权重），不能称为独立物理点或独立关键帧数。
启用该项可能让原本仅受传感器深度不足影响的当前帧通过二维质量检查，
从源头减少相邻弱帧对；B2 三维参考仍单独要求真实深度、足量点对及所启用的参考校验。

### -1 哨兵的严格背景补采样

`Stage2.DepthRecovery.Enable=1`：仅给 B2 背景观测副本补采样，必须同时启用 ReferenceGuard。
仅处理背景内点的原 mvDepth==-1；不改写 Frame::mvDepth、mvuRight、描述子或建图输入。

使用捕获的当前米制传感器深度，完整 3×3 邻域须至少有 8 个有效正深度，
同时满足既有有效比例/深度范围/深度边缘要求，且整个窗口位于全部掩膜外扩区之外。
地图点必须成熟且非坏点，重投影和补采样深度还须与地图预测一致；地图预测只作否决，
返回值始终来自实际传感器邻域。缺失、稀疏、边缘、掩膜交叉和不一致分别计数。
`depth_recovered` 表示补采样成功数，不等于最终同 ID 参考点对数。

这不能恢复报告中 7,881 次邻域也全无正深度的观测。补采样阈值和可恢复比例仍需实测，
不能将地图预测直接当作传感器深度，也不能把新增参考数视为独立传感器样本数。

### 参考稳定性与帧对校验

`Stage2.ReferenceGuard.Enable=1`：全局数量条件之外，再检查参考 median、稳健 sigma、
p95、超过固定米制尾部阈值的比例及同 ID 点对的当前帧空间覆盖。
前帧或当前帧有重复 ID 时，该 ID 的全部参考观测均排除。
该稳定性否决同时约束 background_mad 与 depth_matched_auc 分支，不能靠大的归一化
尺度把高残差背景参考变成可靠静止；实例本身的身份、候选和深度门槛也保持。

30–49 点对始终不够，即使 median 很小也不放行；其逐点残差向量、位置、两帧深度、
空间格和深度箱照样可记录，从而复核第 50 帧等高残差案例。
校验使用当前帧实际同 ID 点对的覆盖，不拿粗位姿样本覆盖代替。
当前实现记录深度箱数量和原始向量，未将秩/条件数或重采样稳定性当作已验证门槛。

`Stage2.PairGuard.Enable=1`：继续要求当前、前帧各自可靠且帧 ID 连续，额外约束真实采集
时间间隔为正且不超过 MaxGapSeconds。当前弱、前后均弱、前帧弱恢复尾部、
非连续和间隔过大分别记录；后者输出 POSE_PAIR_GAP，冻结可靠证据累计。
不会将前帧弱标记自动传播为当前弱，也不跨弱帧借用旧位姿或改写关联身份。
二维支持增强解决部分弱帧来源；仍然真正不可靠的帧对保留原有拒绝与 B4 超时机制。

## 配置

行为配置由 `DynamicDetector` 统一解析；行为开关要求 Mode=3，记录可独立使用。要求既有 B2.Reliability、FeatureSemantic、
B2 几何判定及 TwoStage.UseCoarsePoseForB2 已启用，仅支持既有非惯性 RGB-D 粗位姿路径。

| YAML 开关 | 默认 | 作用 |
| --- | --- | --- |
| Stage2.Record | 0 | 阶段 2 侧车记录，不改变判定 |
| Stage2.BackgroundRetry.Enable | 0 | 背景关联补匹配 |
| Stage2.CoarseMapSupport.Enable | 0 | 缺传感器深度的成熟 MapPoint 支持二维粗位姿质量 |
| Stage2.DepthRecovery.Enable | 0 | B2 背景副本严格补采样，依赖 ReferenceGuard |
| Stage2.ReferenceGuard.Enable | 0 | 三维参考稳定性否决 |
| Stage2.PairGuard.Enable | 0 | 可靠相邻帧对的采集时间间隔否决 |

| 参数（Stage2. 前缀省略） | 初始值 |
| --- | --- |
| BackgroundRetry.RadiusPixels / DescriptorRatio / MaxHamming | 30 / 0.70 / 50 |
| MinMapObservations | 3（最少 3） |
| DepthRecovery.AbsoluteMeters / Relative | 0.03 / 0.01 |
| ReferenceGuard.MaxMedianMeters / MaxSigmaMeters / MaxP95Meters | 0.05 / 0.05 / 0.15 |
| ReferenceGuard.TailMeters / MaxTailFraction / MinCoverage | 0.10 / 0.20 / 0.25 |
| PairGuard.MaxGapSeconds | 0.10（允许正数且不超过 0.20） |

这些是试验初始参数，不是已标定安全阈值；有效配置会输出到运行日志。
Stage2.Record 要求编译 `STAGE1_DIAGNOSTICS=ON`，并设置已有的
`ORB_STAGE1_DIAGNOSTIC_DIR` 为独立、已存在且无同名输出的目录。
不要求开启 POINT_POLICY_DIAGNOSTICS；已有逐点深度捕获可继续独立启用。

## 复用阶段 1 与新增输出

原阶段 1 CSV 列不变。Frame 的 experiment_mode 在行为开启时为 STAGE2_UPSTREAM_SUPPORT，
record_only 仍为 BASELINE_OBSERVE_ONLY。新关联另外复用 feature CSV 的
pre_background_retry/post_background_retry 阶段；另保存带粗优化尝试编号的
coarse_optimizer_input_N/result_N，覆盖最终优化前已使用过新增点的情况。
原 pre_policy、optimizer_input/result 继续保存。

新增独立文件：

- stage2_frames.csv：每帧各支持来源、补匹配数/耗时、补采样拒绝原因、前帧身份/时间、
  帧对可靠性类别、实际参考数量/残差尾部/覆盖/深度箱/重复 ID/校验结果。
  sensor_matches/map_only_matches 是最后一次粗优化的输入截面，samples 是最终粗质量截面，
  不能将二者的差全部归因于优化外点。细分当前/前帧原始质量原因可按身份连接原 coarse_pose_quality CSV。
- stage2_background_pairs.csv：不依赖 AUC 或 SaveFeatureCsv，保存进入参考估计的逐点对
  MapPoint ID、两帧像素/深度、残差向量与模长、空间格和深度箱；同一参考不会因多个实例重复输出。

Stage2 available=0 表示没有 B2 观测；参考摘要为 -1 表示没有有效统计，不能当误差数值。
MapPoint 快照仍可能受异步建图更新影响；补匹配和诊断 I/O 会改变运行时序。

```bash
cmake -S . -B build_stage2_diagnostics -DSTAGE1_DIAGNOSTICS=ON
cmake --build build_stage2_diagnostics --target ORB_SLAM3 ablation_sequence -j1
python3 tools/prepare_stage2_configs.py --baseline configs/unified_rgbd.yaml \
  --output /tmp/stage2_configs
mkdir -p /tmp/stage2_capture
# 在新的运行输出目录内，沿用冻结 vocabulary、sequence、association、帧范围和 pace：
# ORB_STAGE1_DIAGNOSTIC_DIR=/tmp/stage2_capture /absolute/build_stage2_diagnostics/bin/ablation_sequence \
#   rgbd VOCAB /tmp/stage2_configs/record_only.yaml SEQUENCE ASSOCIATION MAX_FRAMES VIEWER PACE
python3 tools/summarize_stage2_diagnostics.py --source /tmp/stage2_capture \
  --output /tmp/stage2_summary --config /tmp/stage2_configs/record_only.yaml
```

汇总复用阶段 1 四类 P、标签校验、轨迹模板和约束指标，另生成 stage2_pair_context.csv、
按当前粗位姿可靠性分段的 stage2_weak_segments.csv 与 stage2_control_metrics.json。
补匹配来源身份连接实际优化输入/输出，记录新增关联存活率；同时核对粗优化和最终优化输入，任一阶段出现新增已标运动点即失败。
未知标签或无实际新增时不报安全通过。
`stage2_labels_template.csv` 合并原 P/边界标签槽和新增背景关联标签槽，避免只检查 P 而漏掉新增背景误关联。
固定 5 cm 的高残差检索标记沿用报告口径，不冒充用户配置的参考校验结果。

## 与冻结基线对比

1. 用原冻结 YAML 在新库上运行全 OFF，并与冻结输入/程序保存的结果核对；程序、配置、
   模型、数据和关联表都记哈希。先检查默认兼容性，再开展行为对照。
2. 使用生成的 record_only 配置补齐新侧车记录，重复基线确认日志时序影响。
   输出目录始终独立，不重跑进冻结目录，也不覆盖原程序。
3. retry、map_support、reference_guard、pair_guard 分别单开；depth_recovery 与其必需的
   reference_guard 配对，对照 reference_guard 单开以区分作用；最后检查 combined。
   生成的 off 配置无新记录，仅用于默认路径复现，不用于需要 stage2 CSV 的汇总。
4. 比较逐帧背景原关联/新增关联、传感器/地图二维支持、真实三维点对、30–49 高残差帧、
   当前弱连续段和恢复尾部。观测数、帧数、轨迹及 MapPoint 去重不能混用。
5. 填写独立 STATIC/MOVING 和局部运动标签，按同身份核对补匹配新增优化输入与内点，
   新增已标运动观测在输入和结果两阶段都必须为 0；未知覆盖仍不得报安全通过。
6. 使用相同真值、SE(3) 无尺度对齐、时间戳容差和预先固定的 RPE 间隔评估 ATE/RPE，
   单列长弱/P 段、失败/重定位/地图上下文变化、建图约束和耗时；做重复运行。
   `--control BASELINE_CAPTURE` 可按相同采集时间戳比较覆盖/跟踪/关键帧事件，
   不做插值、不代替轨迹误差评估；ATE/RPE 字段继续保留 NOT_EVALUATED。

## 修改文件与验证

- `include/Deep/Stage2Config.h`、`include/Stage2Types.h`：默认关闭配置、校验及独立记录结构。
- `include/Stage2BackgroundSupport.h`、`src/Stage2BackgroundSupport.cc`：背景补匹配、测量补采样、
  地图/传感器支持与帧对检查函数。
- `include/Deep/DynamicDetector.h`、`src/Deep/DynamicDetector.cc`：统一 YAML 解析与依赖校验。
- `include/Tracking.h`、`src/Tracking.cc`：上游接入、真实深度副本及支持分母记录。
- `include/B2MotionEvidence.h`、`src/B2MotionEvidence.cc`、`src/B3SemanticGeometryFusion.cc`：
  参考向量/尾部/覆盖、重复 ID、帧对与稳定性否决及诊断原因传递。
- `include/Stage1Diagnostics.h`、`src/Stage1Diagnostics.cc`、`tools/summarize_stage1_diagnostics.py`：
  复用侧车记录及明确实验模式。
- `tools/prepare_stage2_configs.py`、`tools/summarize_stage2_diagnostics.py`：配置对照与汇总。
- `tools/stage2_background_support_test.cc`、`tools/test_stage2_diagnostics.py`、`CMakeLists.txt`：构建和回归检查。

```bash
cmake --build build_stage2_diagnostics --target stage2_background_support_test stage1_diagnostics_test \
  b2_reliability_test b4_state_machine_test b4_evidence_expiry_test fine_feature_policy_test \
  map_admission_test keyframe_decision_guard_test -j1
python3 tools/test_stage2_diagnostics.py build_stage2_diagnostics/bin/stage2_background_support_test
python3 tools/test_stage1_diagnostics.py build_stage2_diagnostics/bin/stage1_diagnostics_test
```

本次验证结果（2026-12-05）：

- 单线程完成完整 ORB_SLAM3 构建；增量构建包含最新改动和八个测试目标。
- 阶段 1、阶段 2 集成测试及六个原有 B2/B4/fine/建图/关键帧测试全部通过。
- STAGE1_DIAGNOSTICS 与 POINT_POLICY_DIAGNOSTICS 均默认 OFF 的配置下，Tracking 与 DynamicDetector 编译通过。
- 7 项受保护源码/冻结配置与阶段 2 开始前逐字节一致；两报告引用的 14 项冻结输入 SHA256 全部一致。
- 编译仍有原代码与 Eigen/g2o 的既有警告；未将其扩展为本阶段无关修改。
- 未运行新数据集试点；实际支持提升、ATE/RPE、长弱段缩短及真实运动标签上的零误放行仍待同输入对照。

验证材料位于 `build_stage2_diagnostics/`：`validation_summary.json`、`preservation_checks.json`、
`test_exit_codes.json`、各测试日志、`build.log`、`build_tests.log`、`default_compile.log`。
`comparison_configs/manifest.json` 保存已生成的 8 组对照配置及其哈希；没有执行这些配置的序列运行。
