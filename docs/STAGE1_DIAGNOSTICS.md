# 阶段 1：诊断与仅位姿试点对照脚手架

依据 `results/bg_support_funnel_20261204T125150139442Z/bg_support_funnel_report.md`
与 `results/upstream_bg_depth_diag_20261205/upstream_bg_depth_diag.md`。
本阶段只增加观测、标签模板和统计，不实施 P 点放回，不计算策略收益。

## 文件与开关

- `include/Stage1Diagnostics.h`、`src/Stage1Diagnostics.cc`：只读侧车记录器与 P 分类函数。
- `src/Tracking.cc`：证据完成、fine 策略清除前、优化输入、优化结果和 RGB-D 帧完成处的条件编译调用。
- `CMakeLists.txt`：`STAGE1_DIAGNOSTICS` 默认 **OFF**；与既有 `POINT_POLICY_DIAGNOSTICS` 独立。
- `tools/summarize_stage1_diagnostics.py`：汇总、身份关联、标签接入及评估模板。
- `tools/stage1_diagnostics_test.cc`、`tools/test_stage1_diagnostics.py`：分类、CSV、身份/分母、冻结策略回归。

```bash
cmake -S . -B build_stage1_diagnostics -DSTAGE1_DIAGNOSTICS=ON
cmake --build build_stage1_diagnostics --target ORB_SLAM3 -j1
mkdir -p /tmp/orb_stage1_new_run
export ORB_STAGE1_DIAGNOSTIC_DIR=/tmp/orb_stage1_new_run
# 随后按既有命令启动 RGB-D 程序；配置与数据集均沿用冻结基线。
# 结束后：
python3 tools/summarize_stage1_diagnostics.py \
  --source /tmp/orb_stage1_new_run --output /tmp/orb_stage1_summary
```

运行时必须显式设置 `ORB_STAGE1_DIAGNOSTIC_DIR`，目录须已存在。
未设置时不打开文件；已有同名侧车文件时拒绝覆盖。
原 points/snapshots/acquisitions、B2/B3/B4、fine policy 等 CSV 格式不变。
若另需既有逐点深度邻域捕获，单独开启 `POINT_POLICY_DIAGNOSTICS=ON` 并设置
`ORB_POINT_POLICY_DIAGNOSTIC_DIR`；阶段 1 本身不依赖它。

## 输出与口径

`stage1_instances.csv` 每帧每 B4 轨迹一行，保留 lost 标记与计数。
仅当前观测且当前状态 P 进入四类互斥划分：

| p_class | 中文 | 当前几何依据 |
| --- | --- | --- |
| MEASUREMENT_UNRELIABLE | 测量不可靠 | 无当前 B2 或未满足其他三类 |
| GEOMETRY_AMBIGUOUS | 几何模糊 | AMBIGUOUS_GEOMETRIC_EVIDENCE |
| RELIABLE_STATIC_WAIT | 可靠静止等待累计 | evidenceSufficient 且 STATIC_CANDIDATE |
| RELIABLE_MOVING_OTHER | 可靠运动证据余项 | evidenceSufficient 且 MOVING_CANDIDATE |

lost 行为 NO_CURRENT_OBSERVATION，S/D 为 NOT_PENDING，不计入 P 分类。
分类独立于 B4 对模糊证据的冻结/撤销开关，不写回状态机。
几何静止是诊断证据，不能作为点或整个人物的静止真值。

低背景分为 **B2 同 ID 帧间参考点对** 与 **当前帧粗位姿背景样本** 两个独立字段，
分别与运行配置 `minBackgroundSamples`、`reliability.minBackgroundInliers` 比较。
粗位姿背景质量未启用或未计算时，coarse_quality_available=0，对应样本/低支持字段留空。
`low_depth_support` 表示 depthValidMatchCount < minValidFeatures，是深度匹配数量标签，
不是最终几何门槛失败原因；另存 validGeometryCount、depthInvalidCount、depthEdgeCount。
背景不足与深度不足可重叠，不能相加解释因果。无对应 B2 实例时支持字段留空；已存在但尚无有效帧对的实例可记录为 0，不能解读为已执行参考估计。

`local_motion_label=UNKNOWN` 为独立标签槽；moving_fraction 仅是 B2 的描述性证据，
不能自动生成局部运动真值。`semantic_boundary` 保留原 PERSON_BOUNDARY（可能也由深度边缘触发），
另从当前 B2 原始掩膜并集记录 raw_mask_inside、expanded_mask_excluded、mask_boundary_band。
掩膜带使用本次 backgroundExclusionDilateRadius 的圆盘膨胀/腐蚀差集，包含内外侧；
mask_band_radius 显式保存半径。它独立于语义边界、低支持及点真值。
无当前原始掩膜时成员字段留空，不推断所有点均为背景；作用域是 B2 提供的掩膜并集。

`stage1_features.csv` 的三个阶段：

1. pre_policy：当前帧 fine 策略清除前，覆盖进入 TrackLocalMap 的主 ORB 特征。
2. optimizer_input：支持门槛通过后的优化前关联截面。
3. optimizer_result：完成优化后的结果截面；未执行优化时没有该截面。

每行保留 sequence/map/frame、feature_index、instance/track、MapPoint ID、
outlier、bad、观测数、深度及当前策略许可。
region 为 BACKGROUND=0、INTERIOR=1、BOUNDARY=2、UNKNOWN=3；
current_state 为 STATIC=0、PENDING=1、DYNAMIC=2、UNKNOWN=3。
`depth_in_range` 使用本次 B2 配置深度范围，只作标签；不会补值或替换深度。
`map_allowed` 是现有 MAPPING 策略的只读建议，不等于已创建地图点。
实际建图结果仍应和既有 map_admission 日志核对。

`shadow_candidate` 只是“等待类 P、内部、已关联 MapPoint”的审阅池，
未增加深度/身份/历史充分性的安全承诺，也不向算法传递候选。
`optimizer_eligible` 在 optimizer_input 截面表示存在地图关联，
记录的是既有优化调用边界输入，不在优化器内部新增边或放行逻辑。
本脚手架适用于 RGB-D fine policy 路径；没有该路径时仍有实例/帧记录，
但不能把缺少逐点截面理解为候选数或存活率为零。

`stage1_frames.csv` 以采集帧身份记录跟踪状态、重定位、fine 失败、优化是否执行、
关键帧约束/尝试/创建、最终内点及 **Twc** 的平移/四元数 xyzw。
发生清空 Frame 的早退时保留采集身份，frame_identity_valid=0，位姿留空。
ATE/RPE 默认为空与 NOT_EVALUATED，不能把缺少真值解释为零误差。

## 汇总与人工标签

汇总生成 `p_class_summary.csv`：实例观测、去重帧、轨迹 ID、
pre_policy 内部特征观测/关联观测/去重 MapPoint ID。轨迹按 sequence 限定，
帧与 MapPoint 按 sequence/map 限定；各类去重计数不能相加当全局去重数。
实例包含初始化等早退帧，逐点仅覆盖存在对应截面的帧，二者分母明确区分。

`point_labels_template.csv` 中可填写：

- motion_truth：STATIC / MOVING / UNKNOWN。
- local_motion_label：LOCAL_MOVING / NO_LOCAL_MOTION / UNKNOWN。
- label_source：已知标签必填来源，不能扩展此前两次点确认到整个人物。

标签键包含 sequence/map/frame/feature_index/instance/track/MapPoint。
缺失标签始终为 UNKNOWN；重复键、错配捕获身份及无来源的已知标签会报错。

```bash
python3 tools/summarize_stage1_diagnostics.py \
  --source /tmp/orb_stage1_new_run --labels /path/to/completed_labels.csv \
  --output /tmp/orb_stage1_labeled_summary
```

`control_metrics.json` 保存候选身份分布、实际相对基线新增优化输入及存活、
背景内点保留率、两阶段新增已标运动点数/未知标签覆盖率、建图策略许可计数、
跟踪/实例状态切换及其分母、支持场景计数、输入 SHA256。
新增输入按 pre_policy 的基线许可与 optimizer_input 的同一身份关联判断；
本阶段不放行，正常新增数应为 0，新增存活率为 null。
存活必须同一完整身份在结果中存在且非 outlier、非 bad；身份变化和缺结果均不算存活。
输入 outlier 不从分母删掉，因为优化器会重判。
“零误放行”有 MOVING 即 FAIL；无新增或有未知标签为 NOT_EVALUATED；
只有实际新增全部有独立标签、优化输入均能连接基线身份且无 MOVING 才为 PASS_ON_FINITE_LABELS，不能推广为全局安全。
Map/sequence 改变是上下文切换代理计数，不冒充精确的 reset 调用次数。

`trajectory_evaluation_template.csv` 预留 baseline/run/config/GT 哈希、时间戳关联容差、
SE(3) 对齐与固定 scale=1、RPE 间隔/单位、覆盖率、ATE RMSE/median/p95、
RPE 平移/旋转、长 P 段、延迟与重复运行标识。没有真值及冻结评估规则时不填效果数值。

## 兼容性与验证

未修改 B4Config、B4 状态机、B2 阈值、FeaturePolicy 或 MapAdmission 实现。
默认静止确认仍为 6；P/D 建图许可及原关键帧门禁保持原实现。
诊断启用后有文件 I/O 开销，并读取异步建图线程可更新的 MapPoint 状态；
因此快照不等于逐门槛拒绝日志，也不承诺启用日志后多线程结果逐比特一致。
对照需冻结输入、有效配置、运行程序及标签，并保留相同开关的重复基线。

验证命令（单线程）：

```bash
cmake --build build_stage1_diagnostics --target stage1_diagnostics_test \
  fine_feature_policy_test map_admission_test keyframe_decision_guard_test -j1
python3 tools/test_stage1_diagnostics.py build_stage1_diagnostics/bin/stage1_diagnostics_test
build_stage1_diagnostics/bin/fine_feature_policy_test
build_stage1_diagnostics/bin/map_admission_test
build_stage1_diagnostics/bin/keyframe_decision_guard_test
```

下一步先采集相同基线与独立局部运动/边界/低支持标签，检查截面覆盖和身份连接，
再冻结候选规则、真值关联和 RPE 间隔。本阶段没有执行放行试点或宣称 ATE/RPE 改善。

本次检查结果（2026-12-05）：

- 单线程完成 ORB_SLAM3 完整库构建（STAGE1_DIAGNOSTICS=ON，同时兼容 POINT_POLICY_DIAGNOSTICS=ON）。
- 两开关默认 OFF 的配置检查及 Tracking 独立编译通过。
- 新增集成测试和 fine_feature_policy_test、map_admission_test、keyframe_decision_guard_test 均通过。
- 两报告引用的 14 项冻结输入 SHA256 全部一致，9 项未修改算法/诊断源码快照全部一致。
- 未运行数据集策略试点；ATE/RPE 和真实新增候选收益仍未评估。

构建与验证日志位于 `build_stage1_diagnostics/`：`build.log`、`build_final.log`、
`default_tracking_build.log`、`stage1_test.log`、`regression_exit_codes.json`、
`frozen_input_checks.json`、`unchanged_algorithm_checks.json`。
编译仍有原代码/Eigen/g2o 的既有警告（含 Tracking 的 bOK 可能未初始化警告），本阶段未扩展修改范围。
