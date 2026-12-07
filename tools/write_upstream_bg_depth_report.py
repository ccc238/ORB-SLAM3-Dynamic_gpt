#!/usr/bin/env python3
"""Create the diagnostic narrative and code/log evidence inventory."""
import csv
import json
from pathlib import Path


ROOT=Path('results/upstream_bg_depth_diag_20261205')
D=ROOT/'statistics'


def read(p):
    with p.open(newline='') as f:return list(csv.DictReader(f))


def write(name,rr):
    with (D/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rr[0]));w.writeheader();w.writerows(rr)


inventory=[
 ('Original map association','DIRECT_SNAPSHOT_WITH_MASK_BOUNDS','points.csv pre_coarse: has_map_point, map_point_id, region','src/Tracking.cc:2033','Raw-mask background counts exact; 3px exclusion membership per feature absent'),
 ('Actual optimizer branch','DIRECT_LOG','coarse_feature_filter: branch, coarse_matches_before/after, coarse_inliers, fallback','src/Tracking.cc:2022','All 169 use motion_model; counts cover all semantic regions, not descriptor attempts'),
 ('Motion-model source pool','CODE_ONLY_WITH_SNAPSHOT_PROXY','Previous pre_pose_optimization IDs available; actual final LastFrame input absent','src/ORBmatcher.cc:1701','LastFrame map associations and nonoutlier flags seed projection; proxy cannot yield actual support attrition'),
 ('Projection frustum and image bounds','CODE_ONLY','Per-point predicted coordinates exist for associated outputs only','src/ORBmatcher.cc:1716','Counts of behind-camera/outside-image rejected candidate map points absent'),
 ('Window and octave search','CODE_ONLY','No per-attempt window/radius/empty-window counter','src/Tracking.cc:4168; src/ORBmatcher.cc:1738','RGBD th=15 times scale; retry at 30 if first search <20; actual retry not reliably recorded'),
 ('Stereo consistency','CODE_ONLY','depth_m present; mvuRight and reject counter absent','src/ORBmatcher.cc:1756','When mvuRight>0, right projection consistency required; nonpositive current depth is not a direct blanket projection rejection'),
 ('Descriptor threshold','CODE_ONLY','Descriptor arrays and best/second distance/reject counters not captured','src/ORBmatcher.cc:1765','This motion-model overload uses TH_HIGH=100; do not assume mfNNratio=0.9 is a Lowe-ratio gate here'),
 ('Orientation consistency','CODE_ONLY','Angles/histogram reject counts absent','src/ORBmatcher.cc:1869','Only three dominant rotation bins retained; no measured contribution'),
 ('Reference-keyframe BoW','CODE_PATH_NOT_USED_BY_TARGET169','Entire run has one reference_keyframe optimizer row (frame1)','src/Tracking.cc:4010; src/ORBmatcher.cc:224','BoW same-node + TH_LOW=50 + ratio0.7; cannot attribute target169 losses to this gate'),
 ('Local-map visibility','CODE_PATH_LATER_STAGE','mvpLocalMapPoints/frustum/nToMatch reject counters absent','src/Tracking.cc:4247; src/Tracking.cc:4812','Local map search occurs after coarse B2; cannot conflate its frustum gates with coarse matching'),
 ('ORB extraction totals','DIRECT_AGGREGATE','dynamic_frontend: raw_fast, final_orb, person_main_orb','src/TrackingDiagnostics.cc:71','Extraction totals are not visible-map candidates or independent map support'),
 ('Map admission totals','DIRECT_AGGREGATE_OTHER_SCOPE','map_points_created, map_candidates_total, map_counts_scope','src/TrackingDiagnostics.cc','SOURCE_KEYFRAME_FRAME accounting does not supply current-frame visible map coverage'),
 ('RGBD single-pixel depth','CODE_PLUS_DIRECT_FIELD','points.csv depth_m=-1 or positive meter values','src/Frame.cc:1069','-1 is sentinel; original zero/negative/NaN inputs not distinguishable from it'),
 ('Metric conversion','CODE_PLUS_CONFIG','effective_config: RGBD.DepthMapFactor=5000','src/Tracking.cc:1822','Input depth converted to float meters before Frame; cannot infer scale error from missing depth'),
 ('Background depth bounds','DIRECT_FIELD_PLUS_MASK_BOUNDS','mvDepth finite and 0.3..5m; background_samples and invalid counters','src/Tracking.cc:2178','Map bad/observation flags mutable; per-filter runtime counters unavailable'),
 ('Camera-coordinate validity','DIRECT_COMPOSITE_COUNTER_AND_CODE','background_pose_invalid=0 for target169','src/Tracking.cc:2184','Camera z and finite projection checks follow depth gate; not the same as measured depth range'),
 ('3x3 neighborhood diagnostics','DIRECT_DIAGNOSTIC_ONLY','depth_quality_reason, valid_samples, median, spread','include/DepthNeighborhood.h:22','Uses rounded center and neighborhood; coarse sample gate does not apply it'),
 ('B2 frame-pair residual reference','DIRECT_SUMMARY_ONLY','background_sample_count, median_r3d, sigma_r3d','src/B2MotionEvidence.cc:918','No per-pair IDs/residual vectors/depth bins/spatial coverage in this frozen capture')
]
write('matching_depth_evidence_inventory.csv',[dict(subject=x[0],evidence_level=x[1],available=x[2],code=x[3],limit=x[4]) for x in inventory])
gaps=[
 ('Exact matching funnel','Actual LastFrame input MapPoint IDs/flags, replacements, projection validity, image bounds, octave/window candidates, descriptor distance, orientation rejection','Per-stage tried/kept/rejected counts on the same background definition; no attribution from current unmatched count alone','NOT_AVAILABLE'),
 ('Input depth provenance','Original raw depth raster and invalid-value codes, RGB/depth timestamps, registration and scale metadata, exact sampled floor pixel','Separate missing raw input from sentinel mapping and positive depth range; compare same pixel/units','NOT_AVAILABLE_IN_CAPTURE'),
 ('Mask boundary','Per-feature membership outside both raw and 3px dilated masks','Exact denominator and loss counts; current report uses verified bounds','BOUNDS_ONLY'),
 ('B2 paired geometry','Per-pair current/previous IDs, pixels, depths, residual vectors, duplicate resolution, depth-bin and spatial coverage','P50/P90/P95/max, tail fractions, direction coherence, geometric rank/conditioning, time gap, two-frame mask support','SUMMARY_ONLY'),
 ('Reference stability','Per-pair sample and independent motion labels; fixed selection/control partitions','Median/MAD stability under deletion/resampling, effective count, depth/space stratification; compare 30-39/40-49 to 50-59/60+ on matched contexts','NOT_AVAILABLE'),
 ('Pose-pair check','Two coarse estimates, shared support/fit dependency, independent pose or geometric cross-check','Current/previous gates, exact dt, shared-ID support, background 2D and 3D agreement; no automatic continuation through weak pose','PARTIAL_CONTEXT_ONLY'),
 ('Downstream controls before a future authorized trial','Frozen motion/static labels, actual optimizer entry/exit identities, unchanged mapping eligibility, same-sequence GT','Zero newly admitted labelled motion, new-point inlier survival and original-background retention, ATE/RPE and tracking coverage/failures; no effects measured now','FUTURE_METRICS_ONLY')
]
write('prerequisite_gaps_and_controls.csv',[dict(topic=x[0],missing_or_needed=x[1],control_metrics=x[2],current_status=x[3]) for x in gaps])
s=json.loads((D/'summary.json').read_text())
high=read(D/'high_residual_top_cases.csv')
high=[r for r in high if r['rank_metric']=='background_median_r3d_m' and int(r['rank'])<=4]
high_table='\n'.join(f"| {r['frame_id']} | {r['background_pair_count']} | {int(r['instance_observations'])} | {100*float(r['background_median_r3d_m']):.3f} | {100*float(r['background_sigma_r3d_m']):.3f} | {float(r['current_coarse_reprojection_px']):.3f}/{float(r['previous_coarse_reprojection_px']):.3f} | {1000*float(r['dt_s']):.3f} |" for r in high)
text=f'''# 上游背景关联与深度支持诊断

日期：2026-12-05。对象：现有 `fr3_walking_xyz` 冻结运行。仅读取仓库中的已有日志与源码，新增本报告、CSV 和分析脚本；未修改原 SLAM 算法、配置、阈值或点放行策略，未重建/执行原 SLAM 运行库，未开展位姿试点。

## 结论及证据边界

1. 169 帧上游粗匹配全部走运动模型投影匹配。原始掩膜外背景未关联是 **129,211 次特征观测**；转换到外扩 3 像素背景后，只能界定为 **122,805–124,627 次**。日志能确认结果，不能分摊到窗口、描述子、可见地图或上一帧各环节。
2. 原始掩膜外背景内点的 8,106 次非正深度字段全部是 **-1 哨兵**，其中 7,881 次在捕获米制深度图的诊断 3×3 窗口内也没有任何有限正深度。原始输入 0、负数、NaN 等可能被折叠到相同哨兵；不能据此确定传感器原因。
3. 深度不足与三段长弱帧高度共现，但只证明时间和数量上的聚集，不证明它们由同一个物理原因造成，也不证明上下游反馈强度。
4. 30–49 点对区间的高残差不能只用点数解释；第 50 帧表现为普通时间间隔、两帧粗位姿二维门槛均通过，但背景三维参考剧烈变大。现有摘要不足以定位到具体坏点、深度层或方向退化。

所有“次”均为逐帧观测次数；同一个点可以跨帧重复出现。帧、帧对、去重帧参考和实例观测分别报告。MapPoint ID 是日志标识，不等于独立物理点；轨迹 ID 不等于独立人物。

## 1. 原始匹配后的地图关联不足

### 1.1 可以直接统计的结果

复核 [既有漏斗报告](../bg_support_funnel_20261204T125150139442Z/bg_support_funnel_report.md) 的同一 169 帧，逐点结果一致：

| 集合/阶段 | 观测总数 | 证据层级 |
| --- | ---: | --- |
| 原始掩膜外语义背景 | 141,674 | 逐点日志直接计数 |
| 其中原始匹配已有地图关联 | 12,463 | pre_coarse 直接计数 |
| 其中原始匹配没有地图关联 | 129,211 | pre_coarse 直接计数 |
| 外扩 3 像素后背景 | 135,268 | coarse_pose_quality 直接计数 |
| 外扩后已关联 | 10,641–12,463 | 缺逐点外扩成员标记，按集合界限推导 |
| 外扩后未关联 | 122,805–124,627 | 上述界限推导 |

169 帧的优化分支均为 `motion_model`，没有参考关键帧分支或粗筛回退。全区域 `coarse_matches_before` 最小/中位/最大为 **34/67/208**；原始背景已关联中位数为 66。全区域匹配数不能冒充背景候选尝试数，粗筛后计数也不能当成描述子通过率。

### 1.2 代码路径与未记录的拒绝环节

| 环节 | 当前代码条件 | 冻结日志能否分摊流失 |
| --- | --- | --- |
| 上一帧种子支持 | 遍历 LastFrame 中有 MapPoint 且不是外点的条目 | 实际 LastFrame 输入数组未捕获，不能得到确切种子数 |
| 投影有效/画幅 | 依据当前预测位姿投影，检查相机前方及图像界限 | 无越界、负深度等逐候选拒绝计数 |
| 窗口/尺度 | RGB-D 基础 `th=15`，乘上一帧 octave 的尺度；依据前后向运动限制 octave | 无逐窗候选数和空窗口计数 |
| 放大窗口重试 | 首次匹配少于 20 时清空关联，再以 `2*th=30` 搜索 | 无可靠的逐搜索尝试日志，不能从最终数量排除重试 |
| 占用/右投影一致性 | 已有有效地图关联的位置跳过；若 `mvuRight>0`，检查右投影误差 | 无各条件拒绝计数 |
| 描述子 | 当前运动模型重载取最小 Hamming 距离，要求 ≤ TH_HIGH=100 | 没有描述子数组、距离分布及拒绝计数 |
| 方向一致性 | 仅保留三个主要旋转直方图 bin | 无被删除的点数及身份 |

代码：[运动模型入口](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:4144)、[投影匹配重载](/home/aaa/ORB-SLAM3_original0/src/ORBmatcher.cc:1681)。虽然构造 matcher 时传入 0.9，此重载没有直接执行 Lowe 0.9 比率门槛；不能用该参数解释本组流失。

参考关键帧路径使用 BoW 同词袋节点、Hamming≤50、0.7 比率及方向一致性，但本组 169 帧没有走该分支。全冻结运行只有第 1 帧记录了参考关键帧优化，不能把 BoW 条件说成这 169 帧的实际拒绝来源。[参考路径](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:4010)。

局部地图的 `isInFrustum`、距离不变性、视角和本地图投影搜索出现在 `TrackLocalMap → UpdateLocalMap → SearchLocalPoints`，位于粗位姿/B2 之后。它们会影响后续状态及未来帧支持，但不是本次 pre_coarse 的同一轮过滤，不能据其代码直接把上游损失归因于局部地图覆盖。[阶段位置](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:4247)、[局部搜索](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:4812)、[视锥实现](/home/aaa/ORB-SLAM3_original0/src/Frame.cc:595)。

`raw_fast/final_orb` 是提取总量；`map_points_created/map_candidates_total` 是特定源关键帧建图口径。二者都不能替代“此帧实际可见并尝试匹配的地图点数”。完整字段/代码清单见 [matching_depth_evidence_inventory.csv](./statistics/matching_depth_evidence_inventory.csv)。

### 1.3 上一帧支持的可观测上下文

上一帧 `pre_pose_optimization` 捕获中不同 MapPoint ID 数中位数为 304，当前 pre_coarse 原始背景不同 ID 的跨帧计数之和为 12,334，其中 12,282 在相邻上一帧上述捕获中出现。这里的“和”是逐帧 ID 出现次数，尚未全局去重。

这只能说明当前匹配结果与相邻捕获的 ID 大多重叠。上一帧捕获发生在第二次精策略应用/最终优化之前，而真正 LastFrame 还经过最终优化、VO/外点清理、可能建图与替换更新；所以 **304→66 不是可使用的上游留存率**，也不能把差值当作上一帧支持损失。CSV 显式设置 `previous_snapshot_is_actual_lastframe_input=0`。[帧末清理](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:3481)、[LastFrame 更新](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:3562)。

### 1.4 未关联与当前深度的关系

原始掩膜外的 129,211 次未关联观测中，深度为 -1 的有 **71,105 次**、大于 5 m 的有 **11,412 次**、0.3–5 m 的仍有 **46,694 次**。这是关联结果与深度字段的交叉分布，不是因果分摊。

当前帧缺少正深度不会让此运动模型重载无条件拒绝该 ORB 特征；无有效右坐标时跳过的是右投影约束，仍可做描述子关联。当前深度不足可以直接阻断后续背景位姿样本，但不能解释成这些未关联点全都先被“无深度门槛”删除。历史深度是否影响建图覆盖，需要实际历史建图与可见候选日志，本轮没有验证。

## 2. 非正深度与范围过滤

### 2.1 哨兵、输入值、投影检查和邻域检查的区别

[Frame::ComputeStereoFromRGBD](/home/aaa/ORB-SLAM3_original0/src/Frame.cc:1069) 将深度和右坐标初始化为 -1，仅当采样值 `d>0` 才写入深度。因此输入 0、负数、NaN 等均可能保留为 -1；正无穷则可能写入后被有限性过滤。本捕获没有记录原输入像素值，不能由“日志无 0/NaN”推出输入无 0/NaN。

进入 Frame 前，深度按配置因子 5000 转换成 float 米值；这不包含相机位姿变换。[米制转换](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:1822)。背景样本先要求 `mvDepth` 有限且位于 0.3–5 m，再检查非坏点、有关键帧观测、非外点及有限相机投影。相机变换的 z>0 与测得深度的有效范围是两道不同条件；169 帧的 `background_pose_invalid` 全为 0。[样本构造](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:2178)。

诊断中的 [InspectDepthNeighborhood](/home/aaa/ORB-SLAM3_original0/include/DepthNeighborhood.h:22) 检查的是四舍五入中心附近 3×3 有限正深度数量、中位数、范围和跨度；**粗位姿样本门槛没有调用它**，不能把日志的 DEPTH_EDGE/DEPTH_MISSING 当作该粗门槛实际执行的拒绝原因。

### 2.2 分布与可证界限

逐点捕获的原始掩膜外背景内点共 10,154 次，比外扩后粗跟踪背景内点 10,116 次多 38 次。逐点外扩成员仍未知，因此两种分母分别列出：

| 深度字段类别 | 原始掩膜外内点观测 | 外扩后背景内点数量界限 | 原始掩膜外涉及帧数 |
| --- | ---: | ---: | ---: |
| 恰为 -1 | 8,106 | 8,068–8,104 | 169 |
| 恰为 0 | 0 | 0 | 0 |
| 其他负数 | 0 | 0 | 0 |
| 非有限字段 | 0 | 0 | 0 |
| 正数但 <0.3 m | 0 | 0 | 0 |
| >5 m | 42 | 42 | 15 |
| 0.3–5 m | 2,006 | 1,970–2,006 | 168 |

42 次超上限深度实际在 **6.889–8.212 m**，涉及第 162、164、299–305、307–310、530、605 帧；其中 38 次集中在 299–310 的两段背景样本不足区间。范围外不是非正输入，两者不能混为“深度缺失”。

各类别上下界不是可相加的精确分摊。结合逐帧联合流失约束，10,116→1,985 的 8,131 次流失中，深度不合格可界定为 **8,110–8,130 次**；不能把这些联合数量再与哨兵/超范围数量重复相加。

### 2.3 3×3 旁证、像素采样与空间聚集

8,106 次 -1 观测的诊断邻域结果为：DEPTH_MISSING **7,881**、邻域支持不足 **202**、邻域超范围 **11**、深度边缘 **3**、OK **9**。其中 DEPTH_MISSING 在当前实现中表示该窗口没有任何有限正深度，约占这组 -1 的 **97.22%**。这直接支持“捕获米制深度图的这些局部位置缺少正深度数据”，不识别传感器故障、注册错误、遮挡或其他输入侧物理原因。

Frame 的单点采样将正坐标隐式转换为整数（截断），诊断邻域中心使用 `cvRound`。8,106 次中 **5,289 次**按最近偶数舍入与截断会落到不同像素，没有恰好半像素的样本。这只是采样口径差异，不是已测出的错误贡献。只有 9 次 -1 同时邻域 OK，也不能据此宣称这 9 次能替换深度后安全使用；深度副本中未保存的精确输入中心值及完整邻域矩阵仍是核对缺口。

在 640×480 画幅按 4×3 分格的原始掩膜外 -1 观测中，顶部一行 y<160 有 **6,507/8,106（80.27%）**；各格的曝光数和背景可见区域不同，这不是像素缺失概率。octave 0–7 均有 -1，不是单一尺度现象。逐点位置、格子和 octave CSV 已提供，未凭位置猜测墙面或人物身份。

169 帧每帧原始掩膜外 -1 内点数为 **4–150，中位数 42**；无效深度比例中位数 **83.58%**，范围 12.90%–100%。169 帧在时间上形成 **21 个连续子段**，不能与所有弱帧的 18 段混用。

| 长弱段中属于“背景样本不足”的子集 | 帧数 | 粗背景内点观测 | 有效样本观测 | 原始掩膜外 -1 观测 | 外扩后 -1 界限 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 162–212 内的子集 | 35 | 1,287 | 552 | 734 | 729–734 |
| 525–613 内的子集 | 64 | 3,436 | 581 | 2,864 | 2,850–2,864 |
| 660–713 全段 | 54 | 3,598 | 481 | 3,123 | 3,104–3,121 |

表中只取 169 帧目标子集；其他弱原因帧未混入该漏斗。完整按段统计另列所有弱帧的深度上下文，初始化第 0 帧没有逐点捕获时明确留空，未填成 0。

## 3. 长弱段的演变与帧对连带

全 827 帧有 230 个自身门槛失败的弱帧，形成 18 段。P/POSE_WEAK 共 272 次实例观测、211 个去重帧对；242 次前后均弱对应 186 个帧对，当前恢复后仅受前帧连带阻断的为 16 次、13 个帧对。其余为弱段起点/孤立当前弱 12 次，以及初始化无前帧 2 次。

| 弱段 | 起点及背景样本 | 段内演变 | 恢复后的帧对尾部 |
| --- | --- | --- | --- |
| 525–613，89 帧 | 525 背景重投影高，样本45；524仍可靠、样本64 | 内部88帧全部形成前后均弱的 P 观测88次；64帧样本不足，其他帧为重投影高或粗筛回退数量不足；内部样本中位数7 | 614自身可靠、样本30，但1次 P 因613弱而继续被阻断 |
| 660–713，54 帧 | 660样本27，前帧659可靠、样本33；本帧2次 P | 661–713均因样本不足；53帧形成107次前后均弱实例观测，样本中位数7 | 714自身可靠、样本32，2次 P 受713连带 |
| 162–212，51 帧 | 162样本23，前帧161可靠、样本52 | 内部50帧有34帧样本不足、11帧粗筛内点不足、5帧粗筛匹配不足；内部样本中位数14；其中33个帧对出现 P/POSE_WEAK 33次 | 213自身可靠、样本32，1次 P 受212连带 |

表中“没有 P/POSE_WEAK 输出”不等于该帧位姿可靠：例如某些弱帧没有当前检测实例，或实例已为 S。三段内部共贡献 228/242 次前后均弱观测。逐帧自身失败与“前帧弱导致帧对失效”分别记录；前者不能被后者替代。不能声称单帧弱标记自动将后续自身位姿变弱，亦不能从连续性证明某个物理原因或反馈环路。

第 524 帧还具有低支持的高残差背景参考（21 点对、median 5.056 cm），随后525进入弱段；这是可追踪的时间邻接，**不是已验证的触发因果**。

## 4. 30–49 背景参考高残差案例

背景参考不足的 187 次 P 实例观测共享 **151 个按帧去重参考**；30–49 子集为 **161 次观测/131 个参考帧**。相邻帧仍可能共享同 MapPoint，故“按帧去重”也不表示统计独立。

本轮用“参考 median>5 cm 或稳健 sigma>5 cm”作为便于检索的描述标签，**不是新门槛或校准规则**。151 帧中符合任一条件的有 4 帧、对应5次背景不足实例观测；30–49 子集中为3帧、4次观测：50、83、111帧。sigma 是 `max(1.4826×MAD,1 cm)`，不能当普通标准差。

| 帧 | 点对数 | 背景不足实例观测 | median（cm） | sigma（cm） | 当前/前帧粗重投影（px） | 帧间隔（ms） |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
{high_table}

这些案例前后两帧均通过已有粗位姿可靠性门槛。第50帧当前/前帧有效粗背景样本为95/82、覆盖为6/12与8/12，但这些不是同ID帧间点对的覆盖。其前后演变是：49帧55点对、median2.086cm、sigma1.447cm；50帧44点对、median10.088cm、sigma10.242cm；51帧55点对、median1.691cm、sigma1.071cm。普通约32ms间隔不支持把此例直接归因为超长帧间隔；二维门槛通过也不能证明三维参考紧致。

B2 用当前与上一帧非外点、范围内深度、两帧掩膜外同 ID 观测构造残差；此路径不是对世界地图坐标误差的直接检测，也不等于每帧粗背景样本。全局至少50与深度局部分箱至少30是两种条件。全局参考不足时归一化分支被阻断，不能凭现有总体 median/sigma 计算局部分层后的实例判定。[B2参考实现](/home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc:918)、[归一化条件](/home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc:1025)。

没有逐点背景参考输出，无法核对这些高残差到底来自少数尾部点、整体深度偏移、对应不一致或几何退化。大 median/sigma 通过归一化公式可能改变残差尺度，这是公式事实；并未证明这些案例在放宽后一定误判静止或运动。

## 5. 后续分层参考/位姿对校验前必须补齐的证据

当前只列前置条件与对照指标，不采集新运行、不调整门槛、不试放点。

| 目的 | 必须核对的数据缺口 | 对照指标 |
| --- | --- | --- |
| 分摊原始匹配损失 | 真正LastFrame种子及替换记录、每候选投影/画幅/窗/尺度/描述子/方向拒绝 | 同一候选分母的逐级尝试/留存数，分背景掩膜口径；不能以现有结果反推每级原因 |
| 确认深度输入来源 | 原始深度值及无效编码、注册、RGB/深度时间戳、米制缩放、精确采样坐标 | 中心缺失/邻域缺失/正深度超范围分别计数；不把3×3通过直接当深度可替代许可 |
| 分层参考是否稳定 | 每点对ID、两帧像素/深度、残差向量、重复ID处理、空间和深度分箱支持 | median/MAD及尾部、残差方向、有效样本数与秩/条件数；删一或重采样稳定性；匹配上下文的30–39/40–49与50–59/60+对照 |
| 校验位姿对 | 两帧独立可靠性、准确dt、共同拟合支持与共享ID、独立几何或位姿参照 | 同时检查2D和3D一致性、恢复帧尾部及长弱段；考虑共享拟合支持导致的相关性 |
| 未来获准试点时检验收益 | 冻结候选规则和局部运动标签、实际优化入/出身份、真值轨迹和覆盖 | 零新增已标运动点放行、新增候选内点存活率、原背景保留率、ATE/RPE、跟踪失败/重置与耗时；本轮全部无新策略效果数据 |

现有个别STATIC确认仅限此前展示的两个点观测，不扩展为上述高残差参考点或全部P的真值。不能以降低P比例代替精度/安全性验证，也不能将B2的50直接换成粗位姿的30。

## 6. 文件索引、复现与保护

- [上游169帧计数与上一帧快照上下文](./statistics/upstream_matching_target169.csv)、[分布](./statistics/upstream_matching_distributions.csv)、[证据层级清单](./statistics/matching_depth_evidence_inventory.csv)。
- [深度逐观测](./statistics/target169_raw_background_inlier_depth_observations.csv)、[类别总表](./statistics/depth_category_summary.csv)、[逐帧分布](./statistics/depth_frame_distribution.csv)、[空间/octave](./statistics/depth_spatial_octave_distribution.csv)、[邻域交叉表](./statistics/depth_category_vs_neighborhood_quality.csv)。
- [169目标帧的21个子段](./statistics/target169_segments_depth.csv)、[230弱帧的18段](./statistics/weak230_segments_depth.csv)、[长弱段演变](./statistics/long_weak_segment_evolution.csv)、[逐帧弱与B2上下文](./statistics/weak_and_B2_frame_evolution.csv)。
- [高残差检索计数](./statistics/high_residual_descriptive_counts.csv)、[median/sigma排名案例](./statistics/high_residual_top_cases.csv)、[第50帧前后上下文](./statistics/frame50_B2_context.csv)、[前置缺口和指标](./statistics/prerequisite_gaps_and_controls.csv)。排名表同一帧可能在两个排序中重复，不能直接数行当案例帧数。
- [复现命令](./analysis_command.txt)、[输入哈希](./statistics/input_sha256.json)、[保护核对](./preservation_checks.json)、[统计核对](./validation.json)。分析脚本和相关源码快照在 `sources/`。

本轮只读取现有捕获中的米制深度字段和邻域摘要，未访问仓库外的数据集原始深度图。初始化帧无逐点捕获时留空；上下界单独标识；算法、配置和原运行程序哈希均需在交付前核对。精确根因的缺口已保留，没有用代码可能性填成已证实因果。
'''
(ROOT/'upstream_bg_depth_diag.md').write_text(text)
print(ROOT/'upstream_bg_depth_diag.md')
