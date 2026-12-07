#!/usr/bin/env python3
"""Write a Markdown report from the completed frozen-log statistics."""
import argparse
import csv
import json
from pathlib import Path


def rows(p):
    with p.open(newline='') as f:
        return list(csv.DictReader(f))


def write(p, rr):
    with p.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rr[0]));w.writeheader();w.writerows(rr)


def main():
    p=argparse.ArgumentParser();p.add_argument('output',type=Path);a=p.parse_args()
    root=a.output.resolve();d=root/'statistics_release';s=json.loads((d/'summary.json').read_text())
    funnel=rows(d/'bg_funnel_169_frames.csv')
    total=lambda key:sum(int(r[key]) for r in funnel)
    raw=total('raw_semantic_background');bg=total('background_features')
    bmatch=total('background_pose_matches');sample=total('background_pose_samples')
    alo=total('original_bg_associated_lower');ahi=total('original_bg_associated_upper')
    chronological=[
        dict(stage='raw_mask_background',retained_lower=raw,retained_upper=raw,loss_lower=0,loss_upper=0,retention_lower=1,retention_upper=1),
        dict(stage='outside_3px_dilated_mask',retained_lower=bg,retained_upper=bg,loss_lower=raw-bg,loss_upper=raw-bg,retention_lower=bg/raw,retention_upper=bg/raw),
        dict(stage='original_matching_associated',retained_lower=alo,retained_upper=ahi,loss_lower=bg-ahi,loss_upper=bg-alo,retention_lower=alo/bg,retention_upper=ahi/bg),
        dict(stage='preoptimizer_map_observation_depth_joint',retained_lower=bmatch,retained_upper=bmatch,loss_lower=alo-bmatch,loss_upper=ahi-bmatch,retention_lower=bmatch/ahi,retention_upper=bmatch/alo),
        dict(stage='postoptimizer_valid_samples',retained_lower=sample,retained_upper=sample,loss_lower=bmatch-sample,loss_upper=bmatch-sample,retention_lower=sample/bmatch,retention_upper=sample/bmatch)]
    assert all(int(r['background_pose_samples'])<=int(r['background_pose_matches']) for r in funnel)
    write(d/'bg_chronological_count_funnel.csv',chronological)
    cases=[
        dict(diagnostic_class='MEASUREMENT_UNRELIABLE',sequence='full_walking',track_id=27,first_frame=518,last_frame=617,observations=100,evidence='90 POSE_WEAK + 10 INSUFFICIENT_BACKGROUND_REFERENCE',truth_scope='No whole-instance motion truth inferred'),
        dict(diagnostic_class='GEOMETRY_AMBIGUOUS',sequence='full_walking',track_id=0,first_frame=54,last_frame=61,observations=8,evidence='8 AMBIGUOUS_GEOMETRIC_EVIDENCE',truth_scope='Measured intermediate region, not confirmed moving'),
        dict(diagnostic_class='RELIABLE_STATIC_WAIT',sequence='full_walking',track_id=34,first_frame=751,last_frame=752,observations=2,evidence='Ns=3,4; reliable static; S at frame 754 Ns=6',truth_scope='User confirmed only feature 902/899, MapPoint 28720; no runtime optimization validation'),
        dict(diagnostic_class='RELIABLE_MOVING_OTHER',sequence='full_walking',track_id=1,first_frame=30,last_frame=30,observations=1,evidence='GEOMETRY_MOVING_EVIDENCE',truth_scope='Reliable-moving remainder is not merged into the requested three classes')]
    write(d/'P_typical_cases.csv',cases)
    stats=rows(d/'b2_reference_bin_statistics.csv')
    def get(unit,bn,metric):return next(r for r in stats if (r['unit'],r['reference_bin'],r['metric'])==(unit,bn,metric))
    table=[]
    for bn in ('01-29','30-39','40-49','30-49'):
        n=get('unique_frame',bn,'background_pair_count'); m=get('unique_frame',bn,'background_median_r3d_m');sig=get('unique_frame',bn,'background_sigma_r3d_m')
        obs=get('instance_observation',bn,'background_pair_count')['n']
        table.append(f"| {bn} | {obs} | {n['n']} | {float(m['median'])*100:.3f} | {float(sig['median'])*100:.3f} | {float(m['maximum'])*100:.3f} | {float(sig['maximum'])*100:.3f} |")
    cls=[]
    names={'MEASUREMENT_UNRELIABLE':'测量不可靠','GEOMETRY_AMBIGUOUS':'几何模糊','RELIABLE_STATIC_WAIT':'可靠静止等待累计','RELIABLE_MOVING_OTHER':'可靠运动证据（另列余项）'}
    for seq in ('full_walking','full_sitting'):
        for cat in names:
            rr=[r for r in s['P_classes'] if r['sequence']==seq and r['diagnostic_class']==cat]
            if not rr:continue
            r=rr[0]
            cls.append(f"| {seq} | {names[cat]} | {r['instance_observations']} | {r['unique_frames']} | {r['distinct_track_ids']} | {r['P_interior_feature_observations']} | {r['associated_observations']} | {r['distinct_associated_map_ids']} |")
    text=f'''# 背景支持漏斗、弱位姿连续性与 P 分类诊断

日期：2026-12-04。范围：当前仓库中的冻结日志与相关源码，只新增分析脚本、统计 CSV 和本报告。未修改原 SLAM 算法、配置、阈值或点放行策略，未重建或执行原 SLAM 运行库；未开展新的位姿试点。

## 结论与统计单位

169 帧的背景支持损失首先发生在**原始匹配后尚未建立地图点关联**这一环节：135,268 次背景特征中，至少 122,805 次没有原始关联。粗跟踪后的 10,116 次背景内点中，最终仅 1,985 次成为有效背景位姿样本；二次流失 8,131 次中，至少 8,110 次不满足有限且 0.3–5 m 的深度要求，其中非正深度字段占主要部分。不能把最初的大量无关联全归因于深度，也不能把后续流失笼统归因于优化外点。

272 次 P/POSE_WEAK 是 **211 个帧上的实例观测**。前后均弱的 242 次对应 186 个帧对，各自前后两帧确实都未通过粗位姿可靠性门槛；当前已恢复而仅受前帧拖累的是 16 次、13 个帧对。B2 背景参考不足 187 次对应 **151 个独立帧参考**，不是 187 组独立残差样本。

下文的“独立帧”只表示按帧去重，不表示统计独立同分布。轨迹 ID 可能是同一人物的碎片；MapPoint ID 也不等于独立物理表面点。所有计数都是日志对象数，不能替换为真实实体数。

## 1. 169 帧背景支持漏斗

### 1.1 背景定义与可观测性

此前“原始背景中位数约 791”的说法需要细化：791 实际是 `background_features`，已经排除了人物原始掩膜及其外扩 3 像素。逐点日志 `region=BACKGROUND` 仅表示在原始掩膜之外，169 帧的这一数量中位数为 **845**。两者不是同一个分母。

源码依据：[掩膜外扩](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:54)、[语义 BACKGROUND 定义](/home/aaa/ORB-SLAM3_original0/src/FrameSemanticAnnotator.cc:64)、[优化前背景有效匹配计数](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:2114)、[优化后背景样本构造](/home/aaa/ORB-SLAM3_original0/src/Tracking.cc:2170)。

冻结日志没有逐点外扩掩膜成员标记，所以细分环节不能全部恢复精确值。本报告用集合上下界：若原始掩膜背景集合有 R 个、外扩后剩 B 个，某原始背景子集有 A 个，则其外扩后数量在 `[max(0,A-(R-B)), min(A,B)]` 内；再与已知内点数等约束求交。使用逐帧上下界后求和，没有用两个独立中位数相减来伪造流失。

### 1.2 按代码时序的计数漏斗

| 阶段 | 169 帧留存观测总数 | 相比上一步流失 | 上一步留存率 |
| --- | ---: | ---: | ---: |
| 原始掩膜外的语义背景 | 141,674 | — | — |
| 外扩 3 像素后背景 | 135,268 | 6,406 | {bg/raw:.2%} |
| 原始匹配已关联地图点 | 10,641–12,463 | 122,805–124,627 | {alo/bg:.2%}–{ahi/bg:.2%} |
| 优化前：非坏点、有关键帧观测、有限且范围内深度等联合条件 | 2,791 | 7,850–9,672 | {bmatch/ahi:.2%}–{bmatch/alo:.2%} |
| 优化后最终有效背景样本 | 1,985 | 806 | {sample/bmatch:.2%} |

除地图点关联一步的界限外，上表数量来自原始背景计数、逐点捕获和 `background_pose_matches/samples`。最后一步是两个时点的计数差；地图点状态可能被建图线程更新，不能把全部 806 次都严格指认为同一批点的优化外点。

**折损最大的一步可确定为原始地图关联不足**，流失占外扩后背景的 90.79%–92.13%。匹配窗口、描述子、可见地图覆盖、上一帧支持各自贡献没有被记录，不能进一步声称某一匹配机制是已验证根因。该背景区域的策略为 USE_NORMAL；本轮逐点核对没有发现背景被 P/D 策略直接排除。

### 1.3 优化后截面的深度、观测与数值过滤

另一条精确的同截面复合漏斗是 `135,268 背景 → 10,116 已关联非外点 → 1,985 有效样本`，两步留存率分别 **7.48%**、**19.62%**，总留存率 **1.47%**。逐帧中位数依次为 **791 → 52 → 10**；优化前联合有效匹配中位数为 14。

在原始掩膜背景的优化后截面，已关联非外点共 10,154 次：非坏点 10,153 次、有关键帧观测仍为 10,153 次、范围内深度后为 2,005 次、有限投影后仍为 2,005 次。这里与 10,116 的差别是外扩带，不能混用为同一精确漏斗；地图点 bad/Observations 是捕获时读数，也不能当成更早时刻的逐门槛拒绝日志。

为避免把可变地图点标志误当成运行时因果，独立使用 Frame 内的深度字段计算界限：

| 粗跟踪背景内点的深度类别 | 下界 | 上界 |
| --- | ---: | ---: |
| 非有限 | 0 | 0 |
| 非正深度字段 | 8,068 | 8,104 |
| 正数但小于 0.3 m | 0 | 0 |
| 大于 5 m | 42 | 42 |

各项界限不能直接把上界相加当成精确总数。联合所有逐帧约束，深度不合格造成 **8,110–8,130** 次无法入样，占该截面 8,131 次流失的至少 **99.74%**。169 帧 `background_pose_invalid` 全为 0，未见投影数值无效计数；捕获截面也没有关键帧观测为零带来的额外流失。

[Frame::ComputeStereoFromRGBD](/home/aaa/ORB-SLAM3_original0/src/Frame.cc:1069) 将 `mvDepth` 初始化为 -1，仅在对应深度像素大于 0 时赋值。非正字段说明这些 ORB 位置未获得正深度；冻结日志没有足够证据区分传感器空洞、原始输入值或其他数据侧来源。该粗位姿门槛只检查深度有限与范围，并不运行诊断日志里的 3×3 深度邻域质量检查；不能把本轮流失称为 DEPTH_EDGE 过滤。

## 2. POSE_WEAK 的触发源与连续性

827 帧中有 230 个弱帧，形成 **18 段**，其中 7 段只有单帧（含初始化帧）。其首个实际退出原因是：背景样本不足 169 帧、背景重投影高 20 帧、粗筛内点不足 27 帧、粗筛匹配不足 11 帧、粗筛背景内点不足 2 帧、未初始化 1 帧。首个退出原因是控制流分类，不等于其他门槛已全部通过；例如 169 帧并未证明后续重投影或覆盖门槛也通过。

| P/POSE_WEAK 类型 | 实例观测次数 | 去重帧对数 |
| --- | ---: | ---: |
| 连续弱段内部，前后均弱 | 242 | 186 |
| 多帧弱段起点，前帧可靠、当前弱 | 9 | 8 |
| 孤立弱帧，前帧可靠、当前弱 | 3 | 3 |
| 当前恢复，前一弱帧导致帧对继续失效 | 16 | 13 |
| 第 0 帧，无前帧 | 2 | 1 |
| 合计 | 272 | 211 |

242 次前后均弱中，当前帧原因分别为背景样本不足 197 次、粗筛内点不足 24 次、粗筛匹配不足 11 次、背景重投影高 8 次、粗筛背景内点不足 2 次。其中前后都因背景样本不足的组合占 182 次实例观测、128 个帧对。来源交叉矩阵保存在 CSV。

三段最长连续弱帧为：525–613（89 帧，3.048 秒）、660–713（54 帧，1.812 秒）、162–212（51 帧，1.750 秒）。525–613 从背景重投影高开始，其内部有 64 帧背景样本不足、15 帧粗筛内点不足、6 帧粗筛匹配不足、3 帧背景重投影高、1 帧粗筛背景内点不足；第 614 帧恢复，但仍因前帧弱而令一条 P 实例观测的帧对失效。

“单帧弱导致下一帧帧对不可用”是源码明确的依赖关系；**它不会自动把下一帧自身标记成弱**。连续段内每一帧都记录了本帧的门槛失败，但这些失败是否共享物理原因、是否存在地图反馈，不能从相邻性推断因果独立或因果强度。40 帧粗跟踪回退还同时不满足其他已记录数量门槛，不能仅归因于回退标记。

## 3. B2 背景参考不足的残差与边界

187 次 P 背景参考不足涉及 151 帧；原始实例观测加权的点对数中位数是 40，去重帧参考的中位数是 **41**。30–49 区间为 161 次实例观测、**131 帧**，去重后的点对数中位数 43。

代码通过前后两帧各自的掩膜排除、Tracking 非外点、有效深度、同 MapPoint ID 对应和可靠帧对构造三维残差，当前帧按 ID 去重。全局参考使用 `median(r3d)` 和 `sigma=max(1.4826×MAD,0.01 m)`，达到全局 50 才允许归一化判断；深度分箱宽 0.5 m、局部分箱至少 30 的条件不能替代全局 50。[背景参考实现](/home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc:918)、[稳健统计公式](/home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc:117)、[参考不足与判定门槛](/home/aaa/ORB-SLAM3_original0/src/B2MotionEvidence.cc:1068)。

下表先按帧去重，再统计各帧参考摘要；单位 cm。不是把所有背景点池化后的残差分布。

| 点对数区间 | 实例观测 | 帧参考数 | 各帧残差中位数的中位数 | 各帧稳健 sigma 的中位数 | 帧参考中位数最大值 | sigma 最大值 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
{chr(10).join(table)}

151 帧中 9 帧 sigma 触及 1 cm 下限，其中 30–49 区间有 7 帧。这些帧只能推出 MAD 不大于约 0.6745 cm，不能反算出精确 MAD。其余帧可以从 sigma/1.4826 恢复摘要 MAD。

151 帧当前粗位姿背景重投影中位数的跨帧中位数为 1.799 px、前帧为 1.802 px，前后覆盖率的中位数均为 8/12。30–49 子集中当前/前帧分别为 1.799/1.782 px，覆盖率中位数也均为 8/12。这些是**各帧粗位姿样本**的覆盖，并不是“同 ID 帧间背景点对”的覆盖或秩条件。

第 50 帧是必须保留的反例：有 44 个点对、当前/前帧粗位姿重投影中位数 1.882/1.642 px，但帧间背景三维残差中位数 **10.088 cm**、sigma **10.242 cm**。因此粗位姿二维门槛通过，不能保证帧间三维背景参考紧致。

作为上下文，所有可靠帧对中 50–59 个参考点的 108 帧，其背景残差中位数的跨帧中位数为 2.098 cm、sigma 的中位数为 1.685 cm；60+ 的 116 帧对应 2.082/1.704 cm。与 30–49 的分布有重叠，但这是不同帧、经过选择的描述性对照，不能归因于点数，也不能据此宣布低支持参考与高支持参考等效。

**日志缺口与调整前的边界依据：**当前没有逐点 B2 背景残差 CSV（SaveFeatureCsv=0，且输出还要求 AUC 开启），故无法恢复点对尾部分位数、离群比例、空间/深度分布、秩退化、残差方向一致性或删一/重采样后的稳定性。调整全局支持门槛或建立分层参考前，应核对：点对真正的 ID 唯一性与有效观测、两帧掩膜边界及时间间隔、点对空间覆盖及深度分层的有效样本数、残差尾部/方向和随深度的尺度、参考 median/sigma 的稳定性，以及独立静止/局部运动标签上的误放行。现有摘要只能支持其中的数量、median/sigma 和粗位姿上下文检查。

粗位姿的 30 是当前帧有效地图投影样本，B2 的 50 是前后两帧同 ID 三维残差参考；分母、维度、用途不同。**本报告没有把 50 改成 30，也没有用不满足全局支持的摘要推算它们“应该静止”。**

## 4. P 的三类诊断与不能隐藏的余项

分类按当前 `geometry_reason`，只作为诊断标记，不写回状态机。用户指定的三类不能覆盖全部 P：另有 7 次当前已有可靠运动证据，必须保留余项。

| 序列 | 诊断类 | 实例观测 | 去重帧 | 轨迹 ID 数 | P 内部特征观测 | 已关联观测 | 不同关联 MapPoint ID |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
{chr(10).join(cls)}

walking 四类实例观测合计 829。各类帧数、轨迹数、MapPoint 数可能重叠，不能相加后称为全局去重数量。点统计只覆盖 `pre_pose_optimization` 的内部区域，排除边界；不是 B2 辅助候选点，也不是最终优化内点。第 0 帧未有这一捕获阶段，实例分类范围与逐点阶段覆盖不同。

典型案例：

- 测量不可靠：track 27，第 518–617 帧连续 100 次同类 P，其中 90 次位姿弱、10 次背景参考不足；不能据此给人物运动真值。
- 几何模糊：track 0，第 54–61 帧连续 8 次；说明当前测量不落入静止/运动的完整接受区间，不等于确认运动。
- 可靠静止等待：track 34 第 751/752 帧，静止计数 3/4，第 754 帧达到 6 转 S。用户只确认白点 feature 902/899（同 MapPoint 28720）的两次观测静止；没有确认整个人物、其他点或所有等待类 P。
- 可靠运动余项：如 track 1 第 30 帧；不能塞入“测量不可靠”或“静止等待”以凑齐三类。

测量不可靠类仍可包含历史静止支持；可靠静止等待类也不保证实例所有点静止。原配置下几何模糊通常按不可靠证据冻结累计，证据超时另行清空；本报告的诊断分类不改变这些行为。

## 5. 仅位姿优化试点前的对照指标

目前未执行试点。唯一人工确认候选为 2 次观测、1 个不同 MapPoint；全局安全可放回数量未知。不能用“有小残差”替代静止真值，也不能用静止真值替代真实优化存活验证。

| 指标 | 必须记录的分母/对照 | 当前可用结论 |
| --- | --- | --- |
| 新增候选与身份 | 实际进入优化的新增观测数、不同 MapPoint 数、帧/轨迹分布；原门禁基线 | 有 2 次人工确认候选，尚未实际放回 |
| 内点存活率 | 最终优化后新增候选有效内点数 / 实际入优化候选数；同时记录原背景内点保留率、残差变化 | 冻结原策略不能计算新增候选存活率 |
| 零新增运动点误放行 | 相对基线新增且标签 MOVING 的观测数必须为 0；入优化、优化后内点两阶段均核对 | 有限标签上的零不能证明全局零；旧的确认次数=1 重放已有新增 52 次已标运动关联反例 |
| ATE | 相同真值/时间戳、RGB-D 无尺度 SE(3) 对齐；RMSE、median、p95，报告覆盖率与失败 | 本轮无策略效果数据 |
| RPE | 预先固定帧间/时间间隔，平移和旋转误差；同真值与覆盖，单列长 P 段 | 本轮无策略效果数据 |
| 跟踪与建图约束 | 失败、重定位、地图重置、延迟；逐点核对候选未新增建图许可；相同输入设置的重复运行差异 | 原配置/门禁/运行库均未改变 |

先冻结候选规则和运动标签，补齐 P 中局部运动、边界与低支持场景的独立标签，再准备上述逐点优化前后记录。未来若授权试点，优先小范围检验“当前可靠静止且点历史充分”的等待类；本轮没有实施放行，也没有给出未验证的精度提升承诺。

## 6. 文件索引、复现与限制

权威统计目录为 [statistics_release](./statistics_release/)。主要文件：

- [逐帧漏斗](./statistics_release/bg_funnel_169_frames.csv)、[按时序漏斗](./statistics_release/bg_chronological_count_funnel.csv)、[复合同截面漏斗](./statistics_release/bg_funnel_exact_compound_stages.csv)、[阶段界限](./statistics_release/bg_funnel_stage_bounds.csv)、[深度分类](./statistics_release/bg_inlier_depth_categories.csv)。
- [弱帧源头](./statistics_release/coarse_pose_frame_sources.csv)、[连续弱段](./statistics_release/weak_pose_episodes.csv)、[272 次观测](./statistics_release/pose_weak_272_observations.csv)、[前后原因矩阵](./statistics_release/pose_weak_source_matrix.csv)。
- [187 次背景不足](./statistics_release/b2_reference_187_observations.csv)、[151 帧去重参考](./statistics_release/b2_reference_unique_frames.csv)、[区间统计](./statistics_release/b2_reference_bin_statistics.csv)、[50+ 上下文对照](./statistics_release/b2_reference_above50_control_statistics.csv)。
- [P 分类汇总](./statistics_release/P_class_summary.csv)、[逐观测](./statistics_release/P_class_observations.csv)、[逐帧分布](./statistics_release/P_class_frame_distribution.csv)、[连续同类段](./statistics_release/P_class_contiguous_episodes.csv)、[典型案例](./statistics_release/P_typical_cases.csv)。
- [试点指标准备 CSV](./trial_metric_prerequisites.csv)、[输入 SHA256](./statistics_release/input_sha256.json)、[保护核对](./preservation_checks.json)、[完整复现命令](./analysis_command.txt)。分析阶段的首次零值字段导出错误已修正；中间结果目录保留，仅 `statistics_release` 用于本报告。

源日志来自 `results/point_policy_diagnosis_20261204T100312580309Z/full_walking_run` 及对应 capture；P 时间线与逐点关联来自此前已核对的 `pending_state_diagnosis_20261204T121938226653Z`，本轮按帧/实例/轨迹及时间戳交叉核对。固定输入哈希和实际脚本快照保存在本目录。

统计限定于当前两段冻结序列，不是泛化评估。粗位姿 2D 误差使用了拟合相关的地图支持，B2 同 ID 残差也存在匹配/选择相关性；未验证的因果强度、全体点安全比例、ATE/RPE 改善均未推断。
'''
    (root/'bg_support_funnel_report.md').write_text(text)
    print(root/'bg_support_funnel_report.md')


if __name__=='__main__':main()
