#!/usr/bin/env python3
"""Assemble completed Stage2 runs, matched-cohort comparisons and a Chinese report.

Run only after the SLAM batch and repeat controls finish. Raw captures are immutable;
all outputs are exclusive writes so a second analysis needs a new destination.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import re
from analyze_stage2_ablation_validation import rows, dump, digest, stats, load_tum, associate, evaluate, summarize_run, P_CLASSES


def number(value):
    if value is None:return '未记录'
    if isinstance(value,int):return str(value)
    return f'{value:.5g}'


def table(headers, data):
    lines=['| '+' | '.join(headers)+' |','| '+' | '.join('---' for _ in headers)+' |']
    lines+=['| '+' | '.join(str(number(v) if isinstance(v,(float,int)) or v is None else v) for v in row)+' |' for row in data]
    return '\n'.join(lines)


def matches_for(item, plan):
    times=[float(s.split()[0]) for s in Path(plan[item['dataset']]['associations']).read_text().splitlines() if s.strip() and not s.startswith('#')]
    matches=associate(load_tum(plan[item['dataset']]['groundtruth']),load_tum(Path(item['run'])/'CameraTrajectory.txt'),times)
    valid={float(r['timestamp']) for r in rows(Path(item['capture'])/'stage1_frames.csv') if r['frame_identity_valid']=='1' and r['pose_valid']=='1'}
    return {i:r for i,r in matches.items() if times[i] in valid},times


def flatten(value,prefix=''):
    result={}
    for k,v in value.items():
        key=prefix+k
        if isinstance(v,dict):result.update(flatten(v,key+'__'))
        elif not isinstance(v,list):result[key]=v
    return result


def preservation(root,plan):
    repo=Path(__file__).resolve().parents[1]
    manifests=[repo/'results/bg_support_funnel_20261204T125150139442Z/statistics_release/input_sha256.json',
               repo/'results/upstream_bg_depth_diag_20261205/statistics/input_sha256.json']
    expected={}
    for m in manifests:
        for k,v in json.loads(m.read_text()).items():
            if k in expected and expected[k]!=v:raise ValueError('Conflicting frozen input hash')
            expected[k]=v
    frozen={k:dict(expected=v,actual=digest(repo/k)) for k,v in expected.items()}
    protected={}
    earlier=json.loads((repo/'build_stage2_diagnostics/validation_summary.json').read_text())
    for k in earlier['preservation']['protected']:
        original=repo/'build_stage2_diagnostics/before'/k
        protected[k]=dict(expected=digest(original),actual=digest(repo/k))
    sources={k:dict(expected=v,actual=digest(repo/k)) for k,v in earlier['source_sha256'].items()}
    original=json.loads((root/'configs/manifest.json').read_text())
    configs={}
    invariants={'DynamicFrontend.Mode':3,'TwoStage.Enable':1,'FeaturePolicy.Enable':1,'FeaturePolicy.EvidenceOnly':0,
                'B4.StaticEnterCount':6,'B4.Pending.UseForPose':0,'B4.Pending.AllowMapCreation':0,
                'B4.Dynamic.AllowMapCreation':0,'TwoStage.CoarseFilter.Enable':1,
                'TwoStage.FinePolicy.Enable':1,'TwoStage.MapAdmission.Enable':1}
    # B2 global min differs from coarse-pose support min; never conflate them.
    baseline=(repo/'configs/unified_rgbd.yaml').read_text()
    keys=[k for k in re.findall(r'^([^#\s][^:]+):\s*([^#\n]+)',baseline,re.M) if 'Background' in k[0] and k[1].strip()=='50']
    for k,v in keys:invariants[k]=50
    if not keys:raise ValueError('Cannot locate frozen B2 global fifty-point setting')
    for item in plan['runs']:
        path=Path(item['run'])/'effective_config.yaml';text=path.read_text()
        vals={k:v.strip() for k,v in re.findall(r'^([^#\s][^:]+):\s*([^#\n]+)',text,re.M)}
        checks={k:float(vals[k])==v for k,v in invariants.items()}
        config=Path(item['config'])
        configs[item['name']]=dict(effective_sha256=digest(path),input_sha256=digest(config),
            input_matches_manifest=digest(config)==original['runs'][item['variant']]['sha256'],invariants=checks)
    artifacts=dict(baseline_sha256=digest(repo/'configs/unified_rgbd.yaml'),
        baseline_matches=plan['baseline_sha256']==digest(repo/'configs/unified_rgbd.yaml'),
        library_matches=plan['library_sha256']==digest(repo/'build_stage2_diagnostics/lib/libORB_SLAM3.so'),
        executable_matches=plan['executable_sha256']==digest(repo/'build_stage2_diagnostics/bin/ablation_sequence'))
    artifacts['model_matches']=plan['model_sha256']==digest(Path('/home/aaa/models/yolo/yolo11s-seg.onnx'))
    artifacts['vocabulary_matches']=plan['vocabulary_sha256']==digest(repo/'Vocabulary/ORBvoc.txt')
    dataset_inputs={}
    for dataset in ('walking_xyz','sitting_static'):
        p=plan[dataset]
        dataset_inputs[dataset]=dict(association_matches=digest(Path(p['associations']))==p['associations_sha256'],
            groundtruth_matches=digest(Path(p['groundtruth']))==p['groundtruth_sha256'],
            image_manifest_matches=digest(root/(dataset+'_image_sha256.json'))==p['image_manifest_sha256'])
    checks=[x['expected']==x['actual'] for group in (frozen,protected,sources) for x in group.values()]
    checks += [v for k,v in artifacts.items() if k.endswith('matches')]
    checks += [c['input_matches_manifest'] and all(c['invariants'].values()) for c in configs.values()]
    checks += [v for c in dataset_inputs.values() for v in c.values()]
    result=dict(status='PASS' if all(checks) else 'FAIL',frozen=frozen,protected=protected,
                stage2_source=sources,run_configs=configs,invariants=invariants,artifacts=artifacts,dataset_inputs=dataset_inputs)
    (root/'preservation_audit.json').write_text(json.dumps(result,indent=2)+'\n')
    if result['status']!='PASS':raise ValueError('Preservation audit failed')
    return result


def prepare_summary(job):
    item,plan,output=job
    print('STREAM '+item['name'],flush=True)
    summarize_run(item,plan,output)
    return item['name']


def main(root,workers=1,completed_only=False):
    plan=json.loads((root/'execution_plan.json').read_text())
    repeat_root=root/'repeat_controls'
    if completed_only:
        complete={r['name'] for r in json.loads((root/'execution_status.json').read_text()) if r['status']=='COMPLETE'}
        plan=dict(plan,runs=[r for r in plan['runs'] if r['name'] in complete])
        plans=[(root,plan)]
    else:
        repeat_plan=json.loads((repeat_root/'execution_plan.json').read_text())
        for key in ('baseline_sha256','executable_sha256','library_sha256','model_sha256','vocabulary_sha256','evaluation'):
            if plan[key]!=repeat_plan[key]:raise ValueError('Repeat input/protocol changed: '+key)
        plans=[(root,plan),(repeat_root,repeat_plan)]
    jobs=[]
    for source,p in plans:
        status=json.loads((source/'execution_status.json').read_text())
        status=[r for r in status if r['name'] in {i['name'] for i in p['runs']}]
        if len(status)!=len(p['runs']) or any(r['status']!='COMPLETE' for r in status):
            raise ValueError('Every planned run must complete before analysis: '+str(source))
        output=source/'statistics';output.mkdir(exist_ok=True)
        jobs.extend((item,p,output) for item in p['runs'] if not (output/item['name']/'summary.json').exists())
    if workers>1:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            for name in pool.map(prepare_summary,jobs):print('SUMMARIZED '+name,flush=True)
    all_summaries={};matches={};acquisitions={};statuses={};items={}
    for source,p in plans:
        status={r['name']:r for r in json.loads((source/'execution_status.json').read_text()) if r['name'] in {i['name'] for i in p['runs']}}
        if len(status)!=len(p['runs']) or any(r['status']!='COMPLETE' for r in status.values()):
            raise ValueError('Every planned run must be complete before aggregation: '+str(source))
        output=source/'statistics';output.mkdir(exist_ok=True)
        for item in p['runs']:
            name=item['name'];path=output/name/'summary.json'
            print('ANALYZE '+name,flush=True)
            if path.exists():
                summary=json.loads(path.read_text());m,a=matches_for(item,p)
            else:summary,m,a=summarize_run(item,p,output)
            if any(summary['constraint_violations'].values()):raise ValueError('Constraint failure '+name)
            if summary['frames']!=p[item['dataset']]['frames']:raise ValueError('Incomplete frame capture '+name)
            all_summaries[name]=summary;matches[name]=m;acquisitions[name]=a;items[name]=item;statuses[name]=status[name]
    output=root/'statistics'
    primary=[all_summaries[r['name']] for r in plan['runs']]
    common_results={};segment_results=[];reference_common=[]
    for dataset in ('walking_xyz','sitting_static'):
        names=[s['name'] for s in primary if s['dataset']==dataset]
        common=set.intersection(*(set(matches[n]) for n in names))
        baseline=output/(dataset+'__off')
        long_episodes=[r for r in rows(baseline/'weak_episodes.csv') if int(r['frames'])>=30]
        timestamps=acquisitions[names[0]]
        ranges=[(float(r['first_timestamp']),float(r['last_timestamp'])) for r in long_episodes]
        segment_indices={i for i,t in enumerate(timestamps) if any(lo<=t<=hi for lo,hi in ranges)}
        shared_ref=set.intersection(*({float(r['timestamp']) for r in rows(output/n/'reference_frames.csv')} for n in names))
        for name in names:
            accuracy,ate,rpe=evaluate(matches[name],common)
            common_results[name]=accuracy
            dump(output/name/'common_ate_per_observation.csv',ate)
            dump(output/name/'common_rpe_per_pair.csv',rpe)
            # Segment ATE retains each run's global common-cohort alignment.
            segment_ate=stats(r['ate_m'] for r in ate if r['input_index'] in segment_indices)
            segment_rpe=stats(r['translation_m'] for r in rpe if r['first_input_index'] in segment_indices and r['last_input_index'] in segment_indices)
            segment_results.append(dict(name=name,baseline_long_weak_episodes=len(ranges),baseline_long_weak_input_frames=len(segment_indices),
                common_segment_ate_n=segment_ate['n'],common_segment_ate_rmse_m=segment_ate['rmse'],
                common_segment_rpe_pairs=segment_rpe['n'],common_segment_rpe_translation_rmse_m=segment_rpe['rmse']))
            ref=[r for r in rows(output/name/'reference_frames.csv') if float(r['timestamp']) in shared_ref]
            reference_common.append(dict(name=name,common_reference_frames=len(shared_ref),
                support_30_49_frames=sum(r['support_30_49']=='1' for r in ref),
                high_residual_30_49_frames=sum(r['support_30_49']=='1' and r['report_high_residual']=='1' for r in ref),
                accepted_reference_frames=sum(r['accepted']=='1' for r in ref) if all_summaries[name]['stage2_frames'] else None,
                accepted_below_fifty_frames=sum(r['accepted']=='1' and int(r['reference_count'])<50 for r in ref)))
    dump(output/'reference_common_cohort.csv',reference_common)
    dump(output/'baseline_long_weak_cohort.csv',segment_results)
    historical=[]
    for s in primary:
        if s['dataset']!='walking_xyz':continue
        refs={float(r['timestamp']):r for r in rows(output/s['name']/'reference_frames.csv')}
        coarse={float(r['timestamp']):r for r in rows(output/s['name']/'coarse_frames.csv')}
        for center in (50,83,111):
            for idx in range(center-1,center+2):
                t=acquisitions[s['name']][idx];r=refs.get(t,{});q=coarse.get(t,{})
                historical.append(dict(name=s['name'],historical_case_center=center,input_index=idx,timestamp=t,
                    coarse_reliable=q.get('reliable'),coarse_background_samples=q.get('background_pose_samples'),
                    reference_count=r.get('reference_count'),reference_median_m=r.get('median'),reference_sigma_m=r.get('sigma'),
                    reference_p95_m=r.get('p95'),reference_accepted=r.get('accepted'),reference_reason=r.get('reason'),pair_reason=r.get('pair_reason')))
    dump(output/'historical_high_residual_case_context.csv',historical)
    dump(output/'background_pair_audit.csv',[dict(name=s['name'],**s['reference_pair_audit']) for s in primary])
    dump(output/'all_run_summary_flat.csv',[flatten(s) for s in all_summaries.values()])
    settings=[];support=[];references=[];classes=[];candidates=[];constraints=[];accuracy_rows=[];reasons=[];local=[];operations=[];captures=[]
    for s in primary:
        n=s['name'];item=items[n];status=statuses[n];f=s['features'];c=Counter(f['counts']);v=s['constraint_violations'];su=s['support_sums']
        settings.append(dict(name=n,dataset=s['dataset'],variant=s['variant'],behavior_switches=';'.join(item['switches']),
            stage2_record=int(s['variant']!='off'),stage1_diagnostics=1,input_frames=s['input_frames'],observed_frames=s['frames'],
            status=status['status'],exit_code=status['exit_code'],started_utc=status['started_utc'],finished_utc=status['finished_utc'],
            wall_seconds=status['duration_s'],run=item['run'],capture=item['capture'],config=item['config'],
            effective_config=str(Path(item['run'])/'effective_config.yaml'),config_sha256=s['config_sha256'],
            trajectory=str(Path(item['run'])/'CameraTrajectory.txt'),trajectory_sha256=s['trajectory_sha256']))
        support.append(dict(name=n,input_frames=s['input_frames'],coarse_frames=s['coarse_frames'],weak_frames=s['coarse_weak_frames'],
            weak_ratio=s['coarse_weak_frames']/s['coarse_frames'],weak_episodes=s['weak_episodes'],longest_weak_episode=s['longest_weak_episode'],
            background_sample_median=s['background_samples']['median'],background_sample_p95=s['background_samples']['p95'],
            background_inlier_median=s['background_inliers']['median'],coarse_snapshot_status='RECORDED' if s['stage2_frames'] else 'NOT_RECORDED',
            coarse_background_feature_attempt_observations=c['coarse_background_feature_attempt_observations'] if s['stage2_frames'] else None,
            coarse_background_association_attempt_observations=c['coarse_background_association_attempt_observations'] if s['stage2_frames'] else None,
            coarse_background_depth_minus_one_attempt_observations=c['coarse_background_sentinel_attempt_observations'] if s['stage2_frames'] else None,
            **{k:v if s['stage2_frames'] else None for k,v in su.items()}))
        references.append(dict(name=n,reference_observed_frames=s['reference_frame_coverage'],reference_scope='STAGE2_ALL_ACQUISITIONS' if s['stage2_frames'] else 'B2_INSTANCE_FRAME_RECONSTRUCTION',
            reference_30_49_frames=s['reference_30_49_frames'],high_residual_30_49_frames=s['high_residual_30_49_frames'],
            reference_accepted_frames=s['accepted_reference_frames'],**s['pair_cases']))
        classes.extend(dict(name=n,**r) for r in s['p_classes'])
        ratio=lambda a,b:c[a]/c[b] if c[b] else None
        candidates.append(dict(name=n,shadow_candidate_observations=c['shadow_observations'],shadow_unique_frames=c['shadow_unique_frames'],
            shadow_unique_tracks=c['shadow_unique_tracks'],shadow_unique_map_points=c['shadow_unique_map_points'],
            pending_actual_added_inputs=c['pending_or_forbidden_added_inputs'],pending_actual_inliers=c['pending_added_inliers'],pending_actual_survival_rate=None,
            retry_association_observations=c['retry_association_observations'],retry_unique_map_points=c['retry_unique_map_points'],
            retry_coarse_attempt_inputs=c['retry_coarse_attempt_inputs'],retry_coarse_attempt_inliers=c['retry_coarse_attempt_inliers'],
            retry_coarse_attempt_survival_rate=ratio('retry_coarse_attempt_inliers','retry_coarse_attempt_inputs'),
            retry_coarse_frame_point_inputs=c['retry_coarse_unique_observation_inputs'],retry_coarse_frame_point_inliers=c['retry_coarse_unique_observation_inliers'],
            retry_coarse_frame_point_survival_rate=ratio('retry_coarse_unique_observation_inliers','retry_coarse_unique_observation_inputs'),
            retry_final_inputs=c['retry_final_inputs'],retry_final_inliers=c['retry_final_inliers'],retry_final_survival_rate=ratio('retry_final_inliers','retry_final_inputs'),
            background_final_inputs=c['background_final_optimizer_inputs'],background_final_inliers=c['background_final_inliers'],
            background_final_survival_rate=ratio('background_final_inliers','background_final_optimizer_inputs'),
            retry_unknown_truth_input_observations=c['retry_truth_unknown_inputs'],moving_labels_checked=0,
            safety_status=f['safety_status'],retry_mask_audited=c['retry_mask_membership_audited'],retry_mask_unavailable=c['retry_mask_membership_unavailable'],
            background_input_reprojection_median_px=f['residual_input']['median'],background_final_reprojection_median_px=f['residual_final']['median']))
        constraints.append(dict(name=n,tracking_failure_frames=s['tracking_failure_frames'],pose_invalid_frames=s['pose_invalid_frames'],
            fine_failure_frames=s['fine_failure_frames'],tracking_transitions=s['tracking_transitions'],
            relocalization_events=s['relocalization_events'],map_context_changes=s['map_context_changes'],keyframes_created=s['keyframes_created'],
            b4_transitions=s['b4_transitions'],b4_observation_denominator=s['b4_observation_denominator'],
            b4_transition_row_denominator=s['b4_transition_row_denominator'],b4_transition_rate=s['b4_transitions']/s['b4_transition_row_denominator'],
            **v))
        own,common=s['accuracy'],common_results[n]
        accuracy_rows.append(dict(name=n,input_frames=s['input_frames'],exported_rows=s['exported_poses'],unique_export_timestamps=s['exported_unique_timestamps'],
            duplicate_export_rows=s['exported_duplicate_timestamp_rows'],pose_invalid_frames=s['pose_invalid_frames'],
            own_matched=own['matched'],own_input_coverage=s['accuracy_input_coverage'],own_ate_rmse_m=own['ate']['rmse'],
            own_rpe_pairs=own['rpe_translation']['n'],own_rpe_translation_rmse_m=own['rpe_translation']['rmse'],own_rpe_rotation_rmse_rad=own['rpe_rotation']['rmse'],
            common_matched=common['matched'],common_input_coverage=common['matched']/s['input_frames'],common_ate_rmse_m=common['ate']['rmse'],
            common_ate_median_m=common['ate']['median'],common_ate_p95_m=common['ate']['p95'],
            common_rpe_pairs=common['rpe_translation']['n'],common_rpe_translation_rmse_m=common['rpe_translation']['rmse'],
            common_rpe_rotation_rmse_rad=common['rpe_rotation']['rmse'],common_rpe_dt_median_s=common['rpe_dt']['median'],
            diagnostic_track_ms_median=s['timing_ms']['median'],diagnostic_track_ms_p95=s['timing_ms']['p95']))
        for category in ('weak_reason_frames','reference_reason_frames','stage2_pair_reasons','keyframe_guard_reasons'):
            reasons.extend(dict(name=n,category=category,reason=k,observations=v) for k,v in s[category].items())
        for flag,measure in s['instance_flags'].items():local.append(dict(name=n,flag=flag,**measure))
        for label,count in s['local_motion_labels'].items():local.append(dict(name=n,flag='LOCAL_MOTION_'+label,instance_observations=count))
        local.append(dict(name=n,flag='MIXED_FRACTION_DESCRIPTIVE_EVIDENCE',instance_observations=s['mixed_fraction_evidence_observations'],
            evidence_fraction_valid_observations=s['moving_fraction_evidence']['n'],evidence_fraction_median=s['moving_fraction_evidence']['median'],
            evidence_fraction_p95=s['moving_fraction_evidence']['p95']))
        local.extend(dict(name=n,flag=flag,feature_observations=c[key]) for flag,key in (('SEMANTIC_BOUNDARY','semantic_boundary_observations'),('MASK_BAND','mask_band_observations')))
        operations.extend(dict(name=n,stage=stage,**v) for stage,v in s['map_operations'].items())
        captures.append(dict(name=n,**s['capture_checks'],feature_stage_unique_frames=json.dumps(f['feature_stage_unique_frames'],sort_keys=True)))
    for filename,data in [('run_settings_and_artifacts',settings),('support_weak_comparison',support),('reference_pair_comparison',references),
        ('p_class_comparison',classes),('candidate_survival_and_safety',candidates),('tracking_mapping_constraints',constraints),
        ('trajectory_accuracy',accuracy_rows),('reason_counts',reasons),('local_boundary_low_support',local),('map_admission_operations',operations),
        ('capture_coverage_checks',captures)]:
        dump(output/(filename+'.csv'),data)
    control_names=[n for n in ['walking_xyz__off','walking_xyz__record_only','walking_xyz__off_r2','walking_xyz__record_only_r2'] if n in all_summaries]
    common=set.intersection(*(set(matches[n]) for n in control_names))
    controls=[]
    for n in control_names:
        s=all_summaries[n];a,ate,rpe=evaluate(matches[n],common)
        controls.append(dict(name=n,weak_frames=s['coarse_weak_frames'],background_sample_median=s['background_samples']['median'],
            pose_invalid_frames=s['pose_invalid_frames'],own_ate_rmse_m=s['accuracy']['ate']['rmse'],control_common_matched=a['matched'],
            control_common_ate_rmse_m=a['ate']['rmse'],control_common_rpe_translation_rmse_m=a['rpe_translation']['rmse'],
            run=items[n]['run'],capture=items[n]['capture']))
        dest=(output if n in {r['name'] for r in plan['runs']} else repeat_root/'statistics')/n
        dump(dest/'control_common_ate.csv',ate);dump(dest/'control_common_rpe.csv',rpe)
    dump(output/('negative_controls.csv' if completed_only else 'repeat_controls.csv'),controls)
    audit=preservation(root,plan)
    writer=write_partial_report if completed_only else write_report
    writer(root,plan,primary,accuracy_rows,support,references,classes,candidates,constraints,controls,reference_common,segment_results,audit)
    source_dir=root/'sources';source_dir.mkdir(exist_ok=True)
    source_hashes={}
    for script in ('run_stage2_ablation_validation.py','analyze_stage2_ablation_validation.py','report_stage2_ablation_validation.py','test_stage2_ablation_evaluation.py'):
        src=Path(__file__).with_name(script);dest=source_dir/('final_'+script)
        with dest.open('xb') as f:f.write(src.read_bytes())
        source_hashes[str(dest.relative_to(root))]=digest(dest)
    (root/'analysis_source_sha256.json').write_text(json.dumps(source_hashes,indent=2)+'\n')
    print('REPORT '+str(root/'stage2_ablation_report.md'),flush=True)


def write_partial_report(root,plan,primary,accuracy,support,references,classes,candidates,constraints,controls,reference_common,segments,audit):
    ac={r['name']:r for r in accuracy};ca={r['name']:r for r in candidates}
    stop=json.loads((root/'user_stop_record.json').read_text())
    lines=['# 阶段 2 对照验证报告（按用户要求提前结束）','',
        '**本次完成 walking 全部 8 组、sitting 的 off / record_only / retry 共 3 组，全序列完整运行合计 11 次。** '
        '用户要求“先不跑完sitting，把结果给我”后，已停止 sitting map_support 和待启动的 walking 重复控制。'
        '其余 sitting 四组未启动；中断组原始记录保留，但不纳入正式比较。'
        '本报告没有完整 sitting 八组结论，也没有重复控制结果。',
        '', '停止记录：[user_stop_record.json](user_stop_record.json)；完整计划及运行状态：'
        '[execution_plan.json](execution_plan.json)、[execution_status.json](execution_status.json)。',
        '', '## 主要结果','',
        'walking 八组共同有效帧为 773，使用同一 GT、固定尺度 SE(3) 对齐。'
        '弱帧减少不保证 ATE 改善：map_support 仅10个弱帧，但 ATE RMSE 0.3746m，高于 off 的0.1934m。'
        'record_only 没有行为开关，ATE 已为0.0295m，而 off 有260个弱帧、record_only仅23个。'
        '**负控制存在明显运行差异，单次组间差值不能证明开关的因果收益。** 未追加重复验证，不能判断具体波动机制。',
        '', '首轮负控制的共同覆盖评价见 [negative_controls.csv](statistics/negative_controls.csv)，其共同集合与八组集合不同；没有重复运行样本。',
        '', '本轮保持 B4 静止确认6、B2全局参考50，30–49点对仍不放行；P/D位姿及建图许可、关键帧门禁未放宽。'
        '**新增点运动真值未评估，不能宣称“零新增运动点误放行”已通过。**',
        '', '## 设置、产物与冻结核对','',
        f'产物根目录：`{root}`。walking每组827帧，sitting每个完成组680帧；max_frames=0、viewer=0、pace=0。'
        '环境为 OMP_NUM_THREADS=1、QT_QPA_PLATFORM=offscreen、LIBGL_ALWAYS_SOFTWARE=1；单线程编译通过，'
        '构建命令为 `cmake --build build_stage2_diagnostics --target ablation_sequence -j1`，日志位于 '
        '`build_stage2_diagnostics/build_ablation_sequence.log`。单线程编译和OMP=1不代表SLAM后台建图为单线程，原调度未改。',
        '',table(['配置副本','Stage2.Record','Stage2行为开关'],[(r['variant'],int(r['variant']!='off'),', '.join(r['switches']) or '全部关闭') for r in plan['runs'] if r['dataset']=='walking_xyz']),
        '', '各配置相互独立，均从冻结 YAML 复制；depth_recovery 依赖 ReferenceGuard，宜结合 reference_guard 组观察，'
        'combined 不能拆分交互作用。所有组开启 STAGE1_DIAGNOSTICS；off 的 Stage2.* 包括 Record 全关。'
        '各组实际配置、原始日志、轨迹和捕获目录的绝对路径/哈希、起止时间及返回码在 '
        '[run_settings_and_artifacts.csv](statistics/run_settings_and_artifacts.csv)。中断/未启动组只保留计划与停止状态。',
        '', f'默认配置SHA256：`{plan["baseline_sha256"]}`。'
        f'[preservation_audit.json](preservation_audit.json)：{len(audit["frozen"])}个冻结证据文件、'
        f'{len(audit["protected"])}个保护文件、Stage2源码、二进制和完成组配置核对为 **{audit["status"]}**。'
        '未调整算法源码或原默认配置；B4.StaticEnterCount=6、B2.Geometry.Decision.MinBackgroundSamples=50、'
        'B4.Pending.UseForPose=0、Pending/Dynamic.AllowMapCreation=0，原TwoStage精筛/建图门禁保持启用。'
        '粗位姿原30样本门槛与B2全局50是不同条件。模型、词典、GT、关联表及输入图像清单哈希保存在 execution_plan.json 等审计文件。',
        '', '## 有效背景、弱帧与 ATE/RPE','']
    for dataset in ('walking_xyz','sitting_static'):
        group=[s for s in primary if s['dataset']==dataset];first=ac[group[0]['name']]
        lines += [f'### {dataset}（{len(group)}个完成组）','',
            f'精度共同帧：{first["common_matched"]}；共同相邻帧对：{first["common_rpe_pairs"]}。sitting共同集合只覆盖3个完成组，不能代表完整八组对照。' if dataset=='sitting_static' else f'精度共同帧：{first["common_matched"]}；共同相邻帧对：{first["common_rpe_pairs"]}。',
            '',table(['组','弱帧/粗帧','最长弱段','背景支持中位数','各自GT关联','共同ATE RMSE(m)','共同RPE平移(m)','共同RPE旋转(rad)'],
                [(s['variant'],f'{s["coarse_weak_frames"]}/{s["coarse_frames"]}',s['longest_weak_episode'],s['background_samples']['median'],
                  f'{ac[s["name"]]["own_matched"]}/{s["input_frames"]}',ac[s['name']]['common_ate_rmse_m'],
                  ac[s['name']]['common_rpe_translation_rmse_m'],ac[s['name']]['common_rpe_rotation_rmse_rad']) for s in group]),'']
    lines += ['[support_weak_comparison.csv](statistics/support_weak_comparison.csv) 列出补关联、sensor/map-only支持、原深度-1观测及补深度尝试/成功/否决原因；'
        'map-only仅是二维粗位姿支持，不能算成三维B2传感器深度。深度计数按测量尝试、粗快照按优化尝试，不是去重点数。'
        '全关未记录的Stage2字段留空；这些字段与明确记录的零次触发分开处理。',
        '', '本次直接机制记录：walking retry新增1019次关联（634个去重MapPoint），粗帧点存活873/1019，最终精优化存活866/916；'
        'combined新增1117次关联（527个去重MapPoint），对应1016/1117和1014/1033。'
        'map_support计入45436次map-only二维样本观测，combined为53841次，均非独立点数。'
        'depth_recovery组41162次测量尝试仅成功7次，其中36843次缺少有效邻域、3897次稀疏；combined为45632次尝试成功8次。'
        '这表明严格补采样在本序列的实际恢复量很小，不能宣称已经解决大范围深度缺失。',
        '', '[trajectory_accuracy.csv](statistics/trajectory_accuracy.csv) 包括各自覆盖ATE/RPE与共同集合、重复导出行及无有效位姿帧。'
        '以各序列本次off中≥30帧弱段为固定窗口，沿用全局共同刚体对齐的片段评价见 '
        '[baseline_long_weak_cohort.csv](statistics/baseline_long_weak_cohort.csv)，不逐段重新对齐。',
        '', '## B2参考与弱帧对连带','',
        '以下按各序列完成组的共同参考时间戳比较。30–49中的高残差沿用旧诊断描述：median>0.05m或稳健sigma>0.05m，'
        '它不是新门槛。off参考从B2实例日志按帧去重重建，仅覆盖有实例记录的帧，accepted未记录。',
        '', table(['运行','共同参考帧','30–49帧','其中高残差','接受参考帧','<50接受违规'],
            [(r['name'],r['common_reference_frames'],r['support_30_49_frames'],r['high_residual_30_49_frames'],r['accepted_reference_frames'],r['accepted_below_fifty_frames']) for r in reference_common]),
        '', '[reference_pair_comparison.csv](statistics/reference_pair_comparison.csv) 列出各自完整覆盖的参考数量、BOTH_WEAK、CURRENT_WEAK_START、RECOVERY_TAIL及BOTH_RELIABLE。'
        '[reason_counts.csv](statistics/reason_counts.csv) 给出实际帧对与参考否决原因，恢复帧不会借用前一弱帧的位姿。'
        'walking pair_guard记录11个PREVIOUS_WEAK_RECOVERY_TAIL，combined为4个；本次两组没有触发额外采集时间间隔否决，'
        '因此尚无长间隔场景收益的运行证据。'
        '原第50、83、111帧及相邻帧的本次上下文在 '
        '[historical_high_residual_case_context.csv](statistics/historical_high_residual_case_context.csv)；采集索引可对齐，MapPoint不可跨运行对齐。',
        '', '[background_pair_audit.csv](statistics/background_pair_audit.csv) 独立检查逐点对数量、同帧ID重复、正深度、残差向量模长、median/sigma/P95。'
        'sigma=max(1.4826×MAD,0.01m)，P95使用实现中的nearest-rank。逐帧审计保存在各组统计子目录。',
        '', '## P四类及局部/边界/低支持','',
        table(['运行','测量不可靠','几何模糊','可靠静止等待累计','可靠运动证据余项'],
            [(s['name'],*[next(r['instance_observations'] for r in s['p_classes'] if r['p_class']==k) for k in P_CLASSES]) for s in primary]),
        '', '表中为实例观测。[p_class_comparison.csv](statistics/p_class_comparison.csv) 另列去重帧/轨迹、P内部特征观测、关联观测及去重MapPoint。'
        '运动证据余项是诊断分类，并非人工运动真值。[local_boundary_low_support.csv](statistics/local_boundary_low_support.csv) '
        '独立汇总低背景、低深度、低粗位姿支持、掩膜边界特征及局部标签；moving_fraction/混合比例仅为B2描述性证据，UNKNOWN局部标签不能解释为无局部运动。',
        '', '## 候选、存活率与安全核对','',
        table(['运行','影子候选观测/去重MP','补关联观测/去重MP','粗尝试存活/输入','粗帧点存活/输入','最终存活/输入','P新增输入'],
            [(s['name'],f'{ca[s["name"]]["shadow_candidate_observations"]}/{ca[s["name"]]["shadow_unique_map_points"]}',
              f'{ca[s["name"]]["retry_association_observations"]}/{ca[s["name"]]["retry_unique_map_points"]}',
              f'{ca[s["name"]]["retry_coarse_attempt_inliers"]}/{ca[s["name"]]["retry_coarse_attempt_inputs"]}',
              f'{ca[s["name"]]["retry_coarse_frame_point_inliers"]}/{ca[s["name"]]["retry_coarse_frame_point_inputs"]}',
              f'{ca[s["name"]]["retry_final_inliers"]}/{ca[s["name"]]["retry_final_inputs"]}',ca[s['name']]['pending_actual_added_inputs']) for s in primary]),
        '', '[candidate_survival_and_safety.csv](statistics/candidate_survival_and_safety.csv) 保存比率、背景最终优化存活率和重投影误差。'
        '影子候选没有进入P仅位姿试点，其真实试点存活率留空；补匹配仅关联已有地图点，不是新建点。'
        '新增关联真值均为UNKNOWN，moving_labels_checked=0，安全状态为 NOT_EVALUATED_NO_INDEPENDENT_LABELS。'
        '不能将“已检查运动点为零”解释为误放行率零；旧捕获MapPoint ID及两个局部STATIC标签未迁移。'
        '各组 `new_retry_labels_template.csv` 保留本次候选身份供后续独立核验。',
        '', '掩膜记录也存在覆盖边界：walking retry有799次新增关联可用后续pre_policy快照核对扩张掩膜，220次缺少该记录；'
        'combined分别为884次与233次。已覆盖部分违规为零，未覆盖部分不能据此宣布日志核对通过；'
        '静态源码保护与记录中的物理运动真值核验是两种不同证据。',
        '', '## 跟踪、建图及状态约束','',
        table(['运行','跟踪失败帧','无位姿帧','精筛失败帧','关键帧','跟踪切换','B4切换/更新行','约束违规合计'],
            [(s['name'],s['tracking_failure_frames'],s['pose_invalid_frames'],s['fine_failure_frames'],s['keyframes_created'],s['tracking_transitions'],
              f'{s["b4_transitions"]}/{s["b4_transition_row_denominator"]}',sum(s['constraint_violations'].values())) for s in primary]),
        '', '[tracking_mapping_constraints.csv](statistics/tracking_mapping_constraints.csv) 逐项记录P/D/边界精优化输入、P/D建图许可、'
        '补匹配非背景及扩张掩膜违规、关键帧门禁、静止确认<6、参考<50接受、最终地图禁用观测和对齐异常。'
        '跟踪失败为状态3/4，不等同于无有效位姿或精筛失败。bootstrap保留原初始化规则。'
        'B4切换分母为包含丢失更新的全部实例行，可见实例观测分母另列。'
        '[map_admission_operations.csv](statistics/map_admission_operations.csv) 为逐stage操作数，可能重复检查同一点，不是独立新点数。',
        '', '## 评价协议及统计单位','',
        '- 帧身份键为(sequence_id,map_id,frame_id)，轨迹键为(sequence_id,track_id)，MapPoint键为(sequence_id,map_id,map_point_id)，均只在各自运行内有意义。'
        '同一轨迹/点可跨P类别，去重列不可直接相加。帧去重仍不表示统计独立。',
        '- 实例观测、特征观测、优化尝试和去重帧/轨迹/MapPoint分别统计。粗帧点存活表示同帧该点至少一次尝试存活，与最终精优化存活分开。'
        '[capture_coverage_checks.csv](statistics/capture_coverage_checks.csv) 核对帧身份、补关联计数及快照覆盖；未记录不按零处理。',
        '- ATE关联最近GT，一对一且最大差0.02秒，SE(3)刚体对齐、尺度固定1；同时给出自身覆盖及完成组共同覆盖。'
        'RPE只配真实相邻输入i→i+1、两端均有GT关联的帧，不跨缺失采集；平移米、旋转弧度，实际dt另列。',
        '- 当前无位姿时轨迹导出可能重复上一时间戳；原文件保留，评价取重复时间戳首条，并用Stage1 frame_identity_valid/pose_valid核验。'
        'tracking_state==OK不是有效位姿的充分条件。协议修订在 [evaluation_protocol_amendment.json](evaluation_protocol_amendment.json)。'
        'walking off独立覆盖ATE与evo交叉核验：0.19853002143039322m vs 0.1985300214303932m，均798关联，见 '
        '[evaluation_crosscheck.json](evaluation_crosscheck.json)。该数值覆盖不同，不能与773共同帧ATE直接混减。',
        '- 评价代码的刚体不变性、固定尺度、缺帧不跨接和关联测试通过；解析检查使用临时8帧副本，不计正式结果。'
        '验证记录为 [analysis_validation.json](analysis_validation.json)。带逐特征记录的track_ms不是生产性能结论。',
        '', '## 结论边界与下一步','',
        '本次已由实际运行验证：11组完整序列产物、冻结与配置约束、日志覆盖内的参考/帧对/建图门禁核对、'
        '有效背景支持与弱段、P四类和候选存活，以及固定协议下的ATE/RPE。'
        '原冻结walking弱帧230、本次off260，默认文件不变不等于后台多线程执行逐位确定；记录扰动或原执行波动的机制未被证明。',
        '', '**尚未验证：** sitting其余5组（其中map_support中断）、walking追加重复控制、独立运动真值上的零新增误放行、'
        'P仅位姿试点效果、B2/B3/B4自适应和跨序列泛化。不能依据本轮单次数据宣布某开关稳定获益或安全通过。',
        '', '阶段3前先固定记录负载并补重复负控制与其他序列，核验新增关联的局部运动/边界真值；'
        '再独立设计受控P仅位姿试点与自适应实验。本轮不建议修改默认开启状态，也不降低B4=6/B2=50或放宽P/D建图门禁。',
        '', '## 复算','',
        '本轮只新增验证工具：`tools/run_stage2_ablation_validation.py`、`tools/analyze_stage2_ablation_validation.py`、'
        '`tools/report_stage2_ablation_validation.py`、`tools/test_stage2_ablation_evaluation.py`。最终副本/哈希在 sources/final_* 和 analysis_source_sha256.json。',
        '', '```bash','python3 tools/test_stage2_ablation_evaluation.py',
        f'python3 tools/report_stage2_ablation_validation.py --root {root} --workers 3 --completed-only','```','',
        '该命令是本次提前结束的汇总入口；统计与报告采用独占创建，已有输出不能原地覆盖。'
        '重做试验应使用新的空输出目录，保留当前中断记录及完整原始日志。','']
    with (root/'stage2_ablation_report.md').open('x') as f:f.write('\n'.join(lines))


def write_report(root,plan,primary,accuracy,support,references,classes,candidates,constraints,controls,reference_common,segments,audit):
    byname=lambda records:{r['name']:r for r in records}
    ac=byname(accuracy);su=byname(support);ca=byname(candidates);co=byname(constraints);ref=byname(reference_common)
    lines=['# 阶段 2 对照验证报告','',
        '本报告来自本次实际完成的 16 次全序列运行（2 序列 × 8 组），另补做 walking 全关/仅记录各一次控制重复。'
        '冻结输入及算法源码没有在验证过程中调整。结果属于开发序列的观测对比；控制组已有明显运行差异，不能把单次组间差值解释为开关的因果收益。',
        '',f'产物根目录：`{root}`。执行设置与逐组绝对路径见 [run_settings_and_artifacts.csv](statistics/run_settings_and_artifacts.csv)，'
        '完整命令、环境、起止时间、返回码见 [execution_status.json](execution_status.json)。',
        '', table(['序列','off→combined 弱帧','off→combined 共同ATE RMSE(m)','off→combined 共同RPE平移(m)'],
            [(dataset,f'{su[dataset+"__off"]["weak_frames"]} → {su[dataset+"__combined"]["weak_frames"]}',
              f'{number(ac[dataset+"__off"]["common_ate_rmse_m"])} → {number(ac[dataset+"__combined"]["common_ate_rmse_m"])}',
              f'{number(ac[dataset+"__off"]["common_rpe_translation_rmse_m"])} → {number(ac[dataset+"__combined"]["common_rpe_translation_rmse_m"])}') for dataset in ('walking_xyz','sitting_static')]),
        '', '以上是本次观测差异，不能排除后台执行与记录扰动。所有新增点运动真值仍未评估；本报告不构成默认开启 Stage2 或开展 P 建图的依据。',
        '', f'walking 的反例：map_support 组弱帧为 {su["walking_xyz__map_support"]["weak_frames"]}，'
        f'但共同 ATE 为 {number(ac["walking_xyz__map_support"]["common_ate_rmse_m"])}m；'
        f'全关对应为 {su["walking_xyz__off"]["weak_frames"]} 弱帧、{number(ac["walking_xyz__off"]["common_ate_rmse_m"])}m。'
        f'仅记录组 ATE 已为 {number(ac["walking_xyz__record_only"]["common_ate_rmse_m"])}m。'
        '因此不能用弱帧下降、P下降或单次 ATE 改善代替完整精度/安全性及负控制验证。',
        '', '## 运行设置与不变量','',
        'walking_xyz 使用全部 827 个 RGB-D 输入，sitting_static 使用全部 680 个；两者使用各自原始 groundtruth.txt。'
        '同一可执行文件、动态库、YOLO 模型与 ORB 词典；viewer=0、pace=0、max_frames=0，OMP_NUM_THREADS=1、QT_QPA_PLATFORM=offscreen、LIBGL_ALWAYS_SOFTWARE=1。'
        '编译使用单线程 `cmake --build build_stage2_diagnostics --target ablation_sequence -j1`；构建记录为 `build_stage2_diagnostics/build_ablation_sequence.log`。'
        'OMP=1 和单线程编译不代表 SLAM 后台建图也为单线程，未修改原后台调度。',
        '',table(['组','Stage2.Record','开启行为'],[(r['variant'],int(r['variant']!='off'),', '.join(r['switches']) or '无') for r in plan['runs'][:8]]),
        '', '这些是相互独立的配置副本，并非以不同执行结果作为下一组输入；depth_recovery 必须同时开启 ReferenceGuard，'
        '其增量应结合 reference_guard 组观察。combined 是全部开启，不能从这一行分解交互效果。'
        '所有组均启用 STAGE1_DIAGNOSTICS 并写入独立 captures 目录；off 的 Stage2.*（含 Record）全关，record_only 仅开记录。',
        '', '**约束保持：B4.StaticEnterCount=6；B2 全局背景参考门槛=50；30–49 点对不放行；'
        'Pending.UseForPose=0、Pending/Dynamic.AllowMapCreation=0；原精筛、地图准入、关键帧门禁保持启用。**'
        '粗位姿的原 30 样本质量门槛与 B2 的 50 参考门槛是不同条件。',
        '', f'默认 YAML SHA256：`{plan["baseline_sha256"]}`。'
        f'[preservation_audit.json](preservation_audit.json) 复核 {len(audit["frozen"])} 个冻结证据文件、'
        f'{len(audit["protected"])} 个保护文件及阶段 2 源码/二进制/配置：{audit["status"]}。'
        '图像逐文件、关联表、GT、模型和词典哈希在 execution_plan.json 及 `*_image_sha256.json`。',
        '', '## 统计口径与评价协议','',
        '- 实例观测：一个输入帧内一个可见实例的一次记录；特征观测：一个输入帧内一个特征槽位。'
        '去重帧键为 `(sequence_id,map_id,frame_id)`；轨迹键为 `(sequence_id,track_id)`；MapPoint 键为 `(sequence_id,map_id,map_point_id)`。'
        '这些 ID 只在本次运行内有意义，不能跨运行对齐，也不等同于物理独立样本。',
        '- P 四类分别计实例观测、去重帧/轨迹，以及实例内部 P 特征观测、已关联观测和去重 MapPoint。'
        '类别随时间变化，同一帧/轨迹/MapPoint 可出现在多个类别，去重列不可直接相加。',
        '- 粗优化尝试是额外一层口径：一次采集可能有多次优化。同一帧同一点按 attempt 统计与按 frame-point 去重的存活率分别输出；'
        '后者“存活”表示至少一次尝试存活，不代表最终精优化存活。地图计数按日志 stage 统计操作，可能重复检查同一个点，不能当作独立新点总数。',
        '- 全关不产生 Stage2 粗优化/补深度侧车，因此相关单元格留空；B2 全关参考由原实例日志按帧去重重建，'
        '只覆盖有 B2 实例记录的帧，接受标志未记录。对参考数量使用八组共同时间戳另列 matched cohort，拒绝将缺失记成零。',
        '- ATE：TUM 最近 GT 一对一关联，最大时间差 0.02 秒，SE(3) 刚体对齐，尺度固定为 1。'
        '同时输出各自覆盖与同序列八组有效位姿交集；不同序列/不同交集的绝对数值不混用。'
        'RPE 使用真实相邻输入索引 i→i+1、两端均有关联的帧对，不跨缺失采集帧；平移单位米，旋转弧度，实际 dt 随 CSV 给出。',
        '- CameraTrajectory 可能在当前帧无有效位姿时重复上一条时间戳。原始轨迹保留，评价只保留重复时间戳首条并核验 Stage1 的帧身份及 pose_valid，'
        '不补造新时间戳或插值。tracking_state==OK 不能代替有效位姿。处理协议见 '
        '[evaluation_protocol_amendment.json](evaluation_protocol_amendment.json)；walking 全关的独立 ATE 实现与本机 evo 交叉核验一致，见 '
        '[evaluation_crosscheck.json](evaluation_crosscheck.json)。指标代码的刚体不变性、禁止尺度拟合、缺帧不跨接及关联测试均通过。',
        '', '## 有效背景支持、弱帧与轨迹误差','']
    for dataset in ('walking_xyz','sitting_static'):
        group=[s for s in primary if s['dataset']==dataset]
        lines += [f'### {dataset}','',table(['组','弱帧/粗帧','最长弱段','背景支持中位数','有效GT关联','共同ATE RMSE(m)','共同RPE平移(m)','共同RPE旋转(rad)'],
            [(s['variant'],f'{s["coarse_weak_frames"]}/{s["coarse_frames"]}',s['longest_weak_episode'],s['background_samples']['median'],
              f'{ac[s["name"]]["own_matched"]}/{s["input_frames"]}',ac[s['name']]['common_ate_rmse_m'],
              ac[s['name']]['common_rpe_translation_rmse_m'],ac[s['name']]['common_rpe_rotation_rmse_rad']) for s in group]),
            '',f'八组精度共同帧数：{ac[group[0]["name"]]["common_matched"]}；共同相邻帧对数：{ac[group[0]["name"]]["common_rpe_pairs"]}。',
            '',table(['组','补匹配关联观测','Map-only二维样本观测','补深度尝试/成功','缺邻域/稀疏/边缘/掩膜/不一致'],
                [(s['variant'],su[s['name']]['retry_added'],su[s['name']]['map_only_samples'],
                  f'{number(su[s["name"]]["depth_attempted"])}/{number(su[s["name"]]["depth_recovered"])}',
                  '/'.join(number(su[s['name']][k]) for k in ('depth_missing','depth_sparse','depth_edge','depth_mask','depth_inconsistent'))) for s in group]),'']
    lines += ['[support_weak_comparison.csv](statistics/support_weak_comparison.csv) 还记录背景关联尝试、非正深度 -1 观测与弱段；'
        '[trajectory_accuracy.csv](statistics/trajectory_accuracy.csv) 同时给出独立覆盖 ATE、共同 ATE 中位数/P95、RPE 和有效位姿/重复导出行数。'
        '补匹配仅关联现有 MapPoint；Map-only 是二维粗位姿支持，不能算成新增三维 B2 深度样本；补深度成功也不等同于提升最终精度。'
        '补深度计数按测量尝试，前后帧或跨帧可重复尝试同一点，并非去重 MapPoint。'
        '本轮只描述这些实际记录的改变量，不将跨运行地图差异视为同一点的配对实验。',
        '', '以每个序列本次 off 的 ≥30 帧连续弱段为固定索引窗口，在八组共同帧上、沿用全局共同刚体对齐评估，'
        '见 [baseline_long_weak_cohort.csv](statistics/baseline_long_weak_cohort.csv)。无该类弱段/无覆盖时留空，不单独重对齐片段。',
        '', '## B2 参考、30–49 点对及帧对连带','',
        '下表使用同序列八组共同参考时间戳。高残差仅作诊断切片：median>0.05m 或 sigma>0.05m，'
        '并非修改运行门槛；P95、尾部比例、覆盖分布及具体否决理由保存在原始侧车和 reason_counts.csv。',
        '',table(['运行','共同参考帧','30–49帧','其中高残差','参考接受帧','<50接受违规'],[(r['name'],r['common_reference_frames'],r['support_30_49_frames'],r['high_residual_30_49_frames'],r['accepted_reference_frames'],r['accepted_below_fifty_frames']) for r in reference_common]),
        '', '[reference_pair_comparison.csv](statistics/reference_pair_comparison.csv) 按相邻粗帧记录 CURRENT_WEAK_START、BOTH_WEAK、RECOVERY_TAIL 和 BOTH_RELIABLE；'
        '[reason_counts.csv](statistics/reason_counts.csv) 给出 Stage2 实际帧对拒绝理由。恢复帧的前帧仍弱时不借用其位姿。'
        'PairGuard 还约束真实采集 dt，未降低可靠性门槛。全关 reference_accepted 未记录，不能将空值解读为接受。'
        '原报告第50、83、111帧及相邻帧的本次上下文见 '
        '[historical_high_residual_case_context.csv](statistics/historical_high_residual_case_context.csv)；同采集帧可对齐，地图点身份不可跨运行对齐。',
        '', '[background_pair_audit.csv](statistics/background_pair_audit.csv) 独立复核逐点对记录的数量、ID去重、正深度、'
        '残差向量模长和参考 median/sigma/P95；每组逐帧结果在 `background_pair_audit_frames.csv`。'
        'sigma 使用 max(1.4826×MAD,0.01m)，P95 使用与实现一致的 nearest-rank，不把负值“未评估”摘要纳入残差分布。',
        '', '## P 四类、局部运动、边界与低支持','',
        '以下每格为实例观测数，只有 current P 的诊断类别纳入；完整去重口径见 '
        '[p_class_comparison.csv](statistics/p_class_comparison.csv)。可靠运动余项是诊断证据类别，不是人工运动真值。',
        '',table(['运行','测量不可靠','几何模糊','可靠静止等待累计','可靠运动证据余项'],[(s['name'],*[next(r['instance_observations'] for r in s['p_classes'] if r['p_class']==k) for k in P_CLASSES]) for s in primary]),
        '', '[local_boundary_low_support.csv](statistics/local_boundary_low_support.csv) 分别保留低背景、低深度、低粗位姿支持的实例观测/去重帧/去重轨迹，'
        '以及 semantic_boundary 与 mask_band 的特征观测。另记录 moving_fraction 的有效观测/分位数及 0<f<1 的混合证据观测，'
        '它只是 B2 描述性证据，不能作为局部运动真值。local_motion_label 若为 UNKNOWN，表示没有局部运动真值，不能解释为无局部运动。',
        '', '## 候选存活与零新增运动点核对','',
        table(['运行','影子候选观测/去重MP','补关联观测/去重MP','粗尝试存活/输入','粗帧点存活/输入','最终存活/输入','P新增优化输入'],
            [(s['name'],f'{ca[s["name"]]["shadow_candidate_observations"]}/{ca[s["name"]]["shadow_unique_map_points"]}',
              f'{ca[s["name"]]["retry_association_observations"]}/{ca[s["name"]]["retry_unique_map_points"]}',
              f'{ca[s["name"]]["retry_coarse_attempt_inliers"]}/{ca[s["name"]]["retry_coarse_attempt_inputs"]}',
              f'{ca[s["name"]]["retry_coarse_frame_point_inliers"]}/{ca[s["name"]]["retry_coarse_frame_point_inputs"]}',
              f'{ca[s["name"]]["retry_final_inliers"]}/{ca[s["name"]]["retry_final_inputs"]}',ca[s['name']]['pending_actual_added_inputs']) for s in primary]),
        '', '比率、背景最终优化存活率及输入/输出重投影残差见 '
        '[candidate_survival_and_safety.csv](statistics/candidate_survival_and_safety.csv)。影子候选未进入阶段 3 的 P 位姿试点，'
        '其真实存活率未测（空值），不能用背景补匹配的存活率替代。',
        '', '**“零新增运动点误放行”的运动真值结论为 NOT_EVALUATED_NO_INDEPENDENT_LABELS。** '
        '本次新运行没有独立核验的新增点运动标签，moving_labels_checked=0；既不能宣称误放行为零，也不能把所有背景当作静止。'
        '旧捕获的 MapPoint ID 不可迁移，局部像素标签也没有经过本次身份及坐标核验。各运行统计目录中的 '
        '`new_retry_labels_template.csv` 保存补关联身份，全部 UNKNOWN，供后续逐点复核。'
        '本轮可验证的是日志内的语义/掩膜、P/D 优化许可和建图门禁约束，不是物理运动安全性。',
        '', '## 跟踪、建图约束与状态切换','',
        table(['运行','跟踪失败帧','无有效位姿帧','精筛失败帧','关键帧','跟踪切换','B4切换/含丢失更新行','约束违规合计'],
            [(s['name'],s['tracking_failure_frames'],s['pose_invalid_frames'],s['fine_failure_frames'],s['keyframes_created'],s['tracking_transitions'],
              f'{s["b4_transitions"]}/{s["b4_transition_row_denominator"]}',sum(s['constraint_violations'].values())) for s in primary]),
        '', '[tracking_mapping_constraints.csv](statistics/tracking_mapping_constraints.csv) 逐项核对：精优化禁用输入、P/D 地图许可、'
        '补匹配非背景/扩张掩膜穿越、未过门禁创建关键帧、少于6次静止确认、少于50参考接受，以及最终地图 forbidden observations。'
        'bootstrap 为原始初始化许可，单独记录；跟踪失败按状态3/4统计，和 pose_valid/fine_failed 是不同口径。'
        'B4 切换率以全部实例更新行（含丢失更新）为分母，可见观测分母另列；map_context_changes 与 relocalization_events 同表保留。'
        '地图逐 stage 操作数见 [map_admission_operations.csv](statistics/map_admission_operations.csv)，最终快照核对在每个 run 的 map_admission_final_audit.csv。',
        '', '## 负控制与可复现性边界','',
        table(['walking控制','弱帧','背景支持中位数','无有效位姿帧','四控制共同ATE(m)','四控制共同RPE平移(m)'],
            [(r['name'],r['weak_frames'],r['background_sample_median'],r['pose_invalid_frames'],r['control_common_ate_rmse_m'],r['control_common_rpe_translation_rmse_m']) for r in controls]),
        '', '首轮全关/仅记录出现明显差异后，才追加 off_r2 与 record_only_r2；这是诊断性补充控制，'
        '不是预先设计的多随机种子效果实验。[repeat_control_plan.json](repeat_control_plan.json) 记录追加原因，'
        '[repeat_controls.csv](statistics/repeat_controls.csv) 保存控制结果及独立产物路径。四控制精度使用它们自身的共同帧交集，不能与上面八组交集数值直接相减。',
        '', '重复控制的完整配置、命令与起止时间见 [repeat_controls/execution_plan.json](repeat_controls/execution_plan.json) 和 '
        '[repeat_controls/execution_status.json](repeat_controls/execution_status.json)；二进制、模型、词典、默认配置及评价协议与主批一致。',
        '', '原冻结 walking 弱帧为230，本次首轮全关为260；“默认配置及冻结文件保持”不等于后台多线程执行逐位确定。'
        '仅记录没有启用行为开关，仍出现差异，可能涉及记录开销改变调度或原执行波动；本次没有证明具体机制。'
        '每项效果开关只有每序列一次主要运行，追加控制也只有每类两次，因此不提供显著性、泛化收益或稳定性通过结论。'
        '诊断逐特征I/O占用显著，track_ms 仅为当前带记录条件的观测时间，不宣称生产性能收益。',
        '', '## 已验证与阶段 3 待验证','',
        '本次已验证：全序列实际执行和完整产物；开关输入/产物隔离；冻结哈希及原门槛保持；'
        '各组记录的背景支持、补匹配/补深度触发和否决数量；弱段/恢复尾帧、P 四类与候选身份/存活统计；'
        '有限日志覆盖内的门禁不变量；按上述固定协议得到的有效覆盖 ATE/RPE。'
        '统计值能证明“这次发生了什么”，不足以单独证明“哪个开关稳定改善了精度”。',
        '', '阶段 3 前应先控制记录负载并扩充重复运行与其他序列，预先固定比较方案；'
        '为新增背景关联及局部运动/边界场景补独立真值，完成新增运动点逐点核验；'
        '然后才能开展有明确失败退出条件的受控 P 仅位姿优化试点，以及另行设计、单独审查的 B2/B3/B4 自适应实验。'
        '本轮未降低 B4=6 或 B2=50，也未放开 P/D 建图及关键帧门禁。',
        '', '## 复算与产物索引','',
        '执行脚本：`tools/run_stage2_ablation_validation.py`；流式统计：`tools/analyze_stage2_ablation_validation.py`；'
        '汇总报告：`tools/report_stage2_ablation_validation.py`；评价测试：`tools/test_stage2_ablation_evaluation.py`。'
        '最终脚本副本与哈希在 `sources/final_*` 和 analysis_source_sha256.json；初始执行脚本另存 sources/run_stage2_ablation_validation_initial.py。',
        '', '完整重新运行需新的空输出目录：', '', '```bash',
        'python3 tools/run_stage2_ablation_validation.py --output /absolute/new/output',
        '# 主批完成后：',
        'python3 tools/run_stage2_ablation_validation.py --output /absolute/new/output/repeat_controls --datasets walking_xyz --variants off record_only --repeat-suffix _r2',
        'python3 tools/test_stage2_ablation_evaluation.py',
        'python3 tools/report_stage2_ablation_validation.py --root /absolute/new/output',
        '```','', '报告脚本只接受全部计划运行 COMPLETE 的输入；CSV/报告使用独占创建，不覆盖原始记录。'
        '复算已完成结果时，将脚本的输出路径改为新的统计目标，勿删除或覆盖原始产物。'
        '追加控制计划和评价协议修订属于本次审计记录，通用运行脚本不会自动复制历史决策文件。','']
    with (root/'stage2_ablation_report.md').open('x') as f:f.write('\n'.join(lines))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
    p.add_argument('--workers',type=int,default=1,choices=range(1,5),help='Parallel statistics only; all SLAM runs must already be complete')
    p.add_argument('--completed-only',action='store_true',help='User-requested early stop: exclude interrupted/unstarted runs and do not require repeats')
    args=p.parse_args();main(args.root.resolve(),args.workers,args.completed_only)
