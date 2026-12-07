#!/usr/bin/env python3
"""Four full TUM walking sequences, two fresh processes each, Stage2 all on."""
import argparse
import csv
import datetime as dt
import gzip
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
import numpy as np
from analyze_stage2_ablation_validation import load_tum, associate, evaluate, rows, dump, stats

ROOT=Path(__file__).resolve().parents[1]
DATASETS=('walking_xyz','walking_static','walking_rpy','walking_halfsphere')
SWITCHES=('BackgroundRetry','CoarseMapSupport','ReferenceGuard','PairGuard','DepthRecovery')


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return h.hexdigest()


def now():return dt.datetime.now(dt.timezone.utc).isoformat()


def save(path,value):
    tmp=path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n');tmp.replace(path)


def compress_features(capture):
    source=capture/'stage1_features.csv'
    if not source.exists():return None
    original=digest(source);target=source.with_suffix('.csv.gz');size=source.stat().st_size
    with source.open('rb') as f,target.open('xb') as raw:
        with gzip.GzipFile(filename='',fileobj=raw,mode='wb',compresslevel=1,mtime=0) as g:shutil.copyfileobj(f,g,1048576)
    check=hashlib.sha256()
    with gzip.open(target,'rb') as f:
        for block in iter(lambda:f.read(1048576),b''):check.update(block)
    if check.hexdigest()!=original:raise ValueError('Lossless compression verification failed')
    result=dict(original_file=source.name,compressed_file=target.name,uncompressed_bytes=size,
        compressed_bytes=target.stat().st_size,uncompressed_sha256=original,compressed_sha256=digest(target),roundtrip_verified=True)
    save(capture/'feature_compression.json',result)
    source.unlink()  # New-run data only; verified lossless copy is retained.
    return result


def evaluate_run(item,plan,output):
    run,capture=Path(item['run']),Path(item['capture']);data=plan['datasets'][item['dataset']]
    times=[float(s.split()[0]) for s in Path(data['associations']).read_text().splitlines() if s.strip() and not s.startswith('#')]
    frames=list(rows(capture/'stage1_frames.csv'));trajectory=load_tum(run/'CameraTrajectory.txt')
    matches=associate(load_tum(data['groundtruth']),trajectory,times)
    valid={float(r['timestamp']):r for r in frames if r['frame_identity_valid']=='1' and r['pose_valid']=='1'}
    matches={i:r for i,r in matches.items() if times[i] in valid}
    contexts={i:(valid[times[i]]['sequence_id'],valid[times[i]]['map_id']) for i in matches}
    summary,ate,rpe=evaluate(matches)
    rpe=[r for r in rpe if contexts[r['first_input_index']]==contexts[r['last_input_index']]]
    summary.update(rpe_translation=stats(r['translation_m'] for r in rpe),rpe_rotation=stats(r['rotation_rad'] for r in rpe),rpe_dt=stats(r['dt_s'] for r in rpe))
    destination=output/item['name'];destination.mkdir(parents=True,exist_ok=False)
    dump(destination/'ate_per_observation.csv',ate);dump(destination/'rpe_per_pair.csv',rpe)
    raw=np.loadtxt(run/'CameraTrajectory.txt',ndmin=2)
    result=dict(name=item['name'],dataset=item['dataset'],repeat=item['repeat'],input_frames=len(times),observed_frames=len(frames),
        matched=len(matches),input_coverage=len(matches)/len(times),exported_rows=len(raw),unique_export_timestamps=len(trajectory),
        duplicate_export_rows=len(raw)-len(trajectory),pose_invalid_frames=sum(r['pose_valid']!='1' for r in frames),
        tracking_failure_frames=sum(r['tracking_state'] in ('3','4') for r in frames),
        map_context_changes=sum((a['sequence_id'],a['map_id'])!=(b['sequence_id'],b['map_id']) for a,b in zip(frames,frames[1:])),
        represented_map_contexts=len(set(contexts.values())),accuracy=summary,run=item['run'],capture=item['capture'],
        config=item['config'],trajectory_sha256=digest(run/'CameraTrajectory.txt'))
    save(destination/'summary.json',result)
    return result,matches,contexts


def finish(root,plan,status):
    output=root/'statistics';output.mkdir(exist_ok=True)
    summaries=[];all_matches={};contexts={};common_rows=[]
    for item in status:
        if item['status']!='COMPLETE':continue
        result,m,c=evaluate_run(item,plan,output);summaries.append(result);all_matches[item['name']]=m;contexts[item['name']]=c
    own=[]
    for s in summaries:
        a=s['accuracy']
        own.append({k:v for k,v in s.items() if k!='accuracy'}|dict(ate_rmse_m=a.get('ate',{}).get('rmse'),ate_median_m=a.get('ate',{}).get('median'),
            ate_p95_m=a.get('ate',{}).get('p95'),rpe_pairs=a['rpe_translation']['n'],rpe_translation_rmse_m=a['rpe_translation']['rmse'],
            rpe_rotation_rmse_rad=a['rpe_rotation']['rmse'],rpe_dt_median_s=a['rpe_dt']['median']))
    for dataset in DATASETS:
        group=[s for s in summaries if s['dataset']==dataset]
        if len(group)!=2:continue
        selected=set(all_matches[group[0]['name']])&set(all_matches[group[1]['name']])
        # Fixed adjacent input pairs that do not cross either run's map context.
        pairs={k for k in selected if k+1 in selected and all(contexts[s['name']][k]==contexts[s['name']][k+1] for s in group)}
        for s in group:
            name=s['name'];a,ate,rpe=evaluate(all_matches[name],selected);rpe=[r for r in rpe if r['first_input_index'] in pairs]
            dump(output/name/'common_ate.csv',ate);dump(output/name/'common_rpe.csv',rpe)
            common_rows.append(dict(name=name,dataset=dataset,repeat=s['repeat'],common_matched=len(selected),
                common_input_coverage=len(selected)/s['input_frames'],ate_rmse_m=a.get('ate',{}).get('rmse'),
                rpe_pairs=len(rpe),rpe_translation_rmse_m=stats(r['translation_m'] for r in rpe)['rmse'],
                rpe_rotation_rmse_rad=stats(r['rotation_rad'] for r in rpe)['rmse']))
    dump(output/'trajectory_accuracy.csv',own);dump(output/'repeat_common_accuracy.csv',common_rows)
    aggregates=[]
    for dataset in DATASETS:
        group=[r for r in own if r['dataset']==dataset]
        agg=dict(dataset=dataset,completed_runs=len(group))
        for key in ('ate_rmse_m','rpe_translation_rmse_m','rpe_rotation_rmse_rad','input_coverage'):
            values=[r[key] for r in group if r[key] is not None]
            agg[key+'_mean']=float(np.mean(values)) if values else None
            agg[key+'_min']=min(values) if values else None;agg[key+'_max']=max(values) if values else None
            agg[key+'_sample_std']=float(np.std(values,ddof=1)) if len(values)>1 else None
        aggregates.append(agg)
    dump(output/'sequence_summary.csv',aggregates)
    def fmt(x):return '未评估' if x is None else f'{x:.6f}'
    lines=['# Mode 3 + Stage2 全开：walking 四序列两次运行','',
        f'完成 {len(summaries)}/8 次完整运行。逐次命令、环境、起止时间与状态见 [execution_status.json](execution_status.json)。',
        '', '| 序列 | 次数 | GT关联/输入 | 覆盖率 | ATE RMSE(m) | RPE平移 RMSE(m) | RPE旋转 RMSE(rad) |',
        '|---|---:|---:|---:|---:|---:|---:|']
    lines += [f'| {s["dataset"]} | {s["repeat"]} | {s["matched"]}/{s["input_frames"]} | {s["input_coverage"]:.2%} | {fmt(s["ate_rmse_m"])} | {fmt(s["rpe_translation_rmse_m"])} | {fmt(s["rpe_rotation_rmse_rad"])} |' for s in own]
    lines += ['', '每次使用各自全部有效覆盖。重复间比较另用两次共同有效采集帧及共同相邻帧对，见 '
        '[repeat_common_accuracy.csv](statistics/repeat_common_accuracy.csv)；各自覆盖结果见 '
        '[trajectory_accuracy.csv](statistics/trajectory_accuracy.csv)，两次均值/样本标准差/范围见 '
        '[sequence_summary.csv](statistics/sequence_summary.csv)。仅两次运行不支持显著性或泛化结论。',
        '', '配置：DynamicFrontend.Mode=3，Stage2.BackgroundRetry / CoarseMapSupport / ReferenceGuard / PairGuard / DepthRecovery 的 Enable 均为1，'
        'Stage2.Record=1。沿用原 YOLO person、实例关联、粗筛、精筛、B2可靠性、B3、B4、地图准入、关键帧门禁与回环。'
        'B4.StaticEnterCount=6、B2全局参考=50；P位姿使用和P/D地图点创建许可仍为0。'
        '仅新增各序列配置副本，原默认 YAML 未改。逐组实际路径与哈希见 [execution_plan.json](execution_plan.json) 和各run的run_manifest.json。',
        '', '同一可执行文件/动态库/模型/词典，四序列使用各自associate.txt和groundtruth.txt，max_frames=0、viewer=0、pace=0、OMP_NUM_THREADS=1。'
        '八次顺序运行，每次新进程、空Atlas，不并行运行SLAM；后台建图调度保持原样。STAGE1_DIAGNOSTICS启用，'
        '新增stage1_features.csv在该次运行结束后无损压缩为.csv.gz，解压哈希验证成功后保留压缩副本；不修改历史证据。',
        '', '评价：最近GT一对一关联≤0.02s；ATE采用SE(3)刚体对齐、尺度固定1。'
        'RPE delta=1个真实输入采集帧，只计算i→i+1两端均有效的帧对，不跨缺失帧或记录的地图上下文变化；平移单位米，旋转弧度，实际dt另列。'
        '重复导出时间戳保留首条，并用Stage1有效采集身份/pose_valid过滤，不插值、不虚构新时间戳。'
        '原始CameraTrajectory保留；ATE/RPE均基于最终导出轨迹，包含后端优化影响。',
        '', '若有地图上下文变化，完整导出轨迹的单次全局ATE可能包含地图坐标不连续，应结合map_context_changes和覆盖率解读，'
        '不能把不同地图分别对齐后拼成一个更低误差。缺失/失败运行不计为零。'
        '本次无新增点独立运动标签，轨迹精度结果不代表“零新增运动点误放行”验证。',
        '', '脚本：tools/run_walking_stage2_repeats.py。执行快照与哈希位于sources/。','']
    (root/'walking_stage2_repeat_report.md').write_text('\n'.join(lines))
    print('\n'.join(lines[:len(own)+7]),flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();root=args.output.resolve();root.mkdir(parents=True,exist_ok=False)
    build=ROOT/'build_stage2_diagnostics';baseline=ROOT/'configs/unified_rgbd.yaml';base=baseline.read_text()
    invariants={'DynamicFrontend.Mode':3,'B4.StaticEnterCount':6,'B4.Pending.UseForPose':0,
        'B4.Pending.AllowMapCreation':0,'B4.Dynamic.AllowMapCreation':0,'B2.Geometry.Decision.MinBackgroundSamples':50}
    for key,value in invariants.items():
        match=re.search(r'^'+re.escape(key)+r':\s*([0-9.]+)',base,re.M)
        if not match or float(match[1])!=value:raise ValueError('Baseline invariant differs: '+key)
    if re.search(r'^Stage2\.',base,re.M):raise ValueError('Choose unchanged frozen baseline without Stage2 keys')
    (root/'configs').mkdir();(root/'sources').mkdir()
    for path in (Path(__file__),ROOT/'tools/analyze_stage2_ablation_validation.py',ROOT/'tools/run_ablation.py'):
        shutil.copyfile(path,root/'sources'/path.name)
    plan=dict(created_utc=now(),baseline_sha256=digest(baseline),executable_sha256=digest(build/'bin/ablation_sequence'),
        library_sha256=digest(build/'lib/libORB_SLAM3.so'),model_sha256=digest(Path('/home/aaa/models/yolo/yolo11s-seg.onnx')),
        vocabulary_sha256=digest(ROOT/'Vocabulary/ORBvoc.txt'),datasets={},runs=[],invariants=invariants,
        environment=dict(OMP_NUM_THREADS='1',QT_QPA_PLATFORM='offscreen',LIBGL_ALWAYS_SOFTWARE='1'),
        evaluation=dict(alignment='SE3',scale=1,max_timestamp_difference_s=.02,rpe='adjacent acquisition indices; no missing-frame or map-context crossing'))
    for dataset in DATASETS:
        sequence=Path('/home/aaa/Datasets/TUM')/('rgbd_dataset_freiburg3_'+dataset);association=sequence/'associate.txt'
        records=[line.split() for line in association.read_text().splitlines() if line.strip() and not line.startswith('#')]
        image_hashes=[]
        for r in records:
            if len(r)!=4:raise ValueError('Malformed association')
            for rel in (r[1],r[3]):image_hashes.append((rel,digest(sequence/rel)))
        save(root/(dataset+'_images.json'),image_hashes)
        plan['datasets'][dataset]=dict(sequence=str(sequence),associations=str(association),input_frames=len(records),
            groundtruth=str(sequence/'groundtruth.txt'),association_sha256=digest(association),groundtruth_sha256=digest(sequence/'groundtruth.txt'))
        text=base
        for key,value in {'Run.BuildDir':str(build),'Run.Sequence':str(sequence),'Run.Associations':str(association),
            'Run.OutputRoot':str(root/'runs'),'Run.Pace':0}.items():
            rendered=str(value) if isinstance(value,int) else json.dumps(value)
            text=re.sub(r'^'+re.escape(key)+r':.*$',key+': '+rendered,text,flags=re.M)
        text+='\n# Explicit Stage2 full configuration; algorithm defaults above unchanged.\nStage2.Record: 1\n'
        text+=''.join('Stage2.'+key+'.Enable: 1\n' for key in SWITCHES)
        config=root/'configs'/(dataset+'.yaml');config.write_text(text)
        for repeat in (1,2):
            name=dataset+'__combined_r'+str(repeat)
            plan['runs'].append(dict(name=name,dataset=dataset,repeat=repeat,config=str(config),config_sha256=digest(config),
                run=str(root/'runs'/name),capture=str(root/'captures'/name)))
    save(root/'execution_plan.json',plan)
    save(root/'sources/sha256.json',{p.name:digest(p) for p in (root/'sources').glob('*.py')})
    env=os.environ.copy()
    for key in ('ORB_B2_CAPTURE_DIR','ORB_B2_SOURCE_CAPTURE_DIR','ORB_POINT_POLICY_DIAGNOSTIC_DIR','ORB_STAGE1_DIAGNOSTIC_DIR'):env.pop(key,None)
    env.update(plan['environment'])
    status=[dict(item,status='PENDING') for item in plan['runs']];save(root/'execution_status.json',status)
    interrupted=False
    for item in status:
        if shutil.disk_usage(root).free<2*1024**3:raise RuntimeError('Less than 2GiB free; stop before a new run')
        capture=Path(item['capture']);capture.mkdir(parents=True,exist_ok=False)
        data=plan['datasets'][item['dataset']]
        command=[sys.executable,str(ROOT/'tools/run_ablation.py'),'--mode','rgbd','--config',item['config'],'--build-dir',str(build),
            '--sequence',data['sequence'],'--associations',data['associations'],'--output',item['run'],'--max-frames','0','--timeout','3600','--no-pace']
        item.update(status='RUNNING',started_utc=now(),command=command);save(root/'execution_status.json',status)
        print('START '+item['name'],flush=True);start=time.perf_counter()
        try:
            with (root/(item['name']+'_driver.log')).open('w') as log:
                result=subprocess.run(command,cwd=ROOT,env=dict(env,ORB_STAGE1_DIAGNOSTIC_DIR=str(capture)),stdout=log,stderr=subprocess.STDOUT)
            item.update(exit_code=result.returncode,status='COMPLETE' if result.returncode==0 else 'FAILED')
        except KeyboardInterrupt:
            item.update(exit_code=130,status='STOPPED_BY_USER');interrupted=True
        item.update(finished_utc=now(),duration_s=time.perf_counter()-start);save(root/'execution_status.json',status)
        print(item['status']+' '+item['name'],flush=True)
        if item['status']=='COMPLETE':item['feature_compression']=compress_features(capture)
        save(root/'execution_status.json',status)
        if interrupted:break
    checks=dict(baseline_unchanged=digest(baseline)==plan['baseline_sha256'],
        library_unchanged=digest(build/'lib/libORB_SLAM3.so')==plan['library_sha256'],executable_unchanged=digest(build/'bin/ablation_sequence')==plan['executable_sha256'])
    save(root/'preservation_audit.json',checks)
    if not all(checks.values()):raise ValueError('Baseline or binary changed during execution')
    finish(root,plan,status)
    print('RESULTS '+str(root),flush=True)
    return int(interrupted or any(r['status']!='COMPLETE' for r in status))


if __name__=='__main__':raise SystemExit(main())
