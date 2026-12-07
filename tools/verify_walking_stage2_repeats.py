#!/usr/bin/env python3
"""Validate full-run coverage and independently cross-check walking trajectory metrics."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import re
import shutil
import sys
import numpy as np
from analyze_stage2_ablation_validation import rows, load_tum, associate


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify(root):
    from evo.core import metrics, units
    from evo.core.trajectory import PoseTrajectory3D
    plan=json.loads((root/'execution_plan.json').read_text())
    status=json.loads((root/'execution_status.json').read_text());checks={};crosschecks=[]
    checks['eight_complete_runs']=len(status)==8 and all(r['status']=='COMPLETE' for r in status)
    def trajectory(data):
        data=np.array(data)
        return PoseTrajectory3D(positions_xyz=data[:,1:4],orientations_quat_wxyz=data[:,[7,4,5,6]],timestamps=data[:,0])
    for item in status:
        if item['status']!='COMPLETE':continue
        name=item['name'];run=Path(item['run']);capture=Path(item['capture']);source=plan['datasets'][item['dataset']]
        frame=list(rows(capture/'stage1_frames.csv'));timing=list(rows(run/'frame_timing.csv'))
        checks[name+'__all_input_frames']=len(frame)==len(timing)==source['input_frames']
        checks[name+'__unique_frame_identity']=len(frame)==len({(r['sequence_id'],r['map_id'],r['frame_id'],r['timestamp']) for r in frame})
        checks[name+'__config_unchanged']=digest(run/'effective_config.yaml')==item['config_sha256']
        text=(run/'effective_config.yaml').read_text()
        required={**plan['invariants'],'Stage2.Record':1,**{'Stage2.'+k+'.Enable':1 for k in ('BackgroundRetry','CoarseMapSupport','ReferenceGuard','PairGuard','DepthRecovery')}}
        checks[name+'__required_settings']=all(bool(re.search(r'^'+re.escape(k)+r':\s*'+str(v)+r'\s*(?:#.*)?$',text,re.M)) for k,v in required.items())
        feature=item.get('feature_compression',{})
        checks[name+'__lossless_features']=feature.get('roundtrip_verified',False) and (capture/'stage1_features.csv.gz').exists()
        instances=list(rows(capture/'stage1_instances.csv'))
        checks[name+'__logged_thresholds']=all(r['static_required']=='6' and r['background_required']=='50' for r in instances)
        stage2=list(rows(capture/'stage2_frames.csv'))
        checks[name+'__no_below_50_reference_accepted']=all(r['reference_accepted']!='1' or int(r['reference_count'])>=50 for r in stage2)
        summary=json.loads((root/'statistics'/name/'summary.json').read_text())
        checks[name+'__export_hash']=digest(run/'CameraTrajectory.txt')==summary['trajectory_sha256']
        acquisition=[float(line.split()[0]) for line in Path(source['associations']).read_text().splitlines() if line.strip() and not line.startswith('#')]
        matched=associate(load_tum(source['groundtruth']),load_tum(run/'CameraTrajectory.txt'),acquisition)
        valid={float(r['timestamp']):r for r in frame if r['frame_identity_valid']=='1' and r['pose_valid']=='1'}
        matched={i:r for i,r in matched.items() if acquisition[i] in valid}
        keys=sorted(matched)
        if len(keys)<3:raise ValueError('Too few matched poses '+name)
        gt=trajectory([matched[k]['gt'] for k in keys]);estimated=trajectory([matched[k]['est'] for k in keys])
        estimated.align(gt,correct_scale=False)
        ape=metrics.APE(metrics.PoseRelation.translation_part);ape.process_data((gt,estimated))
        evo_rmse=float(ape.get_statistic(metrics.StatisticsType.rmse));custom=summary['accuracy']['ate']['rmse']
        checks[name+'__evo_ate_matches']=abs(custom-evo_rmse)<1e-8
        rpes=list(rows(root/'statistics'/name/'rpe_per_pair.csv'))
        checks[name+'__rpe_adjacent_inputs']=all(int(r['last_input_index'])==int(r['first_input_index'])+1 for r in rpes)
        sampled=[rpes[i] for i in sorted({0,len(rpes)//2,len(rpes)-1})] if rpes else []
        pair_differences=[]
        for pair in sampled:
            ids=[int(pair['first_input_index']),int(pair['last_input_index'])]
            ref=trajectory([matched[k]['gt'] for k in ids]);est=trajectory([matched[k]['est'] for k in ids])
            tr=metrics.RPE(metrics.PoseRelation.translation_part,delta=1,delta_unit=units.Unit.frames)
            tr.process_data((ref,est))
            rr=metrics.RPE(metrics.PoseRelation.rotation_angle_rad,delta=1,delta_unit=units.Unit.frames)
            rr.process_data((ref,est))
            pair_differences.append(dict(first_input_index=ids[0],translation_absolute_difference=abs(float(tr.error[0])-float(pair['translation_m'])),
                rotation_absolute_difference=abs(float(rr.error[0])-float(pair['rotation_rad']))))
        checks[name+'__evo_sampled_rpe_matches']=all(r['translation_absolute_difference']<1e-8 and r['rotation_absolute_difference']<1e-6 for r in pair_differences)
        crosschecks.append(dict(name=name,matched=len(keys),custom_ate_rmse_m=custom,evo_ate_rmse_m=float(evo_rmse),rpe_sampled_pairs=pair_differences))
    result=dict(status='PASS' if all(checks.values()) else 'FAIL',checks=checks,evo_crosschecks=crosschecks)
    target=root/'verification.json'
    with target.open('x') as f:json.dump(result,f,indent=2);f.write('\n')
    shutil.copyfile(__file__,root/'sources'/Path(__file__).name)
    with (root/'sources/verification_source_sha256.json').open('x') as f:json.dump({Path(__file__).name:digest(__file__)},f,indent=2);f.write('\n')
    report=root/'walking_stage2_repeat_report.md'
    with report.open('a') as f:
        f.write('\n逐帧完整性、实际开关/门槛、压缩校验及独立 evo 交叉核验：['+result['status']+'](verification.json)。'
            'ATE核对各次全部关联帧；RPE独立抽查各次首、中、末三个有效相邻帧对。\n')
        availability=root/'groundtruth_availability.csv'
        if availability.exists():f.write('\n各序列仅由GT可用范围决定的最大关联覆盖，见 [groundtruth_availability.csv](groundtruth_availability.csv)，可与实际覆盖分开核对。\n')
    print(result['status'],len(checks),'checks;',len(crosschecks),'evo trajectory crosschecks')
    return int(result['status']!='PASS')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
    raise SystemExit(verify(p.parse_args().root.resolve()))
