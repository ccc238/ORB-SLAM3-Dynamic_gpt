#!/usr/bin/env python3
"""Bounded-memory Stage1/2 ablation statistics and fixed-protocol TUM evaluation."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import statistics
import numpy as np

P_CLASSES=('MEASUREMENT_UNRELIABLE','GEOMETRY_AMBIGUOUS','RELIABLE_STATIC_WAIT','RELIABLE_MOVING_OTHER')
KEY=('sequence_id','map_id','frame_id','feature_index','instance_id','track_id','map_point_id')


def rows(path):
    with Path(path).open(newline='') as f:
        for r in csv.DictReader(f):
            if None in r or None in r.values():raise ValueError('Malformed CSV '+str(path))
            yield r


def dump(path, data, fields=None):
    data=list(data)
    if fields is None:fields=list(dict.fromkeys(k for r in data for k in r)) or ['no_records']
    with Path(path).open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(data)


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()


def stats(values):
    a=np.array(list(values),dtype=float)
    a=a[np.isfinite(a)]
    return dict(n=len(a),mean=float(a.mean()) if len(a) else None,
                median=float(np.median(a)) if len(a) else None,
                p95=float(np.percentile(a,95)) if len(a) else None,
                rmse=float(np.sqrt(np.mean(a*a))) if len(a) else None)


def feature_summary(capture, destination):
    count=Counter();groups={k:dict(points=0,associated=0,mps=set()) for k in P_CLASSES}
    candidate_mp=set();candidate_frames=set();candidate_tracks=set();retry_mp=set()
    stage_frames=defaultdict(set);residual_before=[];residual_after=[];deltas=[];coarse_associations=[];coarse_background=[]
    label_fields=list(KEY)+['motion_truth','local_motion_label','label_source']
    label_file=(destination/'new_retry_labels_template.csv').open('x',newline='')
    label_writer=csv.DictWriter(label_file,fieldnames=label_fields);label_writer.writeheader()
    frame_key=lambda r:tuple(r[k] for k in ('sequence_id','map_id','frame_id','timestamp'))
    for frame, block in itertools.groupby(rows(capture/'stage1_features.csv'),frame_key):
        stages=defaultdict(dict)
        for r in block:
            key=tuple(r[k] for k in KEY)
            if key in stages[r['stage']]:raise ValueError('Duplicate observation within stage')
            stages[r['stage']][key]=r
        for stage in stages:stage_frames[stage].add(frame)
        pre=stages['pre_policy'];inside=stages['optimizer_input'];end=stages['optimizer_result']
        for key,r in pre.items():
            category=r['p_class']
            if r['region']=='1' and r['current_state']=='1' and category not in groups:
                count['pending_interior_unclassified_feature_observations']+=1
            if r['region']=='1' and r['current_state']=='1' and category in groups:
                g=groups[category];g['points']+=1
                if r['map_point_id']:
                    g['associated']+=1;g['mps'].add((r['sequence_id'],r['map_id'],r['map_point_id']))
            if r['shadow_candidate']=='1':
                count['shadow_observations']+=1
                candidate_mp.add((r['sequence_id'],r['map_id'],r['map_point_id']))
                candidate_frames.add(frame);candidate_tracks.add((r['sequence_id'],r['track_id']))
            count['semantic_boundary_observations']+=r['semantic_boundary']=='1'
            count['mask_band_observations']+=r['mask_boundary_band']=='1'
            count['pd_map_permission_violations']+=r['region']=='1' and r['current_state'] in ('1','2') and r['map_allowed']=='1'
        entered={k for k,r in inside.items() if r['optimizer_eligible']=='1'}
        survived={k for k in entered if k in end and end[k]['outlier']=='0' and end[k]['map_bad']=='0'}
        background={k for k in entered if inside[k]['region']=='0'}
        count['background_final_optimizer_inputs']+=len(background)
        count['background_final_inliers']+=len(background & survived)
        count['fine_forbidden_inputs']+=sum(inside[k]['region']!='0' and (inside[k]['region']!='1' or inside[k]['current_state']!='0') for k in entered)
        added_fine={k for k in entered if k in pre and pre[k]['baseline_pose_allowed']=='0'}
        count['pending_or_forbidden_added_inputs']+=len(added_fine)
        count['pending_added_inliers']+=len(added_fine & survived)
        count['input_without_pre_policy_identity']+=len(entered-set(pre))
        for k in background & set(end):
            try:a,b=float(inside[k]['reprojection_px']),float(end[k]['reprojection_px'])
            except ValueError:continue
            if math.isfinite(a) and math.isfinite(b):residual_before.append(a);residual_after.append(b);deltas.append(b-a)
        slot=lambda r:tuple(r[k] for k in KEY[:-1])
        original={slot(r):r for r in stages['pre_background_retry'].values()}
        additions={k for k,r in stages['post_background_retry'].items() if r['map_point_id'] and slot(r) in original and not original[slot(r)]['map_point_id']}
        count['retry_association_observations']+=len(additions)
        pre_slots={slot(r):r for r in pre.values()}
        for key in additions:
            added_row=stages['post_background_retry'][key]
            count['retry_non_background_violations']+=added_row['region']!='0'
            mask_row=pre_slots.get(slot(added_row))
            if mask_row and mask_row['expanded_mask_excluded']!='':
                count['retry_mask_membership_audited']+=1
                count['retry_expanded_mask_violations']+=mask_row['expanded_mask_excluded']=='1'
            else:count['retry_mask_membership_unavailable']+=1
            retry_mp.add((key[0],key[1],key[-1]))
            label_writer.writerow(dict(zip(KEY,key),motion_truth='UNKNOWN',local_motion_label='UNKNOWN',label_source=''))
        coarse_entered=set();coarse_alive=set()
        for stage,obs in stages.items():
            if not stage.startswith('coarse_optimizer_input_'):continue
            bg=[r for r in obs.values() if r['region']=='0']
            coarse_background.append(len(bg));coarse_associations.append(sum(bool(r['map_point_id']) for r in bg))
            count['coarse_background_feature_attempt_observations']+=len(bg)
            count['coarse_background_association_attempt_observations']+=sum(bool(r['map_point_id']) for r in bg)
            count['coarse_background_sentinel_attempt_observations']+=sum(bool(r['map_point_id']) and r['depth_m']=='-1' for r in bg)
            selected={k for k,r in obs.items() if r['optimizer_eligible']=='1'} & additions
            final=stages.get(stage.replace('input_','result_'),{})
            alive={k for k in selected if k in final and final[k]['outlier']=='0' and final[k]['map_bad']=='0'}
            count['retry_coarse_attempt_inputs']+=len(selected);count['retry_coarse_attempt_inliers']+=len(alive)
            coarse_entered.update(selected);coarse_alive.update(alive)
        count['retry_coarse_unique_observation_inputs']+=len(coarse_entered)
        count['retry_coarse_unique_observation_inliers']+=len(coarse_alive)
        count['retry_final_inputs']+=len(additions & entered)
        count['retry_final_inliers']+=len(additions & survived)
        count['retry_truth_unknown_inputs']+=len(coarse_entered | (additions & entered))
    label_file.close()
    count['shadow_unique_map_points']=len(candidate_mp);count['shadow_unique_frames']=len(candidate_frames)
    count['shadow_unique_tracks']=len(candidate_tracks);count['retry_unique_map_points']=len(retry_mp)
    result=dict(counts=dict(count),feature_stage_unique_frames={k:len(v) for k,v in stage_frames.items()},
        coarse_background_features=stats(coarse_background),coarse_background_associations=stats(coarse_associations),
        residual_input=stats(residual_before),residual_final=stats(residual_after),residual_delta=stats(deltas),
        safety_status='NOT_EVALUATED_NO_INDEPENDENT_LABELS',moving_labels_checked=0,
        point_classes={k:dict(interior_feature_observations=g['points'],associated_observations=g['associated'],unique_map_points=len(g['mps'])) for k,g in groups.items()})
    return result


def pair_audit(capture,reference,destination):
    path=capture/'stage2_background_pairs.csv'
    if not path.exists():return dict(status='NOT_RECORDED')
    lookup={float(r['timestamp']):r for r in reference};seen=set();audit=Counter();details=[]
    for identity,block in itertools.groupby(rows(path),lambda r:(r['sequence_id'],r['map_id'],r['frame_id'],r['timestamp'])):
        samples=list(block);ref=lookup[float(identity[-1])];seen.add(float(identity[-1]))
        residuals=np.array([float(r['residual_m']) for r in samples]);med=float(np.median(residuals))
        sigma=max(.01,1.4826*float(np.median(abs(residuals-med))))
        p95=float(np.sort(residuals)[math.ceil(.95*len(samples))-1])
        repeated=len(samples)-len({r['map_point_id'] for r in samples})
        invalid=sum(float(r['previous_depth_m'])<=0 or float(r['current_depth_m'])<=0 for r in samples)
        bad_vector=int(sum(abs(np.linalg.norm([float(r[k]) for k in ('residual_x_m','residual_y_m','residual_z_m')])-float(r['residual_m']))>1e-6 for r in samples))
        mismatch=len(samples)!=ref['reference_count']
        bad_stats=not (abs(med-ref['median'])<1e-6 and abs(sigma-ref['sigma'])<1e-6 and abs(p95-ref['p95'])<1e-6)
        audit['checked_pair_observations']+=len(samples);audit['checked_reference_frames']+=1
        audit['duplicate_frame_point_observations']+=repeated;audit['nonpositive_depth_pairs']+=invalid
        audit['residual_vector_mismatches']+=bad_vector;audit['reference_count_mismatch_frames']+=mismatch
        audit['reference_statistics_mismatch_frames']+=bad_stats
        details.append(dict(timestamp=identity[-1],frame_id=identity[-2],pair_observations=len(samples),unique_map_points=len(samples)-repeated,
            median_m=med,sigma_m=sigma,p95_m=p95,occupied_cells=len({r['cell'] for r in samples if int(r['cell'])>=0}),
            depth_bins=len({r['depth_bin'] for r in samples}),count_mismatch=int(mismatch),statistics_mismatch=int(bad_stats),
            nonpositive_depth_pairs=invalid,duplicate_frame_point_observations=repeated))
    audit['reference_with_missing_pair_records']=sum(r['reference_count']>0 and float(r['timestamp']) not in seen for r in reference)
    dump(destination/'background_pair_audit_frames.csv',details)
    return dict(status='RECORDED',**audit)


def matrix_quat(q):
    q=np.asarray(q,dtype=float);q=q/np.linalg.norm(q);x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def load_tum(path):
    data=np.loadtxt(path,comments='#',ndmin=2)
    if data.shape[1]!=8 or not np.isfinite(data).all():raise ValueError('Invalid TUM trajectory')
    if np.any(np.diff(data[:,0])<0):raise ValueError('Backward trajectory timestamps')
    # Held Frames can be exported repeatedly with an old timestamp. Preserve
    # the first real observation, do not reweight it or invent timestamps.
    _, first=np.unique(data[:,0],return_index=True)
    return data[np.sort(first)]


def associate(gt,estimated,acquisitions):
    candidates=[]
    for i,t in enumerate(estimated[:,0]):
        j=int(np.searchsorted(gt[:,0],t));js=[j] if j==0 else [j-1,j]
        js=[x for x in js if 0<=x<len(gt)];j=min(js,key=lambda x:abs(gt[x,0]-t))
        delta=abs(gt[j,0]-t)
        if delta<=.02:candidates.append((delta,i,j))
    used_gt=set();matches=[]
    for delta,i,j in sorted(candidates):
        if j not in used_gt:matches.append((i,j,delta));used_gt.add(j)
    matches.sort()
    stamps=np.array(acquisitions)
    result={}
    for i,j,delta in matches:
        k=int(np.argmin(abs(stamps-estimated[i,0])))
        if abs(stamps[k]-estimated[i,0])>1e-5:raise ValueError('Export does not match acquisition')
        if k in result:raise ValueError('Duplicate acquisition in trajectory')
        result[k]=dict(est=estimated[i],gt=gt[j],dt=float(delta))
    return result


def evaluate(matches, selected=None):
    keys=sorted(set(matches) if selected is None else set(matches)&set(selected))
    if len(keys)<3:return dict(status='INSUFFICIENT_COVERAGE',matched=len(keys)),[],[]
    ep=np.array([matches[k]['est'][1:4] for k in keys]);gp=np.array([matches[k]['gt'][1:4] for k in keys])
    ex=ep-ep.mean(axis=0);gx=gp-gp.mean(axis=0)
    u,s,vt=np.linalg.svd(gx.T@ex/len(keys));correction=np.eye(3);correction[2,2]=np.linalg.det(u@vt)
    rotation=u@correction@vt;translation=gp.mean(axis=0)-rotation@ep.mean(axis=0)
    aligned=(rotation@ep.T).T+translation
    errors=np.linalg.norm(aligned-gp,axis=1)
    ate=[dict(input_index=k,est_timestamp=matches[k]['est'][0],gt_timestamp=matches[k]['gt'][0],
              association_difference_s=matches[k]['dt'],ate_m=float(errors[n])) for n,k in enumerate(keys)]
    rpe=[]
    for k in keys:
        if k+1 not in keys:continue
        a,b=matches[k],matches[k+1]
        re0,re1=matrix_quat(a['est'][4:]),matrix_quat(b['est'][4:])
        rg0,rg1=matrix_quat(a['gt'][4:]),matrix_quat(b['gt'][4:])
        te=re0.T@(b['est'][1:4]-a['est'][1:4]);tg=rg0.T@(b['gt'][1:4]-a['gt'][1:4])
        err=(rg0.T@rg1).T@(re0.T@re1)
        angle=math.acos(float(np.clip((np.trace(err)-1)/2,-1,1)))
        rpe.append(dict(first_input_index=k,last_input_index=k+1,
                        dt_s=float(b['est'][0]-a['est'][0]),translation_m=float(np.linalg.norm(te-tg)),rotation_rad=angle))
    result=dict(status='EVALUATED',matched=len(keys),scale=1,alignment='SE3',alignment_singular_values=s.tolist(),
                ate=stats(errors),rpe_translation=stats(r['translation_m'] for r in rpe),
                rpe_rotation=stats(r['rotation_rad'] for r in rpe),rpe_dt=stats(r['dt_s'] for r in rpe))
    return result,ate,rpe


def summarize_run(item,plan,output):
    run,capture=Path(item['run']),Path(item['capture'])
    destination=output/item['name'];destination.mkdir(parents=True,exist_ok=False)
    coarse=list(rows(next(run.glob('coarse_pose_quality_*.csv'))))
    frames=list(rows(capture/'stage1_frames.csv'));instances=list(rows(capture/'stage1_instances.csv'))
    fine=list(rows(next(run.glob('fine_feature_policy_*.csv'))));kf=list(rows(next(run.glob('keyframe_stage_*.csv'))))
    b4=list(rows(next(run.glob('b4_state_summary_*.csv'))))
    admission=list(rows(next(p for p in run.glob('map_admission_*.csv') if p.name!='map_admission_final_audit.csv')))
    map_audit=list(rows(run/'map_admission_final_audit.csv'))
    feature=feature_summary(capture,destination)
    classes=[]
    for category in P_CLASSES:
        obs=[r for r in instances if r['is_lost']=='0' and r['p_class']==category]
        classes.append(dict(p_class=category,instance_observations=len(obs),
            unique_frames=len({(r['sequence_id'],r['map_id'],r['frame_id']) for r in obs}),
            unique_tracks=len({(r['sequence_id'],r['track_id']) for r in obs}),**feature['point_classes'][category]))
    dump(destination/'p_classes.csv',classes)
    weak=[r for r in coarse if r['reliable']=='0'];episodes=[];segment=[]
    for r in coarse:
        if segment and int(r['frame_id'])!=int(segment[-1]['frame_id'])+1:
            episodes.append(segment);segment=[]
        if r['reliable']=='0':segment.append(r)
        elif segment:episodes.append(segment);segment=[]
    if segment:episodes.append(segment)
    episode_rows=[dict(first_frame=s[0]['frame_id'],last_frame=s[-1]['frame_id'],frames=len(s),
                       first_timestamp=s[0]['timestamp'],last_timestamp=s[-1]['timestamp'],duration_s=float(s[-1]['timestamp'])-float(s[0]['timestamp'])) for s in episodes]
    dump(destination/'weak_episodes.csv',episode_rows,['first_frame','last_frame','frames','first_timestamp','last_timestamp','duration_s'])
    dump(destination/'coarse_frames.csv',coarse)
    s2=list(rows(capture/'stage2_frames.csv')) if (capture/'stage2_frames.csv').exists() else []
    reference=[]
    if s2:
        for r in s2:
            reference.append(dict(frame_id=r['frame_id'],timestamp=r['timestamp'],reference_count=int(r['reference_count']),
                median=float(r['reference_median']),sigma=float(r['reference_sigma']),p95=float(r['reference_p95']),
                accepted=r['reference_accepted'],reason=r['reference_reason'],pair_reason=r['pair_reason'],
                current_reliable=r['current_reliable'],previous_reliable=r['previous_reliable']))
    else:
        b2=list(rows(next(run.glob('b2_evidence_*/b2_instance_evidence.csv'))));seen={}
        for r in b2:
            key=(r['frame_id'],r['timestamp'])
            value=(r['background_sample_count'],r['background_median_r3d'],r['background_sigma_r3d'])
            if key in seen and seen[key]!=value:raise ValueError('Inconsistent shared frame reference')
            seen[key]=value
        for (fid,ts),(n,med,sig) in seen.items():
            reference.append(dict(frame_id=fid,timestamp=ts,reference_count=int(n),median=float(med),sigma=float(sig),p95=None,accepted='',reason='NOT_RECORDED',pair_reason='',current_reliable='',previous_reliable=''))
    for r in reference:
        r['support_30_49']=int(30<=r['reference_count']<=49)
        r['report_high_residual']=int(r['median']>.05 or r['sigma']>.05)
    dump(destination/'reference_frames.csv',reference)
    reference_pair_audit=pair_audit(capture,reference,destination)
    labels=('low_background_support','low_depth_support','low_coarse_background')
    instance_flags={flag:dict(instance_observations=sum(r[flag]=='1' for r in instances if r['is_lost']=='0'),
        unique_frames=len({(r['sequence_id'],r['map_id'],r['frame_id']) for r in instances if r['is_lost']=='0' and r[flag]=='1'}),
        unique_tracks=len({(r['sequence_id'],r['track_id']) for r in instances if r['is_lost']=='0' and r[flag]=='1'})) for flag in labels}
    local_labels=dict(Counter(r['local_motion_label'] for r in instances if r['is_lost']=='0'))
    moving_fractions=[float(r['moving_fraction']) for r in instances if r['is_lost']=='0' and r['moving_fraction'] and float(r['moving_fraction'])>=0]
    instance_config_violations=sum(int(r['static_required'])!=6 or int(r['background_required'])!=50 for r in instances)
    operations=defaultdict(Counter)
    for r in admission:
        for k in ('map_candidates_total','map_reject_P','map_reject_D','map_reject_boundary','map_reject_unknown','map_points_created'):
            operations[r['stage']][k]+=int(r[k])
    dump(destination/'map_admission_operations.csv',[dict(stage=k,**v) for k,v in operations.items()])
    timing=list(rows(run/'frame_timing.csv'))
    acquisitions=[float(line.split()[0]) for line in Path(plan[item['dataset']]['associations']).read_text().splitlines() if line.strip() and not line.startswith('#')]
    gt=load_tum(plan[item['dataset']]['groundtruth']);trajectory=load_tum(run/'CameraTrajectory.txt')
    matches=associate(gt,trajectory,acquisitions)
    valid_times={float(r['timestamp']) for r in frames if r['frame_identity_valid']=='1' and r['pose_valid']=='1'}
    matches={i:r for i,r in matches.items() if acquisitions[i] in valid_times}
    exported_raw=np.loadtxt(run/'CameraTrajectory.txt',ndmin=2)
    accuracy,ate,rpe=evaluate(matches)
    dump(destination/'ate_per_observation.csv',ate)
    dump(destination/'rpe_per_pair.csv',rpe)
    current={int(r['frame_id']):r['reliable']=='1' for r in coarse}
    pair_cases=Counter()
    for fid,reliable in current.items():
        if fid==0 or fid-1 not in current:pair_cases['NO_PREVIOUS']+=1
        elif reliable and current[fid-1]:pair_cases['BOTH_RELIABLE']+=1
        elif reliable:pair_cases['RECOVERY_TAIL']+=1
        elif current[fid-1]:pair_cases['CURRENT_WEAK_START']+=1
        else:pair_cases['BOTH_WEAK']+=1
    violations=dict(fine_forbidden_inputs=feature['counts'].get('fine_forbidden_inputs',0),
        pd_map_permission_violations=feature['counts'].get('pd_map_permission_violations',0),
        retry_non_background_violations=feature['counts'].get('retry_non_background_violations',0),
        retry_expanded_mask_violations=feature['counts'].get('retry_expanded_mask_violations',0),
        keyframe_created_without_guard=sum(r['phase']=='created' and r['gate_allowed']!='1' for r in kf),
        static_confirmed_below_six=sum('P_TO_S' in r['transition_reason'] and int(r['static_count'])<6 for r in b4),
        accepted_reference_below_fifty=sum(r['accepted']=='1' and r['reference_count']<50 for r in reference),
        instance_configuration_violations=instance_config_violations,
        final_map_forbidden_observations=sum(int(r['forbidden_observations']) for r in map_audit),
        final_map_unaligned_keyframes=sum(int(r['unaligned_keyframes']) for r in map_audit))
    supports={k:sum(float(r[k]) for r in s2) for k in ('retry_seeds','retry_projected','retry_comparisons','retry_added',
        'sensor_samples','map_only_samples','raw_background_sentinel_inliers','retry_ms','depth_attempted','depth_recovered','depth_missing','depth_sparse','depth_edge','depth_mask','depth_inconsistent')}
    capture_checks=dict(frame_rows_match_unique_identity=len(frames)==len({(r['sequence_id'],r['map_id'],r['frame_id'],r['timestamp']) for r in frames}),
        retry_addition_observations_match_stage2_counter=(feature['counts'].get('retry_association_observations',0)==supports['retry_added']) if s2 else None)
    summary=dict(name=item['name'],dataset=item['dataset'],variant=item['variant'],frames=len(frames),
        coarse_frames=len(coarse),coarse_weak_frames=len(weak),weak_episodes=len(episodes),
        longest_weak_episode=max((len(s) for s in episodes),default=0),
        weak_reason_frames=dict(Counter(r['fallback_reason'] for r in weak)),pair_cases=dict(pair_cases),
        background_samples=stats(float(r['background_pose_samples']) for r in coarse),
        background_inliers=stats(float(r['background_inliers']) for r in coarse),
        support_sums=supports,reference_frame_coverage=len(reference),
        reference_30_49_frames=sum(r['support_30_49'] for r in reference),
        high_residual_30_49_frames=sum(r['support_30_49'] and r['report_high_residual'] for r in reference),
        accepted_reference_frames=sum(r['accepted']=='1' for r in reference) if s2 else None,
        reference_reason_frames=dict(Counter(r['reason'] for r in reference)),
        stage2_pair_reasons=dict(Counter(r['pair_reason'] for r in s2)),
        stage2_frames=len(s2),instance_flags=instance_flags,local_motion_labels=local_labels,
        reference_pair_audit=reference_pair_audit,
        moving_fraction_evidence=stats(moving_fractions),mixed_fraction_evidence_observations=sum(0<x<1 for x in moving_fractions),
        map_operations={k:dict(v) for k,v in operations.items()},final_map_audit=map_audit,
        keyframe_guard_reasons=dict(Counter(r['reason'] for r in kf if r['phase']=='frame_summary')),
        tracking_failure_frames=sum(r['tracking_state'] in ('3','4') for r in frames),
        fine_failure_frames=sum(r['fine_failed']=='1' for r in frames),
        relocalization_events=sum(r['relocalized']=='1' for r in frames),
        keyframes_created=sum(r['keyframe_created']=='1' for r in frames),
        tracking_transitions=sum(r['tracking_transition']=='1' for r in frames),
        b4_transitions=sum(r['state_transition']=='1' for r in instances),
        b4_observation_denominator=sum(r['is_lost']=='0' for r in instances),
        b4_transition_row_denominator=len(instances),
        map_context_changes=sum((a['sequence_id'],a['map_id'])!=(b['sequence_id'],b['map_id']) for a,b in zip(frames,frames[1:])),
        timing_ms=stats(float(r['track_ms']) for r in timing),p_classes=classes,features=feature,capture_checks=capture_checks,
        constraint_violations=violations,accuracy=accuracy,accuracy_input_coverage=len(matches)/len(acquisitions),
        exported_poses=len(exported_raw),exported_unique_timestamps=len(trajectory),
        exported_duplicate_timestamp_rows=len(exported_raw)-len(trajectory),
        frame_identity_invalid_frames=sum(r['frame_identity_valid']!='1' for r in frames),
        pose_invalid_frames=sum(r['pose_valid']!='1' for r in frames),input_frames=len(acquisitions),
        config_sha256=digest(run/'effective_config.yaml'),trajectory_sha256=digest(run/'CameraTrajectory.txt'))
    (destination/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    if any(violations.values()):raise ValueError('Constraint violation '+str(violations))
    return summary,matches,acquisitions


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);p.add_argument('--run')
    args=p.parse_args();plan=json.loads((args.root/'execution_plan.json').read_text())
    items=[r for r in plan['runs'] if args.run is None or r['name']==args.run]
    output=args.root/'statistics';output.mkdir(exist_ok=True)
    for item in items:
        if (output/item['name']/'summary.json').exists():continue
        print('ANALYZE '+item['name'],flush=True)
        summarize_run(item,plan,output)
        print('DONE '+item['name'],flush=True)
