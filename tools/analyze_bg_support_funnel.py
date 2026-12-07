#!/usr/bin/env python3
"""Read frozen logs only; write descriptive CSVs without running SLAM."""
import argparse
import csv
import hashlib
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
import statistics as st


def read(p):
    with p.open(newline='') as f:
        yield from csv.DictReader(f)


def write(p, rows):
    rows = list(rows)
    fields = list(dict.fromkeys(k for r in rows for k in r)) or ['no_records']
    with p.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def num(r, k):
    try:
        n = float(r[k])
        return n if math.isfinite(n) else None
    except (KeyError, ValueError):
        return None


def describe(v):
    v = sorted(v)
    if not v:
        return {'n': 0}
    def q(p):
        i = (len(v)-1)*p
        lo = int(i)
        return v[lo]+(v[min(lo+1,len(v)-1)]-v[lo])*(i-lo)
    return dict(n=len(v), minimum=v[0], p25=q(.25), median=st.median(v), p75=q(.75), maximum=v[-1])


def digest(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda: f.read(1048576), b''):
            h.update(block)
    return h.hexdigest()


def category(reason):
    if reason == 'AMBIGUOUS_GEOMETRIC_EVIDENCE': return 'GEOMETRY_AMBIGUOUS'
    if reason == 'GEOMETRY_STATIC_EVIDENCE': return 'RELIABLE_STATIC_WAIT'
    if reason == 'GEOMETRY_MOVING_EVIDENCE': return 'RELIABLE_MOVING_OTHER'
    return 'MEASUREMENT_UNRELIABLE'


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--audit', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    out = a.output
    run = a.source/'full_walking_run'
    coarse_path = next(run.glob('coarse_pose_quality_*.csv'))
    b2_path = next(run.glob('b2_evidence_*/b2_instance_evidence.csv'))
    timeline_path = a.audit/'state_audit/full_walking/instance_timeline.csv'
    coarse = {int(r['frame_id']): r for r in read(coarse_path)}
    timeline = list(read(timeline_path))
    b2 = {(int(r['frame_id']),int(r['instance_id'])): r for r in read(b2_path)}
    target = {f for f,r in coarse.items() if r['fallback_reason']=='INSUFFICIENT_BACKGROUND_POSE_SAMPLES'}
    assert len(target)==169 and len(coarse)==827
    snapshots = {r['snapshot_id']: r for r in read(a.source/'full_walking_capture/snapshots.csv')}
    assert all(r['input_hash_before']==r['input_hash_after'] for r in snapshots.values())
    phases = defaultdict(Counter)
    seen = Counter()
    # Raw semantic BACKGROUND is a superset of the coarse 3-pixel exclusion background.
    for r in read(a.source/'full_walking_capture/points.csv'):
        f = int(r['frame_id'])
        if f not in target or r['phase'] not in ('pre_coarse','pre_local_map'):
            continue
        s = snapshots[r['snapshot_id']]
        assert r['timestamp']==coarse[f]['timestamp']==s['timestamp']
        if r['feature_index']=='0': seen[(f,r['phase'])]+=1
        c = phases[(f,r['phase'])]
        c['all_features']+=1
        if r['region']!='BACKGROUND': continue
        c['raw_background']+=1
        associated = r['has_map_point']=='1'
        if not associated: continue
        c['associated']+=1
        assert r['proposed_policy']=='0', 'Background policy unexpectedly excluded'
        if r['outlier']=='1': continue
        c['nonoutlier']+=1
        z = num(r,'depth_m')
        c['nonoutlier_valid_depth_independent']+=z is not None and .3<=z<=5.
        depth_bin=('NONFINITE' if z is None else 'NONPOSITIVE' if z<=0 else
                   'POSITIVE_LT_0.3M' if z<.3 else 'GT_5M' if z>5. else 'VALID_0.3_TO_5M')
        c['depth_bin_'+depth_bin]+=1
        if r['map_bad']=='1': continue
        c['not_bad']+=1
        if int(r['map_observations'])<1: continue
        c['observed']+=1
        z = num(r,'depth_m')
        if z is None or not .3<=z<=5.: continue
        c['depth_range']+=1
        if (s['has_pose']!='1' or num(r,'predicted_z') is None or num(r,'predicted_z')<=0
                or num(r,'reprojection_px') is None): continue
        c['finite_projection']+=1
    assert all(seen[(f,phase)]==1 for f in target for phase in ('pre_coarse','pre_local_map'))
    funnel=[]
    for f in sorted(target):
        c=coarse[f]; pre=phases[(f,'pre_coarse')]; post=phases[(f,'pre_local_map')]
        bg=int(c['background_features']); ins=int(c['background_inliers']); samples=int(c['background_pose_samples'])
        assert pre['raw_background']==post['raw_background']
        annulus=pre['raw_background']-bg
        assert annulus>=0
        alo=max(ins,pre['associated']-annulus)
        ahi=min(bg,pre['associated'])
        assert 0<=alo<=ahi<=bg and 0<=samples<=ins
        assert int(c['background_pose_invalid'])==0
        row=dict(frame_id=f,timestamp=c['timestamp'],raw_semantic_background=pre['raw_background'],
                 excluded_annulus_count=annulus,background_features=bg,
                 original_bg_associated_lower=alo,original_bg_associated_upper=ahi,
                 original_matching_loss_lower=bg-ahi,original_matching_loss_upper=bg-alo,
                 original_matching_retention_lower=alo/bg,original_matching_retention_upper=ahi/bg,
                 bg_post_coarse_inliers=ins,optimizer_association_loss_lower=alo-ins,
                 optimizer_association_loss_upper=ahi-ins,post_inlier_joint_quality_loss=ins-samples,
                 background_pose_matches=int(c['background_pose_matches']),background_pose_samples=samples,
                 exact_compound_raw_to_inlier_loss=bg-ins,exact_compound_raw_to_inlier_retention=ins/bg,
                 exact_inlier_to_sample_retention=samples/ins if ins else '',
                 overall_retention=samples/bg,background_pose_inlier_ratio=c['background_pose_inlier_ratio'],
                 background_reprojection_median_px=c['background_reprojection_median_px'],
                 background_grid_coverage=c['background_grid_coverage'])
        for phase, counts in [('pre_coarse',pre),('pre_local_map',post)]:
            for key in ('all_features','raw_background','associated','nonoutlier','nonoutlier_valid_depth_independent','not_bad','observed','depth_range','finite_projection'):
                row[phase+'_'+key]=counts[key]
            for key in ('NONFINITE','NONPOSITIVE','POSITIVE_LT_0.3M','GT_5M','VALID_0.3_TO_5M'):
                row[phase+'_depth_bin_'+key]=counts['depth_bin_'+key]
        # Frame-owned depths and associations are unchanged across this boundary.
        # Avoid using mutable MapPoint bad/observation flags to assign exact runtime losses.
        nonoutlier_annulus=post['nonoutlier']-ins
        invalid_depth_raw=post['nonoutlier']-post['nonoutlier_valid_depth_independent']
        assert 0<=nonoutlier_annulus<=annulus
        row['post_bg_invalid_depth_loss_lower']=max(0,invalid_depth_raw-nonoutlier_annulus)
        row['post_bg_invalid_depth_loss_upper']=min(ins-samples,invalid_depth_raw)
        assert row['post_bg_invalid_depth_loss_lower']<=row['post_bg_invalid_depth_loss_upper']
        # Same-time post-coarse nested subsets; annulus identity is unlogged.
        # Intersect raw-subset bounds with known coarse-background inlier universe.
        for key in ('nonoutlier','not_bad','observed','depth_range','finite_projection'):
            row['post_bg_'+key+'_lower']=max(samples,post[key]-annulus)
            row['post_bg_'+key+'_upper']=min(ins,post[key])
            assert row['post_bg_'+key+'_lower']<=row['post_bg_'+key+'_upper']
        funnel.append(row)
    write(out/'bg_funnel_169_frames.csv',funnel)
    metrics=['background_features','background_pose_matches','bg_post_coarse_inliers','background_pose_samples',
             'original_matching_loss_lower','original_matching_loss_upper','optimizer_association_loss_lower',
             'optimizer_association_loss_upper','post_inlier_joint_quality_loss','overall_retention']
    stats=[dict(metric=k,**describe([r[k] for r in funnel])) for k in metrics]
    write(out/'bg_funnel_metric_distribution.csv',stats)
    # Bounds are linked framewise; no subtraction of independently computed medians.
    bsum=sum(r['background_features'] for r in funnel)
    isum=sum(r['bg_post_coarse_inliers'] for r in funnel)
    ssum=sum(r['background_pose_samples'] for r in funnel)
    matching_lo=sum(r['original_matching_loss_lower'] for r in funnel)
    matching_hi=sum(r['original_matching_loss_upper'] for r in funnel)
    opt_lo=sum(r['optimizer_association_loss_lower'] for r in funnel)
    opt_hi=sum(r['optimizer_association_loss_upper'] for r in funnel)
    exact=[dict(stage='coarse_exclusion_background',input_count=bsum,retained_count=bsum,loss=0,retention=1),
           dict(stage='associated_and_post_coarse_nonoutlier',input_count=bsum,retained_count=isum,loss=bsum-isum,retention=isum/bsum),
           dict(stage='observed_map_valid_depth_finite_projection',input_count=isum,retained_count=ssum,loss=isum-ssum,retention=ssum/isum)]
    write(out/'bg_funnel_exact_compound_stages.csv',exact)
    bounds=[dict(stage='original_matching_association',input_count=bsum,loss_lower=matching_lo,loss_upper=matching_hi,
                 retained_lower=bsum-matching_hi,retained_upper=bsum-matching_lo),
            dict(stage='coarse_optimizer_and_association_cleanup',input_count='',loss_lower=opt_lo,loss_upper=opt_hi,
                 retained_lower=isum,retained_upper=isum),
            dict(stage='post_inlier_map_depth_numeric_joint',input_count=isum,loss_lower=isum-ssum,loss_upper=isum-ssum,
                 retained_lower=ssum,retained_upper=ssum)]
    write(out/'bg_funnel_stage_bounds.csv',bounds)
    nested=[]
    # Raw-mask post-coarse diagnostic is exact for its own denominator, not the coarse dilated mask.
    prev=sum(r['pre_local_map_nonoutlier'] for r in funnel)
    for key in ('nonoutlier','not_bad','observed','depth_range','finite_projection'):
        count=sum(r['pre_local_map_'+key] for r in funnel)
        nested.append(dict(stage=key,raw_mask_background_count=count,raw_mask_loss=prev-count,
            coarse_dilated_background_lower=sum(r['post_bg_'+key+'_lower'] for r in funnel),
            coarse_dilated_background_upper=sum(r['post_bg_'+key+'_upper'] for r in funnel)))
        prev=count
    write(out/'bg_post_coarse_nested_subsets.csv',nested)
    depth_rows=[]
    for key in ('NONFINITE','NONPOSITIVE','POSITIVE_LT_0.3M','GT_5M','VALID_0.3_TO_5M'):
        lows=[];highs=[]
        for r in funnel:
            count=r['pre_local_map_depth_bin_'+key]
            ann=r['pre_local_map_nonoutlier']-r['bg_post_coarse_inliers']
            lows.append(max(0,count-ann))
            highs.append(min(r['bg_post_coarse_inliers'],count))
        depth_rows.append(dict(depth_category=key,
            raw_mask_background_inlier_count=sum(r['pre_local_map_depth_bin_'+key] for r in funnel),
            coarse_dilated_background_inlier_lower=sum(lows),coarse_dilated_background_inlier_upper=sum(highs)))
    write(out/'bg_inlier_depth_categories.csv',depth_rows)

    # Weak-pose episodes and direct dependence of frame pairs, without inferring physical causality.
    weak={f for f,r in coarse.items() if r['reliable']=='0'}
    runs=[]; current=[]
    for f in sorted(weak):
        if current and f!=current[-1]+1: runs.append(current);current=[]
        current.append(f)
    if current: runs.append(current)
    run_id={f:i for i,rr in enumerate(runs) for f in rr}
    pose_rows=[]; matrix=defaultdict(lambda:dict(frames=set(),obs=0))
    for r in timeline:
        if r['state']!='P' or r['geometry_reason']!='POSE_WEAK': continue
        f=int(r['frame_id']); cw=f in weak; pw=f-1 in weak
        if f==0: typ='NO_PREVIOUS_FRAME'
        elif cw and pw: typ='WITHIN_MULTI_FRAME_WEAK_RUN'
        elif cw: typ='ISOLATED_WEAK_FRAME' if len(runs[run_id[f]])==1 else 'WEAK_RUN_ONSET'
        else: typ='RECOVERED_CURRENT_CARRIED_BY_PREVIOUS_WEAK'
        rid=run_id[f] if cw else run_id.get(f-1)
        row=dict(r,weak_pair_type=typ,weak_run_id=rid,weak_run_length=len(runs[rid]) if rid is not None else 0)
        pose_rows.append(row)
        k=(r['previous_pose_reason'],r['current_pose_reason'])
        matrix[k]['frames'].add(f);matrix[k]['obs']+=1
    assert len(pose_rows)==272
    assert sum(r['weak_pair_type']=='WITHIN_MULTI_FRAME_WEAK_RUN' for r in pose_rows)==242
    write(out/'pose_weak_272_observations.csv',pose_rows)
    write(out/'pose_weak_source_matrix.csv',[
        dict(previous_reason=k[0],current_reason=k[1],unique_pair_frames=len(v['frames']),instance_observations=v['obs'])
        for k,v in sorted(matrix.items())])
    write(out/'pose_weak_pair_type_summary.csv',[
        dict(pair_type=typ,instance_observations=sum(r['weak_pair_type']==typ for r in pose_rows),
             unique_pair_frames=len({r['frame_id'] for r in pose_rows if r['weak_pair_type']==typ}))
        for typ in sorted({r['weak_pair_type'] for r in pose_rows})])
    episode_rows=[]
    for i,rr in enumerate(runs):
        affected=set(rr)|{rr[-1]+1} if rr[-1]+1 in coarse else set(rr)
        matched=[r for r in pose_rows if int(r['frame_id']) in affected]
        episode_rows.append(dict(weak_run_id=i,start_frame=rr[0],end_frame=rr[-1],weak_frames=len(rr),
            duration_s=float(coarse[rr[-1]]['timestamp'])-float(coarse[rr[0]]['timestamp']),
            start_reason=coarse[rr[0]]['fallback_reason'],
            trigger_counts=json.dumps(dict(Counter(coarse[f]['fallback_reason'] for f in rr)),sort_keys=True),
            potential_pair_frames=len(affected),observed_P_pose_weak=len(matched),
            recovered_tail_frame=rr[-1]+1 if rr[-1]+1 in coarse else '',
            recovered_tail_P_observations=sum(r['weak_pair_type']=='RECOVERED_CURRENT_CARRIED_BY_PREVIOUS_WEAK' for r in matched)))
    write(out/'weak_pose_episodes.csv',episode_rows)
    frame_rows=[]
    for f,c in coarse.items():
        frame_rows.append(dict(frame_id=f,timestamp=c['timestamp'],current_weak=int(f in weak),previous_weak=int(f-1 in weak),
            current_reason=c['fallback_reason'] or 'COARSE_POSE_RELIABLE',
            previous_reason=(coarse[f-1]['fallback_reason'] or 'COARSE_POSE_RELIABLE') if f-1 in coarse else 'NO_PREVIOUS_FRAME',
            weak_run_id=run_id.get(f,''),background_features=c['background_features'],
            background_inliers=c['background_inliers'],background_pose_samples=c['background_pose_samples'],
            P_pose_weak_observations=sum(int(r['frame_id'])==f for r in pose_rows)))
    write(out/'coarse_pose_frame_sources.csv',frame_rows)

    # Shared B2 reference: retain per-instance rows and separately deduplicate by frame.
    refs=[]; byframe={}
    for r in timeline:
        if r['state']!='P' or r['geometry_reason']!='INSUFFICIENT_BACKGROUND_REFERENCE': continue
        f=int(r['frame_id']); b=b2[(f,int(r['instance_id']))]; c=coarse[f]
        n=int(b['background_sample_count']); assert 0<n<50 and b['pose_valid']=='1'
        bucket='01-29' if n<30 else '30-39' if n<40 else '40-49'
        median=float(b['background_median_r3d']);sigma=float(b['background_sigma_r3d'])
        row=dict(frame_id=f,timestamp=b['timestamp'],instance_id=r['instance_id'],track_id=r['track_id'],
            reference_bin=bucket,background_pair_count=n,background_median_r3d_m=median,
            background_sigma_r3d_m=sigma,sigma_floor_active=int(abs(sigma-.01)<1e-8),
            mad_m_if_unfloored=sigma/1.4826 if sigma>.01000001 else '',
            mad_upper_bound_m_if_floored=.01/1.4826 if abs(sigma-.01)<1e-8 else '',
            current_coarse_reprojection_px=float(c['background_reprojection_median_px']),
            previous_coarse_reprojection_px=float(coarse[f-1]['background_reprojection_median_px']),
            current_grid_coverage=float(c['background_grid_coverage']),
            previous_grid_coverage=float(coarse[f-1]['background_grid_coverage']),
            current_coarse_samples=int(c['background_pose_samples']),
            previous_coarse_samples=int(coarse[f-1]['background_pose_samples']),
            instance_median_r3d_m=b['median_r3d'],instance_valid_count=b['valid_count'])
        assert c['reliable']==coarse[f-1]['reliable']=='1'
        if f in byframe:
            assert all(row[k]==byframe[f][k] for k in ['background_pair_count','background_median_r3d_m','background_sigma_r3d_m'])
            byframe[f]['instance_observations']+=1
        else: byframe[f]=dict(row,instance_observations=1)
        refs.append(row)
    assert len(refs)==187
    write(out/'b2_reference_187_observations.csv',refs)
    write(out/'b2_reference_unique_frames.csv',byframe.values())
    refstats=[]
    for unit,values in [('instance_observation',refs),('unique_frame',list(byframe.values()))]:
        for bucket in ('ALL','01-29','30-39','40-49','30-49'):
            rr=[r for r in values if bucket=='ALL' or r['reference_bin']==bucket or bucket=='30-49' and r['background_pair_count']>=30]
            for metric in ['background_pair_count','background_median_r3d_m','background_sigma_r3d_m',
                           'current_coarse_reprojection_px','previous_coarse_reprojection_px',
                           'current_grid_coverage','previous_grid_coverage']:
                refstats.append(dict(unit=unit,reference_bin=bucket,metric=metric,
                                     floor_active_count=sum(r['sigma_floor_active'] for r in rr),**describe([r[metric] for r in rr])))
    write(out/'b2_reference_bin_statistics.csv',refstats)
    # Unit-safe classification: reliable moving evidence is an explicit remainder, not forced into three classes.
    classes=[];classsumm=[];classframes=[]; pointstats=defaultdict(Counter);mapids=defaultdict(set)
    for name in ('full_walking','full_sitting'):
        ts=list(read(a.audit/'state_audit'/name/'instance_timeline.csv'))
        pp={(int(r['frame_id']),int(r['instance_id'])):r for r in ts if r['state']=='P'}
        for r in pp.values(): classes.append(dict(sequence=name,diagnostic_class=category(r['geometry_reason']),**r))
        for r in read(a.audit/'point_profile'/name/'P_point_evidence.csv'):
            t=pp[(int(r['frame_id']),int(r['instance_id']))]; cat=category(t['geometry_reason'])
            assert r['track_id']==t['track_id']
            key=(name,cat);pointstats[key]['P_interior_feature_observations']+=1
            if r['associated']=='True':
                pointstats[key]['associated_observations']+=1
                mapids[key].add((r['sequence_epoch'],r['map_id'],r['map_point_id']))
            pointstats[key]['review_candidates']+=r['review_candidate']=='True'
        groups=defaultdict(list)
        for r in pp.values(): groups[category(r['geometry_reason'])].append(r)
        for cat,rr in groups.items():
            hist=Counter(int(r['frame_id']) for r in rr)
            for f,n in sorted(hist.items()):classframes.append(dict(sequence=name,diagnostic_class=cat,frame_id=f,instance_observations=n))
            classsumm.append(dict(sequence=name,diagnostic_class=cat,instance_observations=len(rr),
                unique_frames=len(hist),distinct_track_ids=len({r['track_id'] for r in rr}),
                first_frame=min(hist),last_frame=max(hist),
                geometry_reasons=json.dumps(dict(Counter(r['geometry_reason'] for r in rr)),sort_keys=True),
                distinct_associated_map_ids=len(mapids[(name,cat)]),
                **{k:pointstats[(name,cat)][k] for k in ('P_interior_feature_observations','associated_observations','review_candidates')}))
    write(out/'P_class_observations.csv',classes)
    write(out/'P_class_summary.csv',classsumm)
    write(out/'P_class_frame_distribution.csv',classframes)
    # Maximal contiguous detected episodes for each track and diagnostic class.
    groups=defaultdict(list)
    for r in classes: groups[(r['sequence'],r['sequence_id'],r['track_id'])].append(r)
    class_episodes=[]
    for key,rr in groups.items():
        rr.sort(key=lambda r:int(r['frame_id']));active=[]
        def finish():
            if active:class_episodes.append(dict(sequence=key[0],sequence_id=key[1],track_id=key[2],
                diagnostic_class=active[0]['diagnostic_class'],first_frame=active[0]['frame_id'],last_frame=active[-1]['frame_id'],
                observations=len(active),duration_s=float(active[-1]['timestamp'])-float(active[0]['timestamp']),
                reasons=json.dumps(dict(Counter(r['geometry_reason'] for r in active)),sort_keys=True)))
        for r in rr:
            if active and (int(r['frame_id'])!=int(active[-1]['frame_id'])+1 or r['diagnostic_class']!=active[-1]['diagnostic_class']):finish();active=[]
            active.append(r)
        finish()
    class_episodes.sort(key=lambda r:-r['observations'])
    write(out/'P_class_contiguous_episodes.csv',class_episodes)
    # Reference frames near passing threshold are contextual controls, not labelled true background.
    controls={}
    for b in b2.values():
        f=int(b['frame_id']);n=int(b['background_sample_count'])
        if b['pose_valid']=='1' and n>=50 and f not in controls:
            controls[f]=dict(frame_id=f,background_pair_count=n,
                background_median_r3d_m=float(b['background_median_r3d']),background_sigma_r3d_m=float(b['background_sigma_r3d']),
                control_bin='50-59' if n<60 else '60+')
    write(out/'b2_reference_above50_context_controls.csv',controls.values())
    write(out/'b2_reference_above50_control_statistics.csv',[
        dict(control_bin=bn,metric=k,**describe([r[k] for r in controls.values() if r['control_bin']==bn]))
        for bn in ('50-59','60+') for k in ('background_pair_count','background_median_r3d_m','background_sigma_r3d_m')])
    summary=dict(target_frames=len(target),exact_funnel=exact,stage_bounds=bounds,
        post_inlier_depth_loss_lower=sum(r['post_bg_invalid_depth_loss_lower'] for r in funnel),
        post_inlier_depth_loss_upper=sum(r['post_bg_invalid_depth_loss_upper'] for r in funnel),
        matching_loss_larger_than_other_stages_proven=matching_lo>max(opt_hi,isum-ssum),
        weak_frames=len(weak),weak_episodes=len(runs),isolated_weak_frames=sum(len(rr)==1 for rr in runs),
        longest_weak_episode=max(episode_rows,key=lambda r:r['weak_frames']),
        pose_weak_instance_observations=len(pose_rows),pose_weak_unique_frames=len({r['frame_id'] for r in pose_rows}),
        weak_pair_types=dict(Counter(r['weak_pair_type'] for r in pose_rows)),
        B2_insufficient_reference_instance_observations=len(refs),B2_insufficient_reference_unique_frames=len(byframe),
        P_classes=classsumm,
        unavailable=['Exact dilated-mask membership per feature','Preoptimizer per-gate bad/observation/depth counters for exact dilated background',
                     'Individual B2 background residuals/IDs/depth bins/spatial positions','Independent motion truth and post-optimizer survival for unlabelled candidates'])
    (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    inputs=[coarse_path,b2_path,timeline_path,a.source/'full_walking_capture/snapshots.csv',a.source/'full_walking_capture/points.csv',run/'effective_config.yaml']
    inputs += [a.audit/'state_audit/full_sitting/instance_timeline.csv']
    inputs += [a.audit/'point_profile'/name/'P_point_evidence.csv' for name in ('full_walking','full_sitting')]
    (out/'input_sha256.json').write_text(json.dumps({str(p):digest(p) for p in inputs},indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k!='P_classes'},ensure_ascii=False,indent=2))


if __name__=='__main__': main()
