#!/usr/bin/env python3
"""Upstream matching/depth diagnosis from frozen CSVs; never loads SLAM."""
import argparse
import csv
import hashlib
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
import statistics as st


def rows(p):
    with p.open(newline='') as f:
        yield from csv.DictReader(f)


def write(p, rr):
    rr=list(rr);fields=list(dict.fromkeys(k for r in rr for k in r)) or ['no_records']
    with p.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rr)


def number(r,k):
    try:
        x=float(r[k]);return x if math.isfinite(x) else None
    except (KeyError,ValueError):return None


def depthcat(z):
    if z is None:return 'NONFINITE'
    if z==-1:return 'SENTINEL_MINUS_ONE'
    if z==0:return 'ZERO'
    if z<0:return 'OTHER_NEGATIVE'
    if z<.3:return 'POSITIVE_LT_0.3M'
    if z>5:return 'GT_5M'
    return 'VALID_0.3_TO_5M'


def summary(v):
    v=sorted(v)
    if not v:return dict(n=0)
    def q(p):
        x=(len(v)-1)*p;i=int(x);return v[i]+(v[min(i+1,len(v)-1)]-v[i])*(x-i)
    return dict(n=len(v),minimum=v[0],p25=q(.25),median=st.median(v),p75=q(.75),maximum=v[-1])


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    out=a.output/'statistics';out.mkdir(exist_ok=False)
    source=Path('results/point_policy_diagnosis_20261204T100312580309Z')
    prev=Path('results/bg_support_funnel_20261204T125150139442Z/statistics_release')
    run=source/'full_walking_run'
    coarse_path=next(run.glob('coarse_pose_quality_*.csv'));filter_path=next(run.glob('coarse_feature_filter_*.csv'))
    coarse={int(r['frame_id']):r for r in rows(coarse_path)}
    filters={int(r['frame_id']):r for r in rows(filter_path)}
    target={f for f,r in coarse.items() if r['fallback_reason']=='INSUFFICIENT_BACKGROUND_POSE_SAMPLES'}
    assert len(target)==169
    snapshots={r['snapshot_id']:r for r in rows(source/'full_walking_capture/snapshots.csv')}
    assert all(r['input_hash_before']==r['input_hash_after'] for r in snapshots.values())
    counters=defaultdict(Counter);idsets=defaultdict(set);point_rows=[];hist=Counter();spatial=Counter()
    # Retain stage aggregates for all available frames; individual depths only for the 169 target frames.
    for r in rows(source/'full_walking_capture/points.csv'):
        f=int(r['frame_id']);phase=r['phase'];key=(f,phase)
        assert r['timestamp']==snapshots[r['snapshot_id']]['timestamp']
        if r['has_map_point']=='1':
            mp=(r['sequence_id'],r['map_id'],r['map_point_id'])
            idsets[(f,phase,'all')].add(mp)
            if r['region']=='BACKGROUND':idsets[(f,phase,'background')].add(mp)
        if phase not in ('pre_coarse','pre_local_map') or r['region']!='BACKGROUND':continue
        c=counters[key];c['raw_background']+=1
        z=number(r,'depth_m');cat=depthcat(z);associated=r['has_map_point']=='1'
        c['associated' if associated else 'unassociated']+=1
        if phase=='pre_coarse':c[('associated_' if associated else 'unassociated_')+cat]+=1
        if not associated or r['outlier']=='1':continue
        c['associated_nonoutlier']+=1;c[cat]+=1
        c['diagnostic_quality_'+r['depth_quality_reason']]+=1
        if f not in target or phase!='pre_local_map':continue
        u,v=float(r['u']),float(r['v'])
        diff=int((math.floor(u),math.floor(v))!=(round(u),round(v)))
        tie=int(u%1==.5 or v%1==.5)
        record=dict(frame_id=f,timestamp=r['timestamp'],feature_index=int(r['feature_index']),
            map_point_id=r['map_point_id'],sequence_id=r['sequence_id'],map_id=r['map_id'],u=u,v=v,octave=int(r['octave']),
            depth_m=r['depth_m'],depth_category=cat,depth_quality_valid=r['depth_quality_valid'],
            depth_quality_reason=r['depth_quality_reason'],depth_valid_samples=r['depth_valid_samples'],
            depth_eligible_samples=r['depth_eligible_samples'],depth_median_m=r['depth_median_m'],
            depth_spread_m=r['depth_spread_m'],floor_vs_nearest_even_pixel_diff=diff,half_pixel_tie=tie,
            map_bad=r['map_bad'],map_observations=r['map_observations'])
        point_rows.append(record)
        hist[(cat,r['depth_quality_reason'])]+=1
        spatial[(cat,int(v*3/480),int(u*4/640),int(r['octave']))]+=1
    write(out/'target169_raw_background_inlier_depth_observations.csv',point_rows)
    write(out/'depth_category_vs_neighborhood_quality.csv',[
        dict(depth_category=k[0],neighborhood_reason=k[1],raw_background_inlier_observations=v)
        for k,v in sorted(hist.items())])
    write(out/'depth_spatial_octave_distribution.csv',[
        dict(depth_category=k[0],grid_row=k[1],grid_column=k[2],octave=k[3],raw_background_inlier_observations=v)
        for k,v in sorted(spatial.items())])
    cats=['SENTINEL_MINUS_ONE','ZERO','OTHER_NEGATIVE','NONFINITE','POSITIVE_LT_0.3M','GT_5M','VALID_0.3_TO_5M']
    depthframes=[];upstream=[]
    old={int(r['frame_id']):r for r in rows(prev/'bg_funnel_169_frames.csv')}
    for f,c in sorted(coarse.items()):
        post=counters[(f,'pre_local_map')];pre=counters[(f,'pre_coarse')]
        has=bool(post)
        row=dict(frame_id=f,timestamp=c['timestamp'],target169=int(f in target),snapshot_available=int(has),
            coarse_reason=c['fallback_reason'] or 'COARSE_POSE_RELIABLE',coarse_reliable=c['reliable'],
            background_inliers=int(c['background_inliers']),background_pose_samples=int(c['background_pose_samples']),
            raw_background_inlier_observations=post['associated_nonoutlier'] if has else '')
        if has:
            ann=post['associated_nonoutlier']-int(c['background_inliers']);assert ann>=0
            row['inlier_annulus_count']=ann
            for cat in cats:
                n=post[cat];row['raw_'+cat]=n
                row['coarse_'+cat+'_lower']=max(0,n-ann)
                row['coarse_'+cat+'_upper']=min(int(c['background_inliers']),n)
            row['raw_invalid_depth_rate']=(post['associated_nonoutlier']-post['VALID_0.3_TO_5M'])/post['associated_nonoutlier'] if post['associated_nonoutlier'] else ''
        depthframes.append(row)
        if f not in target:continue
        flt=filters[f];o=old[f]
        assert flt['branch']=='motion_model'
        assert pre['associated']==int(o['pre_coarse_associated'])
        assert post['associated_nonoutlier']==int(o['pre_local_map_nonoutlier'])
        current=idsets[(f,'pre_coarse','background')];previous=idsets[(f-1,'pre_pose_optimization','all')]
        previousbg=idsets[(f-1,'pre_pose_optimization','background')]
        upstream.append(dict(frame_id=f,timestamp=c['timestamp'],branch=flt['branch'],
            all_region_matches_before=int(flt['coarse_matches_before']),all_region_coarse_rejected=int(flt['coarse_policy_rejected']),
            all_region_matches_after=int(flt['coarse_matches_after']),all_region_coarse_inliers=int(flt['coarse_inliers']),
            coarse_fallback=flt['coarse_fallback'],background_features=int(c['background_features']),
            raw_background=pre['raw_background'],raw_background_associated=pre['associated'],raw_background_unassociated=pre['unassociated'],
            dilated_bg_associated_lower=int(o['original_bg_associated_lower']),dilated_bg_associated_upper=int(o['original_bg_associated_upper']),
            current_original_raw_bg_distinct_map_ids=len(current),
            previous_pre_fine_snapshot_distinct_map_ids=len(previous),previous_pre_fine_raw_bg_distinct_map_ids=len(previousbg),
            shared_ids_with_previous_pre_fine_all=len(current&previous),shared_ids_with_previous_pre_fine_raw_bg=len(current&previousbg),
            previous_snapshot_is_actual_lastframe_input=0,
            **{'raw_bg_unassociated_'+cat:pre['unassociated_'+cat] for cat in cats}))
    write(out/'depth_frame_distribution.csv',depthframes)
    write(out/'upstream_matching_target169.csv',upstream)
    aggregate=[]
    for cat in cats:
        rr=[r for r in depthframes if r['target169']]
        raw=sum(r['raw_'+cat] for r in rr)
        pts=[r for r in point_rows if r['depth_category']==cat]
        aggregate.append(dict(depth_category=cat,raw_background_inlier_observations=raw,
            coarse_background_inlier_lower=sum(r['coarse_'+cat+'_lower'] for r in rr),
            coarse_background_inlier_upper=sum(r['coarse_'+cat+'_upper'] for r in rr),
            raw_observation_frames=sum(r['raw_'+cat]>0 for r in rr),
            coarse_count_positive_lower_frames=sum(r['coarse_'+cat+'_lower']>0 for r in rr),
            neighborhood_quality_valid_raw_observations=sum(r['depth_quality_valid']=='1' for r in pts),
            sampling_pixel_diff_raw_observations=sum(r['floor_vs_nearest_even_pixel_diff'] for r in pts),
            half_pixel_ties=sum(r['half_pixel_tie'] for r in pts)))
    write(out/'depth_category_summary.csv',aggregate)
    # Reason-level runs retain real holes; target frames are not concatenated across gaps.
    for label,predicate in [('target169',lambda f:f in target),('weak230',lambda f:coarse[f]['reliable']=='0')]:
        seqs=[];active=[]
        for f in sorted(coarse):
            if predicate(f):
                if active and f!=active[-1]+1:seqs.append(active);active=[]
                active.append(f)
            elif active:seqs.append(active);active=[]
        if active:seqs.append(active)
        records=[]
        for i,seq in enumerate(seqs):
            fs=[r for r in depthframes if int(r['frame_id']) in seq and r['snapshot_available']]
            rec=dict(segment_id=i,start_frame=seq[0],end_frame=seq[-1],frames=len(seq),
                captured_frames=len(fs),duration_s=float(coarse[seq[-1]]['timestamp'])-float(coarse[seq[0]]['timestamp']),
                background_inlier_observations=sum(int(coarse[f]['background_inliers']) for f in seq),
                effective_background_sample_observations=sum(int(coarse[f]['background_pose_samples']) for f in seq),
                raw_background_inlier_observations=sum(r['raw_background_inlier_observations'] for r in fs) if fs else '')
            for cat in cats:
                rec['raw_'+cat]=sum(r['raw_'+cat] for r in fs) if fs else ''
                rec['coarse_'+cat+'_lower']=sum(r['coarse_'+cat+'_lower'] for r in fs) if fs else ''
                rec['coarse_'+cat+'_upper']=sum(r['coarse_'+cat+'_upper'] for r in fs) if fs else ''
            records.append(rec)
        write(out/(label+'_segments_depth.csv'),records)
    # Reuse prior exact pair-type joins, re-partitioning by the three long weak episodes.
    poses=list(rows(prev/'pose_weak_272_observations.csv'))
    phases=[]
    for lo,hi in [(525,613),(660,713),(162,212)]:
        for flo,fhi,part in [(lo-1,lo-1,'PREVIOUS_RELIABLE_CONTEXT'),(lo,lo,'ONSET'),(lo+1,hi,'INTERIOR'),(hi+1,hi+1,'RECOVERY_TAIL')]:
            fs=[coarse[f] for f in range(flo,fhi+1)]
            pp=[r for r in poses if flo<=int(r['frame_id'])<=fhi]
            dr=[r for r in depthframes if flo<=r['frame_id']<=fhi and r['snapshot_available']]
            phases.append(dict(weak_segment_start=lo,weak_segment_end=hi,phase=part,first_frame=flo,last_frame=fhi,
                frames=len(fs),P_pose_weak_instance_observations=len(pp),P_pose_weak_pair_frames=len({r['frame_id'] for r in pp}),
                pair_type_counts=json.dumps(dict(Counter(r['weak_pair_type'] for r in pp)),sort_keys=True),
                coarse_reason_counts=json.dumps(dict(Counter(r['fallback_reason'] or 'COARSE_POSE_RELIABLE' for r in fs)),sort_keys=True),
                background_sample_count_median=st.median(int(r['background_pose_samples']) for r in fs),
                raw_inlier_minus_one_observations=sum(r['raw_SENTINEL_MINUS_ONE'] for r in dr)))
    write(out/'long_weak_segment_evolution.csv',phases)
    # Per-frame trajectory of log evidence; a frame reference is shared by all instances.
    refs={int(r['frame_id']):r for r in rows(prev/'b2_reference_unique_frames.csv')}
    b2path=next(run.glob('b2_evidence_*/b2_instance_evidence.csv'))
    b2frame=defaultdict(list)
    for r in rows(b2path):b2frame[int(r['frame_id'])].append(r)
    frame_evolution=[]
    for r in depthframes:
        f=r['frame_id'];br=b2frame[f];k=coarse[f]
        frame_evolution.append(dict(r,dt_s=float(k['timestamp'])-float(coarse[f-1]['timestamp']) if f else '',
            previous_coarse_reliable=coarse[f-1]['reliable'] if f else '',
            coarse_background_reprojection_px=k['background_reprojection_median_px'],coarse_grid_coverage=k['background_grid_coverage'],
            B2_instance_observations=len(br),B2_pair_count=br[0]['background_sample_count'] if br else '',
            B2_ref_median_m=br[0]['background_median_r3d'] if br else '',B2_ref_sigma_m=br[0]['background_sigma_r3d'] if br else '',
            B2_instance_reason_counts=json.dumps(dict(Counter(x['decision_reason'] for x in br)),sort_keys=True)))
    write(out/'weak_and_B2_frame_evolution.csv',frame_evolution)
    # No calibrated high-residual cutoff: use two named descriptive levels and top ten by each summary.
    unique=list(refs.values());case_levels=[]
    for name,pred in [('median_gt_0.05m',lambda r:float(r['background_median_r3d_m'])>.05),
                      ('sigma_gt_0.05m',lambda r:float(r['background_sigma_r3d_m'])>.05),
                      ('either_gt_0.05m',lambda r:max(float(r['background_median_r3d_m']),float(r['background_sigma_r3d_m']))>.05)]:
        for bucket in ['ALL','30-49']:
            rr=[r for r in unique if pred(r) and (bucket=='ALL' or int(r['background_pair_count'])>=30)]
            case_levels.append(dict(description=name,reference_count_bin=bucket,unique_frame_references=len(rr),
                                    instance_observations=sum(int(r['instance_observations']) for r in rr)))
    write(out/'high_residual_descriptive_counts.csv',case_levels)
    cases=[]
    for metric in ['background_median_r3d_m','background_sigma_r3d_m']:
        for rank,r in enumerate(sorted(unique,key=lambda r:-float(r[metric]))[:10],1):
            f=int(r['frame_id']);df=next(x for x in depthframes if x['frame_id']==f)
            cases.append(dict(r,rank_metric=metric,rank=rank,dt_s=float(coarse[f]['timestamp'])-float(coarse[f-1]['timestamp']),
                current_target169=int(f in target),current_raw_minus_one=df.get('raw_SENTINEL_MINUS_ONE',''),
                paired_reference_spatial_coverage='NOT_LOGGED',paired_reference_depth_bins='NOT_LOGGED',
                individual_residual_tail='NOT_LOGGED'))
    write(out/'high_residual_top_cases.csv',cases)
    case50=[]
    for f in range(46,55):
        for b in b2frame[f]:
            case50.append(dict(frame_id=f,instance_id=b['instance_id'],track_id=b['track_id'],
                pair_count=b['background_sample_count'],median_m=b['background_median_r3d'],sigma_m=b['background_sigma_r3d'],
                instance_raw_median_m=b['median_r3d'],decision_reason=b['decision_reason'],
                pair_pose_valid=b['pose_valid'],coarse_reason=coarse[f]['fallback_reason'] or 'COARSE_POSE_RELIABLE'))
    write(out/'frame50_B2_context.csv',case50)
    upstats=[]
    for key in ['all_region_matches_before','raw_background_associated','raw_background_unassociated',
                'previous_pre_fine_snapshot_distinct_map_ids','shared_ids_with_previous_pre_fine_all']:
        upstats.append(dict(metric=key,**summary([r[key] for r in upstream])))
    write(out/'upstream_matching_distributions.csv',upstats)
    summary_out=dict(target_frames=len(target),branch_counts=dict(Counter(r['branch'] for r in upstream)),
        original_raw_bg_associated_observations=sum(r['raw_background_associated'] for r in upstream),
        original_raw_bg_unassociated_observations=sum(r['raw_background_unassociated'] for r in upstream),
        depth_categories=aggregate,
        high_residual_descriptive_counts=case_levels,
        nonpositive_depth_examples_exact_values=dict(Counter(r['depth_m'] for r in point_rows if r['depth_category'] in ['SENTINEL_MINUS_ONE','ZERO','OTHER_NEGATIVE'])),
        matching_window_or_descriptor_reject_counts='NOT_LOGGED',actual_LastFrame_input_support='NOT_CAPTURED',
        raw_input_depth_raster='NOT_PRESENT_IN_REPOSITORY_CAPTURE',pointwise_dilated_mask_membership='NOT_LOGGED')
    (out/'summary.json').write_text(json.dumps(summary_out,ensure_ascii=False,indent=2)+'\n')
    inputs=[coarse_path,filter_path,b2path,run/'run.log',source/'full_walking_capture/points.csv',source/'full_walking_capture/snapshots.csv',
            prev/'bg_funnel_169_frames.csv',prev/'pose_weak_272_observations.csv',prev/'b2_reference_unique_frames.csv']
    (out/'input_sha256.json').write_text(json.dumps({str(p):sha(p) for p in inputs},indent=2)+'\n')
    print(json.dumps(summary_out,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
