#!/usr/bin/env python3
"""Describe labelled point evidence; do not tune thresholds or change SLAM policies."""
import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import statistics


def read_rows(path):
    with path.open(newline='') as stream:
        yield from csv.DictReader(stream)


def finite(row, name):
    try:
        value = float(row[name])
        return value if math.isfinite(value) else None
    except (KeyError, ValueError):
        return None


def describe(values):
    return dict(n=len(values), median=statistics.median(values), minimum=min(values), maximum=max(values)) if values else dict(n=0)


def auc(static, moving):
    # Exact empirical rank statistic with half credit for ties. This is a
    # descriptive development-set statistic, not independent classifier accuracy.
    if not static or not moving:
        return None
    return sum((m > s)+.5*(m == s) for m in moving for s in static)/(len(static)*len(moving))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--verified-labels', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    annotations = json.loads(args.verified_labels.read_text())
    lookup = {(r['sequence'], r['frame_id'], r['feature_index']): r for r in annotations['point_labels']}
    assert len(lookup) == len(annotations['point_labels'])
    points = []
    for name, sequence in [('full_sitting', 'fr3_sitting_static'), ('full_walking', 'fr3_walking_xyz')]:
        capture = args.root/(name+'_capture')
        snapshots = {r['snapshot_id']: r for r in read_rows(capture/'snapshots.csv')}
        prelocal = {r['frame_id']: r for r in snapshots.values() if r['phase'] == 'pre_local_map'}
        interframe = {}
        for row in read_rows(args.root/(name+'_analysis')/'same_id_interframe.csv'):
            if row['phase'] == 'pre_pose_optimization':
                key = (int(row['frame_id']), int(row['feature_index']))
                assert key not in interframe
                interframe[key] = row
        for row in read_rows(capture/'points.csv'):
            if row['phase'] != 'pre_pose_optimization':
                continue
            key = (sequence, int(row['frame_id']), int(row['feature_index']))
            label = lookup.get(key)
            if not label:
                continue
            pose = snapshots[row['snapshot_id']]
            if row['frame_id'] in prelocal:
                assert all(pose[f't{r}{c}'] == prelocal[row['frame_id']][f't{r}{c}']
                           for r in range(3) for c in range(4)), 'Fine-entry pose changed from coarse snapshot'
            record = dict(sequence=sequence, task_id=label['task_id'], frame_id=key[1],
                feature_index=key[2], truth=label['label'], region=row['region'], state=row['current_state'],
                policy=int(row['proposed_policy']), associated=int(row['has_map_point']),
                pose_reliable=int(pose['pose_reliable']), depth_quality=int(row['depth_quality_valid']),
                map_bad=int(row['map_bad']), outlier=int(row['outlier']),
                depth_m=finite(row, 'depth_m'), predicted_depth_m=finite(row, 'predicted_z'),
                map_residual_m=finite(row, 'map_residual_m'), reprojection_px=finite(row, 'reprojection_px'))
            record['baseline_allowed'] = record['policy'] in (0, 1)
            record['baseline_allowed_association'] = bool(record['baseline_allowed'] and record['associated'])
            context = (record['associated'] and record['pose_reliable'] and not record['map_bad'] and not record['outlier'])
            record['map_context'] = bool(context and record['depth_quality'] and record['map_residual_m'] is not None)
            record['reprojection_context'] = bool(context and record['reprojection_px'] is not None)
            pair = interframe.get((key[1], key[2]))
            record['pair_available'] = pair is not None
            record['pair_context'] = bool(pair and all(pair[k] == '1' for k in
                ['two_pose_reliable', 'two_depth_quality_pass', 'two_nonoutlier', 'two_map_not_bad']))
            record['interframe_r3d_m'] = float(pair['raw_r3d_m']) if pair else None
            # Existing StaticDepthWeight equation with unchanged unified-config
            # values. It is OFF in the captured baseline; this is an offline
            # evaluation on the saved map/pose snapshot, not actual applied weights.
            z, predicted = record['depth_m'], record['predicted_depth_m']
            weight_valid = bool(record['associated'] and record['baseline_allowed'] and record['pose_reliable']
                                and not record['map_bad'] and z is not None and z > 0
                                and predicted is not None and predicted > 0)
            record['existing_depth_weight_valid'] = weight_valid
            record['existing_depth_u'] = abs(z-predicted)/(.01+.01*z*z) if weight_valid else None
            record['existing_depth_weight_offline'] = max(.10, 1/(1+record['existing_depth_u']**2)) if weight_valid else None
            points.append(record)
    assert len(points) == len(lookup)
    with (args.output/'labelled_point_evidence.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(points[0]))
        writer.writeheader()
        writer.writerows(points)
    group_counts = defaultdict(Counter)
    for row in points:
        count = group_counts[(row['sequence'], row['truth'], row['region'], row['state'])]
        count['points'] += 1
        count['associated'] += row['associated']
        count['allowed_association'] += row['baseline_allowed_association']
        count['excluded_association'] += row['associated'] and not row['baseline_allowed']
    cues = []
    subset = [r for r in points if r['state'] == 'S' and r['region'] == 'INTERIOR']
    for cue, condition in [('map_residual_m', 'map_context'), ('reprojection_px', 'reprojection_context'),
                           ('interframe_r3d_m', 'pair_context'), ('existing_depth_u', 'existing_depth_weight_valid')]:
        static = [r[cue] for r in subset if r['truth'] == 'STATIC' and r[condition]]
        moving = [r[cue] for r in subset if r['truth'] == 'MOVING' and r[condition]]
        per_task = []
        for task in sorted({r['task_id'] for r in subset}):
            a = [r[cue] for r in subset if r['task_id'] == task and r['truth'] == 'STATIC' and r[condition]]
            b = [r[cue] for r in subset if r['task_id'] == task and r['truth'] == 'MOVING' and r[condition]]
            per_task.append(dict(task_id=task, static=describe(a), moving=describe(b), descriptive_auc=auc(a, b)))
        cues.append(dict(cue=cue, scope='S instance interior only', static=describe(static), moving=describe(moving),
                         all_static_points=sum(r['truth'] == 'STATIC' for r in subset),
                         all_moving_points=sum(r['truth'] == 'MOVING' for r in subset),
                         descriptive_auc=auc(static, moving), per_task=per_task))
    static_pd = [r for r in points if r['truth'] == 'STATIC' and r['state'] in ('P', 'D') and r['region'] == 'INTERIOR']
    moving_s = [r for r in points if r['truth'] == 'MOVING' and r['state'] == 'S' and r['region'] == 'INTERIOR']
    summary = dict(labelled_points=len(points),
        groups=[dict(sequence=k[0], truth=k[1], region=k[2], state=k[3], **v) for k, v in sorted(group_counts.items())],
        S_interior_motion=dict(labelled=len(moving_s), associated=sum(r['associated'] for r in moving_s),
                               allowed_association=sum(r['baseline_allowed_association'] for r in moving_s)),
        PD_interior_static=dict(labelled=len(static_pd), associated=sum(r['associated'] for r in static_pd)),
        point_evidence_cues=cues,
        step3_original_gate_release=dict(status='NOT_SUPPORTED_BY_CURRENT_LABELS' if not static_pd else 'REQUIRES_FURTHER_EVIDENCE',
            reason='Current reviewed P/D instances contain no labelled static interior points; recovery benefit cannot be evaluated.',
            implemented=False, action_run=False, ATE_run=False),
        limitations=['No thresholds selected or tuned on these labels.',
            'Small related development samples; empirical AUC is not independent test accuracy.',
            'Available-cue subsets differ; always inspect coverage and per-task statistics.',
            'Low residual is not independently established static evidence.',
            'Depth weights are hypothetical values from existing equation; baseline weighting remained OFF.',
            'Allowed associations are optimizer inputs; final robust-optimizer survival and causal pose impact are not captured.'])
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({k: v for k, v in summary.items() if k != 'point_evidence_cues'}, indent=2))


if __name__ == '__main__':
    main()
