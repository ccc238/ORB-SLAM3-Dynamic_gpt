#!/usr/bin/env python3
"""Count evidence-supported P-point review candidates without granting use rights."""
import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path


def rows(path):
    with path.open(newline='') as stream:
        yield from csv.DictReader(stream)


def real(row, name):
    try:
        value = float(row[name])
        return value if math.isfinite(value) else None
    except (ValueError, KeyError):
        return None


def write(path, records):
    if not records:
        path.write_text('')
        return
    fields = list(dict.fromkeys(k for row in records for k in row))
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(records)


def analyze(source, name, audit, labels, output):
    capture = source/(name+'_capture')
    sequence = 'fr3_sitting_static' if name == 'full_sitting' else 'fr3_walking_xyz'
    snapshots = {r['snapshot_id']: r for r in rows(capture/'snapshots.csv') if r['phase'] == 'pre_pose_optimization'}
    timeline = {(int(r['frame_id']), int(r['instance_id'])): r for r in rows(audit/name/'instance_timeline.csv')}
    association = {(int(r['frame_id']), int(r['instance_id'])): r for r in rows(next((source/(name+'_run')).glob('instance_association_*.csv')))
                   if r['row_type'] == 'INSTANCE'}
    pairs = {}
    for r in rows(source/(name+'_analysis')/'same_id_interframe.csv'):
        if r['phase'] == 'pre_pose_optimization':
            key = (int(r['frame_id']), int(r['feature_index']))
            assert key not in pairs
            pairs[key] = r
    by_id, pending = defaultdict(list), []
    for r in rows(capture/'points.csv'):
        if r['phase'] != 'pre_pose_optimization': continue
        is_pending = r['region'] == 'INTERIOR' and r['current_state'] == 'P'
        if not is_pending and r['has_map_point'] != '1': continue
        snapshot = snapshots[r['snapshot_id']]
        frame, feature, instance = int(r['frame_id']), int(r['feature_index']), int(r['instance_id'])
        record = dict(sequence=sequence, frame_id=frame, timestamp=float(r['timestamp']), feature_index=feature,
            instance_id=instance, track_id=int(r['track_id']), sequence_epoch=int(r['sequence_id']), map_id=int(r['map_id']),
            u=float(r['u']), v=float(r['v']), region=r['region'], state=r['current_state'],
            associated=r['has_map_point'] == '1', map_point_id=int(r['map_point_id']) if r['map_point_id'] else -1,
            observations=int(r['map_observations']), map_bad=r['map_bad'] == '1', outlier=r['outlier'] == '1',
            depth_quality=r['depth_quality_valid'] == '1', depth_quality_reason=r['depth_quality_reason'],
            depth_m=real(r, 'depth_m'), predicted_depth_m=real(r, 'predicted_z'),
            map_residual_m=real(r, 'map_residual_m'), reprojection_px=real(r, 'reprojection_px'),
            pose_reliable=snapshot['pose_reliable'] == '1', pose_reason=snapshot['pose_reason'])
        record['basic_context'] = bool(record['associated'] and record['pose_reliable'] and record['depth_quality']
            and not record['map_bad'] and not record['outlier'] and record['depth_m'] is not None
            and .3 <= record['depth_m'] <= 5. and record['predicted_depth_m'] is not None and record['predicted_depth_m'] > 0
            and record['map_residual_m'] is not None and record['reprojection_px'] is not None)
        record['observed_map_context'] = record['basic_context'] and record['observations'] >= 1
        if record['associated']:
            by_id[(record['sequence_epoch'], record['map_id'], frame, record['map_point_id'])].append(record)
        if is_pending:
            t = timeline[(frame, instance)]
            record['P_geometry_reason'] = t['geometry_reason']
            record['allow_geometry_pair'] = association[(frame, instance)]['allow_geometry_pair'] == '1'
            record['human_label'] = labels.get((sequence, frame, feature), {}).get('label', 'UNLABELLED')
            pending.append(record)
    counts = Counter()
    reasons, track_counts = defaultdict(Counter), defaultdict(Counter)
    for r in pending:
        count = Counter(points=1, associated=int(r['associated']), no_association=int(not r['associated']),
            basic_context=int(r['basic_context']), observed_map_context=int(r['observed_map_context']))
        for bound in (.005, .01, .02, .05):
            count[f'map_residual_le_{bound:.3f}m'] = int(r['observed_map_context'] and r['map_residual_m'] <= bound)
        r['map_and_reprojection_subset'] = bool(r['observed_map_context'] and r['map_residual_m'] <= .02 and r['reprojection_px'] <= 2.5)
        count['map_and_reprojection_subset'] = int(r['map_and_reprojection_subset'])
        pair = pairs.get((r['frame_id'], r['feature_index']))
        r['interframe_r3d_m'] = float(pair['raw_r3d_m']) if pair else None
        r['two_frame_context'] = bool(pair and all(pair[k] == '1' for k in
            ['two_pose_reliable', 'two_depth_quality_pass', 'two_nonoutlier', 'two_map_not_bad']))
        count['two_frame_context'] = int(r['two_frame_context'])
        own = by_id.get((r['sequence_epoch'], r['map_id'], r['frame_id'], r['map_point_id']), [])
        previous = by_id.get((r['sequence_epoch'], r['map_id'], r['frame_id']-1, r['map_point_id']), [])
        oldest = by_id.get((r['sequence_epoch'], r['map_id'], r['frame_id']-2, r['map_point_id']), [])
        history = [oldest[0], previous[0], r] if len(own) == len(previous) == len(oldest) == 1 else []
        r['three_frame_context'] = bool(history and all(q['observed_map_context'] and q['region'] == 'INTERIOR'
            and q['track_id'] == r['track_id'] and association.get((q['frame_id'], q['instance_id']), {}).get('allow_geometry_pair') == '1'
            for q in history))
        count['three_frame_context'] = int(r['three_frame_context'])
        previous_pair = pairs.get((previous[0]['frame_id'], previous[0]['feature_index'])) if len(previous) == 1 else None
        r['previous_interframe_r3d_m'] = float(previous_pair['raw_r3d_m']) if previous_pair else None
        r['review_candidate'] = bool(r['map_and_reprojection_subset'] and r['three_frame_context'] and pair and previous_pair
            and float(pair['raw_r3d_m']) <= .018 and float(previous_pair['raw_r3d_m']) <= .018)
        count['review_candidates'] = int(r['review_candidate'])
        count['human_label_'+r['human_label']] = 1
        if r['review_candidate']:count['candidate_human_label_'+r['human_label']] = 1
        counts.update(count)
        reasons[r['P_geometry_reason']].update(count)
        track_counts[(r['sequence_epoch'], r['track_id'])].update(count)
    assert counts['points'] == sum(1 for r in pending)
    assert counts['associated'] == sum(1 for r in pending if r['associated'])
    output.mkdir(parents=True, exist_ok=False)
    write(output/'P_point_evidence.csv', pending)
    candidates = [r for r in pending if r['review_candidate']]
    write(output/'review_candidates.csv', candidates)
    write(output/'by_P_reason.csv', [dict(reason=k, **v) for k, v in sorted(reasons.items())])
    write(output/'by_track.csv', [dict(sequence_epoch=k[0], track_id=k[1], **v) for k, v in sorted(track_counts.items())])
    assert counts['associated'] == sum(int(r['fine_reject_P']) for r in rows(next((source/(name+'_run')).glob('fine_feature_policy_*.csv')))
                                       if r['phase'] == 'pre_pose_optimization')
    result = dict(sequence=sequence, counts=dict(counts),
        candidate_frames=len({r['frame_id'] for r in candidates}), candidate_tracks=len({r['track_id'] for r in candidates}),
        candidate_distinct_map_ids=len({(r['sequence_epoch'], r['map_id'], r['map_point_id']) for r in candidates}),
        confirmed_safe_count=None,
        labelled_static_candidates=sum(r['human_label'] == 'STATIC' for r in candidates),
        labelled_moving_candidates=sum(r['human_label'] == 'MOVING' for r in candidates),
        candidate_frame_counts=[dict(frame_id=f, candidates=n) for f, n in sorted(Counter(r['frame_id'] for r in candidates).items())],
        limitations=['Review candidates are not a calibrated acceptance rule or confirmed-safe points.',
            'Thresholds are fixed descriptions from the predeclared audit plan, not selected on labels.',
            'Small residuals and repeated IDs can share pose/matching bias; stability is not independent truth.',
            'Counts are per-frame feature observations; physical MapPoint IDs and frames are separately reported.',
            'Existing human labels cover only their exact displayed frames and regions.',
            'No policy was relaxed, no map point created, and no new SLAM/ATE experiment run.'])
    (output/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--state-audit', type=Path, required=True)
    parser.add_argument('--labels', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    raw = json.loads(args.labels.read_text())
    labels = {(r['sequence'], r['frame_id'], r['feature_index']): r for r in raw['point_labels']}
    results = {}
    for name in ['full_sitting', 'full_walking']:
        results[name] = analyze(args.source, name, args.state_audit, labels, args.output/name)
        print(name, json.dumps(results[name]), flush=True)
    (args.output/'summary.json').write_text(json.dumps(results, indent=2)+'\n')


if __name__ == '__main__':
    main()
