#!/usr/bin/env python3
"""Stage2 support/weak-pair audit; reuse Stage1 labels and control metrics."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from summarize_stage1_diagnostics import read, summarize, identity, write, KEY


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def audit(source, output, labels=None, control=None, config=None):
    result = summarize(source, output, labels)
    rows = read(source / 'stage2_frames.csv')
    pairs = read(source / 'stage2_background_pairs.csv')
    frames = read(source / 'stage1_frames.csv')
    features = read(source / 'stage1_features.csv')
    frame_key = lambda r: tuple(r[k] for k in ('sequence_id', 'map_id', 'frame_id'))
    if len({frame_key(r) for r in rows}) != len(rows):
        raise ValueError('Duplicate Stage2 acquisition identity')
    pair_ids = [(frame_key(r), r['map_point_id']) for r in pairs]
    if len(set(pair_ids)) != len(pair_ids):
        raise ValueError('Duplicate recorded reference identity')
    def number(row, key):
        return float(row[key])
    def rate(a, b):
        return a / b if b else None
    stages = {}
    for row in features:
        stages.setdefault(row['stage'], {})[identity(row)] = row
    pre = stages.get('pre_background_retry', {})
    post = stages.get('post_background_retry', {})
    # An addition has a previously unassociated feature slot, same acquisition,
    # feature and semantic owner; changing an existing association is not a retry.
    slot = lambda r: tuple(r[k] for k in ('sequence_id', 'map_id', 'frame_id', 'feature_index', 'instance_id', 'track_id'))
    original = {slot(r): r for r in pre.values()}
    added = {identity(r) for r in post.values() if r['map_point_id'] and slot(r) in original
             and not original[slot(r)]['map_point_id']}
    entered = {k for k, r in stages.get('optimizer_input', {}).items() if r['optimizer_eligible'] == '1'}
    alive = {k for k, r in stages.get('optimizer_result', {}).items() if r['map_point_id']
             and r['outlier'] == '0' and r['map_bad'] == '0'}
    sums = {key: sum(number(r, key) for r in rows) for key in (
        'retry_seeds', 'retry_projected', 'retry_comparisons', 'retry_added', 'retry_ms',
        'sensor_samples', 'map_only_samples', 'depth_attempted', 'depth_recovered',
        'depth_missing', 'depth_sparse', 'depth_edge', 'depth_mask', 'depth_inconsistent')}
    # Fixed 5 cm is the report's case-search label, not the configured guard.
    contexts = []
    for r in rows:
        item = {k: r[k] for k in ('sequence_id', 'map_id', 'frame_id', 'timestamp', 'previous_frame',
                'previous_timestamp', 'dt', 'pair_reason', 'reference_count', 'reference_median',
                'reference_sigma', 'reference_p95', 'reference_coverage', 'reference_reason')}
        item['reference_30_49'] = int(30 <= int(r['reference_count']) <= 49)
        item['report_high_residual'] = int(float(r['reference_median']) > .05 or float(r['reference_sigma']) > .05)
        contexts.append(item)
    fields = list(contexts[0]) if contexts else ['frame_id', 'reference_30_49', 'report_high_residual']
    write(output / 'stage2_pair_context.csv', fields, contexts)
    sequences = []
    current = []
    coarse = {frame_key(r): r for r in rows}
    missing_coarse = 0
    for r in frames:
        measurement=coarse.get(frame_key(r))
        if measurement is None or measurement['pair_available'] != '1':
            missing_coarse += 1
            if current:
                sequences.append(current); current=[]
            continue
        weak = measurement['current_reliable'] != '1'
        if current and (r['sequence_id'] != current[-1]['sequence_id'] or r['map_id'] != current[-1]['map_id'] or
                        int(r['frame_id']) != int(current[-1]['frame_id']) + 1):
            sequences.append(current); current = []
        if weak:
            current.append(r)
        elif current:
            sequences.append(current); current = []
    if current:
        sequences.append(current)
    segments = [dict(sequence_id=s[0]['sequence_id'], first_frame=s[0]['frame_id'], last_frame=s[-1]['frame_id'],
                     frames=len(s), duration_s=float(s[-1]['timestamp'])-float(s[0]['timestamp'])) for s in sequences]
    write(output / 'stage2_weak_segments.csv', ['sequence_id', 'first_frame', 'last_frame', 'frames', 'duration_s'], segments)
    coarse_entered=set()
    coarse_alive=set()
    coarse_attempt_inputs=0
    for stage, observations in stages.items():
        if not stage.startswith('coarse_optimizer_input_'):
            continue
        selected={k for k,r in observations.items() if r['optimizer_eligible']=='1'} & added
        coarse_attempt_inputs+=len(selected)
        coarse_entered.update(selected)
        end=stages.get(stage.replace('input_', 'result_'), {})
        coarse_alive.update(k for k in selected if k in end and end[k]['outlier']=='0' and end[k]['map_bad']=='0')
    input_labels = {identity(r): r for r in read(labels)} if labels else {}
    actual=(added & entered) | coarse_entered
    moving={k for k in actual if input_labels.get(k, {}).get('motion_truth') == 'MOVING'}
    unknown={k for k in actual if input_labels.get(k, {}).get('motion_truth', 'UNKNOWN') == 'UNKNOWN'}
    templates={identity(r):r for r in read(output / 'point_labels_template.csv')}
    for k in added:
        templates[k]=dict(zip(KEY,k),motion_truth='UNKNOWN',local_motion_label='UNKNOWN',label_source='')
    write(output / 'stage2_labels_template.csv', list(KEY)+['motion_truth','local_motion_label','label_source'], templates.values())
    metrics = dict(frame_observations=len(rows), coarse_measurement_missing_frames=missing_coarse, reference_point_observations=len(pairs), support_sums=sums,
        pair_reason_frames=dict(Counter(r['pair_reason'] for r in rows)),
        reference_reason_frames=dict(Counter(r['reference_reason'] for r in rows)),
        reference_30_49_frames=sum(x['reference_30_49'] for x in contexts),
        high_residual_30_49_frames=sum(x['reference_30_49'] and x['report_high_residual'] for x in contexts),
        retry_association_observations=len(added), retry_optimizer_inputs=len(added & entered),
        retry_final_inliers=len(added & entered & alive),
        retry_inlier_survival_rate=rate(len(added & entered & alive), len(added & entered)),
        coarse_retry_unique_inputs=len(coarse_entered),coarse_retry_attempt_inputs=coarse_attempt_inputs,
        coarse_retry_unique_inliers=len(coarse_alive),
        coarse_retry_labeled_moving_inliers=len(moving & coarse_alive),
        retry_labeled_moving_inputs=len(moving),retry_labeled_moving_inliers=len(moving & alive),
        retry_unknown_inputs=len(unknown),retry_motion_label_coverage=rate(len(actual-unknown),len(actual)),
        retry_zero_new_moving_status='FAIL' if moving else 'NOT_EVALUATED' if not actual or unknown else 'PASS_ON_FINITE_LABELS',
        weak_segments=len(segments), longest_weak_frames=max((len(s) for s in sequences), default=0),
        stage1_control_metrics=result,
        input_sha256={p.name: sha(p) for p in source.glob('stage2_*.csv')})
    if config:
        metrics['run_config_sha256'] = sha(config)
    if control:
        other = read(control / 'stage1_frames.csv')
        def timestamps(items):
            mapped = {r['timestamp']: r for r in items}
            if len(mapped) != len(items):
                raise ValueError('Repeated timestamps: compare one dataset run at a time')
            return mapped
        before, after = timestamps(other), timestamps(frames)
        shared = sorted(set(before) & set(after), key=float)
        metrics['control_comparison'] = dict(shared_timestamp_frames=len(shared),
            baseline_frames=len(before), treatment_frames=len(after),
            baseline_tracking_failure_frames=sum(before[t]['tracking_state'] in ('3', '4') for t in shared),
            treatment_tracking_failure_frames=sum(after[t]['tracking_state'] in ('3', '4') for t in shared),
            baseline_fine_failure_frames=sum(before[t]['fine_failed'] == '1' for t in shared),
            treatment_fine_failure_frames=sum(after[t]['fine_failed'] == '1' for t in shared),
            baseline_keyframes_created=sum(before[t]['keyframe_created'] == '1' for t in shared),
            treatment_keyframes_created=sum(after[t]['keyframe_created'] == '1' for t in shared),
            baseline_frame_sha256=sha(control / 'stage1_frames.csv'), accuracy_status='NOT_EVALUATED')
    (output / 'stage2_control_metrics.json').write_text(json.dumps(metrics, indent=2)+'\n')
    return metrics


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--labels', type=Path)
    parser.add_argument('--control', type=Path)
    parser.add_argument('--config', type=Path)
    args = parser.parse_args()
    audit(args.source, args.output, args.labels, args.control, args.config)
