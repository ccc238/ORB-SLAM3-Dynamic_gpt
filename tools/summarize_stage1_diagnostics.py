#!/usr/bin/env python3
"""Summarize Stage1 sidecars without changing a capture or running SLAM."""
import argparse
import csv
import hashlib
import json
import math
import statistics
from collections import Counter, defaultdict
from pathlib import Path

KEY = ('sequence_id', 'map_id', 'frame_id', 'feature_index', 'instance_id', 'track_id', 'map_point_id')
CLASSES = ('MEASUREMENT_UNRELIABLE', 'GEOMETRY_AMBIGUOUS',
           'RELIABLE_STATIC_WAIT', 'RELIABLE_MOVING_OTHER')


def read(path):
    with path.open(newline='') as f:
        reader = csv.DictReader(f)
        rows = list(reader)
        if any(None in r or None in r.values() for r in rows):
            raise ValueError(f'Malformed CSV: {path}')
        return rows


def write(path, fields, rows):
    with path.open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def identity(row):
    return tuple(row[k] for k in KEY)


def summarize(source, output, label_path=None):
    instances = read(source / 'stage1_instances.csv')
    features = read(source / 'stage1_features.csv')
    frames = read(source / 'stage1_frames.csv')
    for rows, keys in ((instances, ('sequence_id', 'map_id', 'frame_id', 'track_id')),
                       (frames, ('sequence_id', 'map_id', 'frame_id'))):
        identities = [tuple(r[k] for k in keys) for r in rows]
        if len(identities) != len(set(identities)):
            raise ValueError('Duplicate acquisition/instance identity')
    labels = {}
    if label_path:
        for row in read(label_path):
            key = identity(row)
            if key in labels:
                raise ValueError('Duplicate label identity')
            if row['motion_truth'] not in ('STATIC', 'MOVING', 'UNKNOWN') or row['local_motion_label'] not in (
                    'LOCAL_MOVING', 'NO_LOCAL_MOTION', 'UNKNOWN'):
                raise ValueError('Invalid independent label')
            if (row['motion_truth'] != 'UNKNOWN' or row['local_motion_label'] != 'UNKNOWN') and not row['label_source'].strip():
                raise ValueError('A known label requires label_source')
            labels[key] = row
    stages = defaultdict(dict)
    for r in features:
        key = identity(r)
        if key in stages[r['stage']]:
            raise ValueError('Duplicate feature observation within a stage')
        stages[r['stage']][key] = r
    pre, entered, final = (stages[s] for s in ('pre_policy', 'optimizer_input', 'optimizer_result'))
    label_scope=set(pre)
    for stage, observations in stages.items():
        if stage.startswith('coarse_optimizer_') or stage in ('pre_background_retry', 'post_background_retry'):
            label_scope.update(observations)
    if set(labels) - label_scope:
        raise ValueError('Labels do not match this capture/observation identity')
    # Instance counts and point counts intentionally have different coverage.
    summaries = []
    for category in CLASSES:
        obs = [r for r in instances if r['is_lost'] == '0' and r['p_class'] == category]
        pts = [r for r in pre.values() if r['region'] == '1' and r['current_state'] == '1'
               and r['p_class'] == category]
        summaries.append(dict(p_class=category, instance_observations=len(obs),
            unique_frames=len({(r['sequence_id'], r['map_id'], r['frame_id']) for r in obs}),
            unique_tracks=len({(r['sequence_id'], r['track_id']) for r in obs}),
            interior_feature_observations=len(pts),
            associated_observations=sum(bool(r['map_point_id']) for r in pts),
            unique_map_points=len({(r['sequence_id'], r['map_id'], r['map_point_id'])
                                   for r in pts if r['map_point_id']})))
    output.mkdir(parents=True, exist_ok=False)
    write(output / 'p_class_summary.csv', list(summaries[0]), summaries)
    write(output / 'point_labels_template.csv', list(KEY) + ['motion_truth', 'local_motion_label', 'label_source'],
          [dict({k: r[k] for k in KEY}, motion_truth='UNKNOWN', local_motion_label='UNKNOWN', label_source='')
           for r in pre.values() if r['current_state'] == '1' or r['semantic_boundary'] == '1' or r['mask_boundary_band'] == '1'])
    # A feature must still have the same MapPoint identity in all stages.
    # Outliers at input are re-evaluated by the optimizer, so do not remove them
    # from the survival denominator. Lost/missing results stay in denominator.
    eligible = {k for k, r in entered.items() if r['optimizer_eligible'] == '1'}
    survived = {k for k in eligible if k in final and final[k]['outlier'] == '0'
                and final[k]['map_bad'] == '0'}
    added = {k for k in eligible if k in pre and pre[k]['baseline_pose_allowed'] == '0'}
    background = {k for k in eligible if entered[k]['region'] == '0'}
    unpaired_input = eligible - set(pre)
    moving = {k for k in added if labels.get(k, {}).get('motion_truth') == 'MOVING'}
    unknown = {k for k in added if labels.get(k, {}).get('motion_truth', 'UNKNOWN') == 'UNKNOWN'}
    candidates = [r for r in pre.values() if r['shadow_candidate'] == '1']
    background_residuals = []
    for key in background & set(final):
        try:
            before = float(entered[key]['reprojection_px'])
            after = float(final[key]['reprojection_px'])
        except ValueError:
            continue
        if math.isfinite(before) and math.isfinite(after):
            background_residuals.append((before, after))
    def median(values):
        return statistics.median(values) if values else None
    def rate(a, b):
        return a / b if b else None
    modes=sorted({r['experiment_mode'] for r in frames})
    metrics = dict(experiment_mode=modes[0] if len(modes)==1 else 'MIXED_OR_EMPTY',
        shadow_candidate_observations=len(candidates),
        shadow_candidate_unique_map_points=len({(r['sequence_id'], r['map_id'], r['map_point_id']) for r in candidates}),
        candidate_unique_frames=len({(r['sequence_id'], r['map_id'], r['frame_id']) for r in candidates}),
        candidate_unique_tracks=len({(r['sequence_id'], r['track_id']) for r in candidates}),
        unmatched_optimizer_input_observations=len(unpaired_input),
        baseline_input_compatibility='PASS' if not added and not unpaired_input else 'CHECK_INPUT_POLICY',
        actual_added_optimizer_observations=len(added), actual_added_inliers=len(added & survived),
        added_inlier_survival_rate=rate(len(added & survived), len(added)),
        background_optimizer_observations=len(background), background_inliers=len(background & survived),
        background_inlier_retention_rate=rate(len(background & survived), len(background)),
        background_reprojection_pair_count=len(background_residuals),
        background_reprojection_input_median_px=median([a for a, b in background_residuals]),
        background_reprojection_result_median_px=median([b for a, b in background_residuals]),
        background_reprojection_delta_median_px=median([b-a for a, b in background_residuals]),
        added_map_policy_allowed_observations=sum(pre[k]['map_allowed'] == '1' for k in added),
        added_labeled_moving_at_input=len(moving), added_labeled_moving_inliers=len(moving & survived),
        added_motion_unknown=len(unknown), motion_label_coverage=rate(len(added - unknown), len(added)),
        zero_added_moving_status='FAIL' if moving else 'NOT_EVALUATED' if not added or unknown or unpaired_input else 'PASS_ON_FINITE_LABELS',
        tracking_state_transitions=sum(r['tracking_transition'] == '1' for r in frames),
        tracking_transition_rate=rate(sum(r['tracking_transition'] == '1' for r in frames), len(frames)),
        tracking_failure_frames=sum(r['tracking_state'] in ('3', '4') for r in frames),
        fine_failure_frames=sum(r['fine_failed'] == '1' for r in frames),
        keyframe_attempts=sum(r['keyframe_attempted'] == '1' for r in frames),
        keyframes_created=sum(r['keyframe_created'] == '1' for r in frames),
        relocalization_events=sum(r['relocalized'] == '1' for r in frames),
        map_or_sequence_changes=sum((a['sequence_id'], a['map_id']) != (b['sequence_id'], b['map_id'])
                                    for a, b in zip(frames, frames[1:])),
        b4_transitions=sum(r['state_transition'] == '1' for r in instances),
        b4_transition_rate=rate(sum(r['state_transition'] == '1' for r in instances), len(instances)),
        b4_observation_denominator=sum(r['is_lost'] == '0' for r in instances),
        b4_transition_row_denominator=len(instances),
        frame_denominator=len(frames),
        feature_stage_frames={stage: len({(r['sequence_id'], r['map_id'], r['frame_id'])
            for r in rows.values()}) for stage, rows in stages.items()},
        optimizer_frame_denominator=sum(r['optimizer_executed'] == '1' for r in frames),
        scene_instance_observations={k: sum(r[k] == '1' for r in instances if r['is_lost'] == '0')
            for k in ('low_background_support', 'low_depth_support', 'low_coarse_background')},
        scene_unique_frames={k: len({(r['sequence_id'], r['map_id'], r['frame_id'])
            for r in instances if r['is_lost'] == '0' and r[k] == '1'})
            for k in ('low_background_support', 'low_depth_support', 'low_coarse_background')},
        semantic_boundary_feature_observations=sum(r['semantic_boundary'] == '1' for r in pre.values()),
        mask_boundary_feature_observations=sum(r['mask_boundary_band'] == '1' for r in pre.values()),
        mask_membership_observation_denominator=sum(r['raw_mask_inside'] != '' for r in pre.values()),
        independent_local_motion_labels=dict(Counter(r['local_motion_label'] for r in labels.values())),
        ate_status='NOT_EVALUATED', rpe_status='NOT_EVALUATED',
        input_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                      for p in source.glob('stage1_*.csv')})
    if label_path:
        metrics['label_sha256'] = hashlib.sha256(label_path.read_bytes()).hexdigest()
    (output / 'control_metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
    # Exact GT association, alignment and fixed RPE interval must be frozen by
    # the future evaluator. Blank cells are unavailable, never zero error.
    fields = ['run_id', 'baseline_run_id', 'input_config_sha256', 'gt_sha256', 'association_tolerance_s',
              'alignment', 'scale', 'rpe_interval', 'rpe_unit', 'matched_frames', 'total_frames',
              'coverage', 'ate_rmse_m', 'ate_median_m', 'ate_p95_m', 'rpe_translation_rmse_m',
              'rpe_rotation_rmse_rad', 'long_pending_segment', 'latency_ms', 'repeat_run_id', 'status']
    write(output / 'trajectory_evaluation_template.csv', fields,
          [dict.fromkeys(fields, '') | dict(alignment='SE3', scale='1', status='NOT_EVALUATED')])
    return metrics


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--labels', type=Path)
    args = parser.parse_args()
    summarize(args.source, args.output, args.labels)
