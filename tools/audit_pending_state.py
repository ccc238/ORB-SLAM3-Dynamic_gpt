#!/usr/bin/env python3
"""Trace pending-state residence using fixed logs and production B4 replay."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import statistics
import subprocess

import numpy as np


def read(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def csv_write(path, records):
    if not records:
        path.write_text('')
        return
    fields = list(dict.fromkeys(k for r in records for k in r))
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for record in records:
            writer.writerow({k: json.dumps(v, sort_keys=True) if isinstance(v, (dict, list)) else v for k, v in record.items()})


def config(path):
    result = {}
    for line in path.read_text().splitlines():
        match = re.match(r'^([^#\s][^:]*):\s*(.*)', line)
        if match:
            result[match[1]] = match[2].split('#', 1)[0].strip().strip('"')
    return result


def describe(values):
    return dict(n=len(values), minimum=min(values), median=statistics.median(values), maximum=max(values)) if values else dict(n=0)


def row_key(row):
    return int(row['frame_id']), int(row['instance_id'])


def coarse_scalar_reason(row, cfg):
    """Reconstruct the exact published scalar conditions; no new pose estimate."""
    integer = lambda k: int(row[k])
    boolean = lambda k: row[k] == '1'
    real = lambda k: float(row[k])
    minimum = int(cfg['TwoStage.MinCoarseInliers'])
    ratio = float(np.float32(cfg['TwoStage.MinCoarseInlierRatio']))
    matches, inliers = integer('match_count'), integer('inlier_count')
    calculated = float(np.float32(np.float32(inliers)/np.float32(matches))) if matches else 0.
    assert calculated == real('inlier_ratio')
    if boolean('new_map'): return 'NEW_MAP'
    if not boolean('initialized'): return 'NOT_INITIALIZED'
    if boolean('relocalizing'): return 'RELOCALIZATION'
    if boolean('just_recovered'): return 'JUST_RECOVERED'
    if not boolean('initial_success'): return 'COARSE_TRACK_FAILED'
    if integer('background_features') < minimum: return 'INSUFFICIENT_COARSE_FEATURES'
    if inliers < minimum: return 'INSUFFICIENT_COARSE_INLIERS'
    if integer('background_inliers') < minimum: return 'INSUFFICIENT_COARSE_FEATURES'
    if not boolean('finite_pose') or boolean('pure_vo') or inliers > matches or not math.isfinite(calculated) or calculated < ratio:
        return 'POSE_NOT_RELIABLE'
    if cfg.get('B2.Reliability.Enable', '0') == '1':
        if integer('background_pose_invalid') or not all(math.isfinite(real(k)) for k in
                ['background_reprojection_median_px', 'background_grid_coverage', 'background_pose_inlier_ratio']):
            return 'BACKGROUND_NUMERIC_INVALID'
        if integer('background_pose_samples') < int(cfg['B2.Reliability.Coarse.MinBackgroundInliers']):
            return 'INSUFFICIENT_BACKGROUND_POSE_SAMPLES'
        if real('background_pose_inlier_ratio') < float(np.float32(cfg['B2.Reliability.Coarse.MinBackgroundInlierRatio'])):
            return 'LOW_BACKGROUND_INLIER_RATIO'
        if real('background_reprojection_median_px') < 0 or real('background_reprojection_median_px') > float(np.float32(cfg['B2.Reliability.Coarse.MaxMedianReprojectionPixels'])):
            return 'BACKGROUND_REPROJECTION_HIGH'
        if real('background_grid_coverage') < float(np.float32(cfg['B2.Reliability.Coarse.MinGridCoverage'])):
            return 'BACKGROUND_COVERAGE_LOW'
    return 'COARSE_POSE_RELIABLE'


def analyze(run, output, replay):
    output.mkdir(parents=True, exist_ok=False)
    paths = dict(b3=next(run.glob('b3_fusion_summary_*.csv')), b4=next(run.glob('b4_state_summary_*.csv')),
        association=next(run.glob('instance_association_*.csv')), coarse=next(run.glob('coarse_pose_quality_*.csv')),
        coarse_filter=next(run.glob('coarse_feature_filter_*.csv')), b2=next(run.glob('b2_evidence_*/b2_instance_evidence.csv')),
        timing=run/'frame_timing.csv', config=run/'effective_config.yaml')
    data = {k: read(v) for k, v in paths.items() if k != 'config'}
    cfg = config(paths['config'])
    assert cfg.get('Semantic.MultiClass.Enable', '0') == '0', 'Replay currently requires captured person-only mode'
    b3 = {row_key(r): r for r in data['b3']}
    original = {row_key(r): r for r in data['b4'] if int(r['instance_id']) >= 0}
    b2 = {row_key(r): r for r in data['b2']}
    associations = {row_key(r): r for r in data['association'] if r['row_type'] == 'INSTANCE'}
    assert len(b3) == len(data['b3']) and set(b3) == set(original) == set(b2) == set(associations)
    for key, row in b3.items():
        assert row['track_id'] == original[key]['track_id'] == b2[key]['track_id'] == associations[key]['track_id']
        assert row['timestamp'] == original[key]['timestamp'] == b2[key]['timestamp'] == associations[key]['timestamp']
    frames, assoc_frames = defaultdict(list), defaultdict(list)
    for row in data['b3']: frames[int(row['frame_id'])].append(row)
    for row in data['association']:
        if int(row['frame_id']) >= 0: assoc_frames[int(row['frame_id'])].append(row)
    categories = {'FUSION_NOT_EVALUATED': 0, 'FUSION_UNRELIABLE': 1, 'SEM_DYNAMIC_GEOM_MOVING': 2,
                  'SEM_DYNAMIC_GEOM_STATIC': 3, 'SEM_STATIC_GEOM_MOVING': 4, 'SEM_STATIC_GEOM_STATIC': 5}
    protocol = [' '.join(cfg.get(k, default) for k, default in [
        ('B4.StaticEnterCount', '6'), ('B4.DynamicEnterCount', '3'), ('B4.DynamicRecoveryCount', '10'),
        ('B4.TrackTTL', '15'), ('B4.EvidenceExpiry.Enable', '1'), ('B4.EvidenceExpiry.MaxGapSeconds', '.2'),
        ('B4.EvidenceExpiry.MaxStaticAgeSeconds', '.3'), ('B4.RevokeStaticOnAmbiguous', '0')])]
    epoch = 0
    for timing in data['timing']:
        frame = int(timing['frame'])
        events = assoc_frames[frame]
        epochs = {int(r['sequence_id']) for r in events}
        assert len(epochs) <= 1
        if epochs: epoch = next(iter(epochs))
        removed = sorted({int(r['track_id']) for r in events if r['row_type'] == 'EVENT' and r['association_status'] == 'TERMINATED'})
        reset = sorted({int(r['track_id']) for r in events if r['row_type'] == 'INSTANCE' and r['state_reset_reason'] not in ('', 'NONE')})
        instances = frames[frame]
        protocol.append(f'{frame} {timing["timestamp"]} {epoch} {len(removed)} {len(reset)} {len(instances)}')
        protocol.extend(str(v) for v in removed+reset)
        for row in instances:
            identity = associations[row_key(row)]
            protocol.append(' '.join(str(v) for v in [row['instance_id'], row['track_id'], row['geometry_state'],
                categories[row['fusion_category']], row['fusion_reliable'], row['semantic_dynamic_prior'], row['class_id'],
                identity['allow_state_inheritance'], identity['allow_geometry_pair']]))
    protocol = '\n'.join(protocol)+'\n'
    (output/'evidence_protocol.txt').write_text(protocol)
    scenarios = {}
    for scenario in ['baseline', 'static_enter_1', 'static_enter_3', 'expiry_off']:
        process = subprocess.run([str(replay.resolve()), scenario], input=protocol, text=True, capture_output=True)
        (output/(scenario+'_stderr.txt')).write_text(process.stderr)
        assert process.returncode == 0, process.stderr
        (output/(scenario+'.csv')).write_text(process.stdout)
        scenarios[scenario] = {row_key(r): r for r in csv.DictReader(io.StringIO(process.stdout))}
        assert set(scenarios[scenario]) == set(original)
    mismatches = []
    fields = ['current_state', 'previous_state', 'static_count', 'dynamic_count', 'recovery_count', 'transition_reason',
              'counter_expired', 'counters_reset', 'static_state_expired', 'expiry_reason']
    for key, row in original.items():
        for field in fields:
            if row[field] != scenarios['baseline'][key][field]:
                mismatches.append(dict(frame_id=key[0], instance_id=key[1], field=field, original=row[field], replay=scenarios['baseline'][key][field]))
    csv_write(output/'baseline_mismatches.csv', mismatches)
    assert not mismatches, f'Baseline production replay differs: {mismatches[:5]}'
    coarse = {int(r['frame_id']): r for r in data['coarse']}
    coarse_filters = {int(r['frame_id']): r for r in data['coarse_filter']}
    quality_audit = []
    for frame, row in coarse.items():
        scalar = coarse_scalar_reason(row, cfg)
        forced = coarse_filters.get(frame, {}).get('coarse_fallback') == '1'
        expected = coarse_filters[frame]['coarse_fallback_reason'] if forced else scalar
        logged = row['fallback_reason'] or 'COARSE_POSE_RELIABLE'
        assert expected == logged, (frame, scalar, expected, logged)
        assert (logged == 'COARSE_POSE_RELIABLE') == (row['reliable'] == '1')
        quality_audit.append(dict(frame_id=frame, timestamp=row['timestamp'], scalar_quality_reason=scalar,
            forced_coarse_fallback=int(forced), final_reason=logged, background_pose_samples=row['background_pose_samples'],
            restored_inliers=coarse_filters.get(frame, {}).get('restored_inliers', ''),
            background_reprojection_px=row['background_reprojection_median_px']))
    csv_write(output/'coarse_quality_audit.csv', quality_audit)
    joined = []
    pair_weak = Counter()
    for key, temporal in original.items():
        geometry, instance, identity = b2[key], b3[key], associations[key]
        frame = key[0]
        current, previous = coarse.get(frame), coarse.get(frame-1)
        expected_pair = bool(current and previous and current['reliable'] == previous['reliable'] == '1')
        assert expected_pair == (geometry['pose_valid'] == '1'), (frame, geometry['pose_valid'])
        is_pending = temporal['current_state'] == 'P'
        if is_pending and instance['geometry_reason'] == 'POSE_WEAK':
            reason = 'NO_PREVIOUS_FRAME' if previous is None else (
                'BOTH_CURRENT_AND_PREVIOUS_WEAK' if current['reliable'] == previous['reliable'] == '0' else
                'CURRENT_ONLY_WEAK' if current['reliable'] == '0' else 'PREVIOUS_ONLY_WEAK')
            pair_weak[reason] += 1
        joined.append(dict(frame_id=frame, timestamp=instance['timestamp'], sequence_id=identity['sequence_id'],
            instance_id=key[1], track_id=int(instance['track_id']), state=temporal['current_state'],
            reason=temporal['transition_reason'], geometry_reason=instance['geometry_reason'],
            association_status=identity['association_status'], association_reason=identity['reason'],
            allow_inheritance=identity['allow_state_inheritance'], allow_geometry=identity['allow_geometry_pair'],
            state_reset_reason=identity['state_reset_reason'], Ns=int(temporal['static_count']), Nd=int(temporal['dynamic_count']),
            has_reliable_history=int(temporal['has_reliable_history']), counter_expired=int(temporal['counter_expired']),
            counters_reset=int(temporal['counters_reset']), static_expired=int(temporal['static_state_expired']),
            candidate_count=int(geometry['candidate_count']), matched_count=int(geometry['matched_count']),
            valid_count=int(geometry['valid_count']), background_count=int(geometry['background_sample_count']),
            current_pose_reliable=current['reliable'] if current else '', previous_pose_reliable=previous['reliable'] if previous else '',
            current_pose_reason=(current['fallback_reason'] or 'COARSE_POSE_RELIABLE') if current else '',
            previous_pose_reason=(previous['fallback_reason'] or 'COARSE_POSE_RELIABLE') if previous else 'NO_PREVIOUS_FRAME'))
    csv_write(output/'instance_timeline.csv', joined)
    tracks = defaultdict(list)
    for row in joined: tracks[(row['sequence_id'], row['track_id'])].append(row)
    track_summary, episodes = [], []
    for (epoch, track), values in tracks.items():
        values.sort(key=lambda r: r['frame_id'])
        counts = Counter(r['state'] for r in values)
        track_summary.append(dict(sequence_id=epoch, track_id=track, first_frame=values[0]['frame_id'], last_frame=values[-1]['frame_id'],
            detected_outputs=len(values), pending=counts['P'], static=counts['S'], dynamic=counts['D'],
            reliable_static=sum(r['geometry_reason'] == 'GEOMETRY_STATIC_EVIDENCE' for r in values),
            reliable_moving=sum(r['geometry_reason'] == 'GEOMETRY_MOVING_EVIDENCE' for r in values),
            max_static_count=max(r['Ns'] for r in values), no_reliable_history_pending=sum(r['state'] == 'P' and not r['has_reliable_history'] for r in values),
            reacquired=sum(r['association_status'] == 'REACQUIRED' for r in values),
            geometry_reasons=dict(Counter(r['geometry_reason'] for r in values if r['state'] == 'P'))))
        active = []
        def finish():
            if active:
                episodes.append(dict(sequence_id=epoch, track_id=track, first_frame=active[0]['frame_id'], last_frame=active[-1]['frame_id'],
                    first_timestamp=active[0]['timestamp'], last_timestamp=active[-1]['timestamp'], detected_P_outputs=len(active),
                    duration_seconds=float(active[-1]['timestamp'])-float(active[0]['timestamp']),
                    reliable_static=sum(r['geometry_reason'] == 'GEOMETRY_STATIC_EVIDENCE' for r in active),
                    reliable_moving=sum(r['geometry_reason'] == 'GEOMETRY_MOVING_EVIDENCE' for r in active),
                    max_static_count=max(r['Ns'] for r in active), counters_reset=sum(r['counters_reset'] for r in active),
                    no_reliable_history=sum(not r['has_reliable_history'] for r in active),
                    geometry_reasons=dict(Counter(r['geometry_reason'] for r in active))))
        for row in values:
            if row['state'] != 'P' or (active and row['frame_id'] != active[-1]['frame_id']+1):
                finish();active = []
            if row['state'] == 'P': active.append(row)
        finish()
    track_summary.sort(key=lambda r: -r['pending'])
    episodes.sort(key=lambda r: (-r['duration_seconds'], r['first_frame']))
    csv_write(output/'track_summary.csv', track_summary)
    csv_write(output/'detected_P_episodes.csv', episodes)
    pending = [r for r in joined if r['state'] == 'P']
    scenario_summary = {}
    for scenario, values in scenarios.items():
        changed = [k for k in original if values[k]['current_state'] != original[k]['current_state']]
        scenario_summary[scenario] = dict(states=dict(Counter(r['current_state'] for r in values.values())), changed_outputs=len(changed),
            baseline_P_to_S=sum(original[k]['current_state'] == 'P' and values[k]['current_state'] == 'S' for k in original),
            baseline_P_to_D=sum(original[k]['current_state'] == 'P' and values[k]['current_state'] == 'D' for k in original))
    uncertain_gates = defaultdict(Counter)
    for row in data['b2']:
        if row['moving_gates_evaluated'] != '1': continue
        raw, norm, high = [float(row[k]) for k in ['median_r3d', 'median_normalized_r3d', 'high_residual_ratio']]
        passes = [raw >= float(np.float32(cfg['B2.Geometry.RawMovingThreshold'])),
                  norm >= float(np.float32(cfg['B2.Geometry.NormMovingThreshold'])),
                  high >= float(np.float32(cfg['B2.Geometry.HighRatioMovingThreshold']))]
        assert passes == [row[k] == '1' for k in ['moving_raw_gate_pass', 'moving_norm_gate_pass', 'moving_high_ratio_gate_pass']]
        if original[row_key(row)]['current_state'] != 'P' or row['decision_reason'] != 'AMBIGUOUS_GEOMETRIC_EVIDENCE': continue
        count = uncertain_gates['P_ambiguous']
        count['instances'] += 1
        for name, passed in zip(['raw', 'normalized', 'high_ratio'], passes):count['moving_fail_'+name] += not passed
        for name, value, threshold in [('raw', raw, 'RawStaticThreshold'), ('normalized', norm, 'NormStaticThreshold'), ('high_ratio', high, 'HighRatioStaticThreshold')]:
            count['static_fail_'+name] += value > float(np.float32(cfg['B2.Geometry.'+threshold]))
    background = [r['background_count'] for r in pending if r['geometry_reason'] == 'INSUFFICIENT_BACKGROUND_REFERENCE']
    summary = dict(detected_instance_outputs=len(joined), input_frames=len(data['timing']),
        states=dict(Counter(r['state'] for r in joined)), pending_fraction=len(pending)/len(joined),
        pending_geometry_reasons=dict(Counter(r['geometry_reason'] for r in pending)),
        pending_transition_reasons=dict(Counter(r['reason'] for r in pending)),
        P_without_reliable_history=sum(not r['has_reliable_history'] for r in pending),
        tracks=len(tracks), tracks_never_S=sum(not r['static'] for r in track_summary),
        never_S_tracks_with_zero_static_evidence=sum(not r['static'] and not r['reliable_static'] for r in track_summary),
        P_outputs_in_never_S_zero_static_evidence_tracks=sum(r['pending'] for r in track_summary if not r['static'] and not r['reliable_static']),
        detected_P_episode_count=len(episodes), longest_detected_P_episodes=episodes[:8],
        P_static_accumulation_counts=dict(Counter(r['Ns'] for r in pending if r['geometry_reason'] == 'GEOMETRY_STATIC_EVIDENCE')),
        expiry=dict(all_history_rows_counters_reset=sum(r['counters_reset'] == '1' for r in data['b4']),
                    current_detected_P_counters_reset=sum(r['counters_reset'] for r in pending),
                    current_detected_static_state_expired=sum(r['static_expired'] for r in joined)),
        pose=dict(current_frame_reasons=dict(Counter(r['fallback_reason'] or 'COARSE_POSE_RELIABLE' for r in data['coarse'])),
            P_pose_weak_pair_conditions=dict(pair_weak), scalar_gate_audited_frames=len(quality_audit),
            forced_fallback_frames=sum(r['forced_coarse_fallback'] for r in quality_audit),
            forced_fallback_with_other_recorded_quality_conditions_passing=sum(r['forced_coarse_fallback'] and r['scalar_quality_reason'] == 'COARSE_POSE_RELIABLE' for r in quality_audit)),
        P_background_reference_counts=describe(background),
        P_background_reference_bins=dict(Counter('0' if n == 0 else '1-29' if n < 30 else '30-49' if n < 50 else '50+' for n in background)),
        P_ambiguous_gate_failures={k: dict(v) for k, v in uncertain_gates.items()},
        baseline_production_replay_exact=True, compared_baseline_fields=len(fields)*len(original),
        fixed_evidence_scenarios=scenario_summary,
        limitations=['Primary exit reasons are control-flow categories, not independent causal contributions.',
            'Track IDs may fragment the same physical person; never count these as independent people.',
            'P episodes count consecutive detected frames only; missing detections are not counted as current P.',
            'Replay changes B4 on fixed B3/identity evidence only; no SLAM/pose feedback or accuracy validation.',
            'Original thresholds and safety gates were not changed in the running system.'])
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    (output/'input_sha256.json').write_text(json.dumps({str(v.resolve()): hashlib.sha256(v.read_bytes()).hexdigest() for v in paths.values()}, indent=2))
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--replay', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    summary = {}
    for name in ['full_sitting', 'full_walking']:
        summary[name] = analyze(args.source/(name+'_run'), args.output/name, args.replay)
        print(name, json.dumps({k: summary[name][k] for k in ['states', 'tracks', 'tracks_never_S', 'fixed_evidence_scenarios']}), flush=True)
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')


if __name__ == '__main__':
    main()
