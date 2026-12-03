#!/usr/bin/env python3
"""Audit recorded B2 continuity and B4 confirmation without changing decisions."""
import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path


def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def only(folder, pattern):
    paths = list(folder.glob(pattern))
    assert len(paths) == 1, (folder, pattern, paths)
    return paths[0]


def key(row):
    return int(row['frame_id']), int(row['instance_id'])


def indexed(rows):
    result = {key(row): row for row in rows}
    assert len(result) == len(rows), 'Duplicate frame/instance keys'
    return result


def kind(row):
    return {'2': 'S', '3': 'M', '4': 'A', '1': 'U'}[row['geometry_state']]


def write_csv(path, rows):
    if rows:
        with path.open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def setting(text, name):
    values = [line.split(':', 1)[1].split('#')[0].strip()
              for line in text.splitlines() if line.startswith(name + ':')]
    assert len(values) == 1, (name, values)
    return float(values[0])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=Path, required=True)
    parser.add_argument('--references', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    references = read(args.references)
    provenance = {str(args.references): hashlib.sha256(args.references.read_bytes()).hexdigest()}
    sequences, tracks, runs, confirmations, resets, samples = [], [], [], [], [], []
    for sequence in ('sitting_static', 'sitting_xyz', 'walking_static', 'walking_xyz'):
        folder = args.runs / (sequence + '_run')
        paths = {name: only(folder, pattern) for name, pattern in {
            'b2': 'b2*/b2_instance_evidence.csv', 'b3': 'b3_fusion_summary*.csv',
            'b4': 'b4_state_summary*.csv', 'association': 'instance_association*.csv',
            'config': 'effective_config.yaml'}.items()}
        for path in paths.values():
            provenance[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
        b2, b3, b4 = (read(paths[name]) for name in ('b2', 'b3', 'b4'))
        assoc = indexed([row for row in read(paths['association']) if row['row_type'] == 'INSTANCE'])
        b2_index, b3_index = indexed(b2), indexed(b3)
        detected = [row for row in b4 if int(row['instance_id']) >= 0]
        b4_index = indexed(detected)
        assert b2_index.keys() == b3_index.keys() == b4_index.keys() == assoc.keys()
        config = paths['config'].read_text()
        thresholds = {name: setting(config, name) for name in (
            'B4.DynamicEnterCount', 'B4.EvidenceExpiry.MaxGapSeconds',
            'B4.EvidenceExpiry.MaxStaticAgeSeconds', 'B2.Geometry.UseHighRatioMovingGate',
            'B2.Geometry.RawMovingThreshold', 'B2.Geometry.NormMovingThreshold')}
        assert thresholds['B2.Geometry.UseHighRatioMovingGate'] == 0
        for row in b3:
            index = key(row)
            raw = b2_index[index]
            assert row['track_id'] == raw['track_id'] == b4_index[index]['track_id'] == assoc[index]['track_id']
            assert abs(float(row['timestamp']) - float(raw['timestamp'])) < 1e-6
            assert raw['geometry_state'] == {
                'M': 'GEOM_MOVING_CANDIDATE', 'S': 'GEOM_STATIC_CANDIDATE',
                'A': 'GEOM_UNCERTAIN', 'U': 'GEOM_UNRELIABLE'}[kind(row)]
            if kind(row) == 'M':
                assert raw['geometry_state'] == 'GEOM_MOVING_CANDIDATE'
                assert raw['geometry_reliable'] == row['geometry_reliable'] == '1'
                assert raw['pose_valid'] == '1' and raw['evidence_update_blocked'] == '0'
                assert raw['moving_raw_gate_pass'] == raw['moving_norm_gate_pass'] == '1'
                assert raw['moving_high_ratio_gate_enabled'] == '0'
                assert assoc[index]['allow_geometry_pair'] == '1'
                assert row['fusion_reliable'] == '1' and row['fusion_category'] == 'SEM_DYNAMIC_GEOM_MOVING'
        counts = collections.Counter(kind(row) for row in b3)
        sequences.append(dict(sequence=sequence, detected_rows=len(b3), evidence=dict(counts),
            unreliable_reasons=dict(collections.Counter(row['geometry_reason'] for row in b3 if kind(row) == 'U')),
            detected_b4_states=dict(collections.Counter(row['current_state'] for row in detected)),
            thresholds=thresholds))
        for track_id in sorted({row['track_id'] for row in b3}, key=int):
            track_rows = sorted([r for r in b3 if r['track_id'] == track_id], key=lambda r: int(r['frame_id']))
            moving = [r for r in track_rows if kind(r) == 'M']
            groups = []
            for row in moving:
                if not groups or int(row['frame_id']) != int(groups[-1][-1]['frame_id']) + 1:
                    groups.append([])
                groups[-1].append(row)
            for group in groups:
                end = group[-1]
                next_row = next((r for r in track_rows if int(r['frame_id']) > int(end['frame_id'])), None)
                runs.append(dict(sequence=sequence, track_id=track_id,
                    start_frame=group[0]['frame_id'], end_frame=end['frame_id'], count=len(group),
                    elapsed_seconds=float(end['timestamp']) - float(group[0]['timestamp']),
                    next_frame=next_row['frame_id'] if next_row else '',
                    next_evidence=kind(next_row) if next_row else 'END',
                    next_reason=next_row['geometry_reason'] if next_row else 'END'))
            track_b4 = sorted([r for r in b4 if r['track_id'] == track_id], key=lambda r: int(r['frame_id']))
            support, previous = [], None
            for row in track_b4:
                index = key(row)
                current_kind = kind(b3_index[index]) if index in b3_index else 'MISSING'
                identity_reset = index in assoc and assoc[index]['allow_state_inheritance'] != '1'
                expired = row['counter_expired'] == '1'
                static = current_kind == 'S'
                if previous and int(previous['dynamic_count']) > 0 and previous['current_state'] != 'D':
                    cause = ('IDENTITY_RESET' if identity_reset else 'EVIDENCE_GAP_EXPIRED' if expired
                             else 'RELIABLE_STATIC' if static else '')
                    if cause:
                        resets.append(dict(sequence=sequence, track_id=track_id, frame=row['frame_id'],
                            cause=cause, previous_dynamic_count=previous['dynamic_count'],
                            evidence_age_seconds=row['evidence_age_seconds'], reason=row['current_update_reason']))
                if identity_reset or expired or static:
                    support = []
                if current_kind == 'M' and row['current_update_reason'] != 'D_STAY':
                    support.append(row)
                if row['current_update_reason'] == 'P_TO_D':
                    assert len(support) == int(thresholds['B4.DynamicEnterCount']), support
                    confirmations.append(dict(sequence=sequence, track_id=track_id,
                        frame=row['frame_id'], support_frames=' '.join(r['frame_id'] for r in support),
                        elapsed_seconds=float(row['timestamp'])-float(support[0]['timestamp'])))
                    support = []
                previous = row
            tracks.append(dict(sequence=sequence, track_id=track_id, detected_rows=len(track_rows),
                moving_rows=len(moving), consecutive_runs=len(groups),
                max_consecutive_moving=max((len(g) for g in groups), default=0),
                max_run_elapsed_seconds=max((float(g[-1]['timestamp'])-float(g[0]['timestamp']) for g in groups), default=0),
                moving_frames=' '.join(r['frame_id'] for r in moving)))
        for ref in references:
            if ref['sequence'] != sequence:
                continue
            index = int(ref['frame']), int(ref['instance'])
            row = b3_index[index]
            assert row['track_id'] == ref['track_id']
            assert all(row[name] == ref[name] for name in ('bbox_x', 'bbox_y', 'bbox_width', 'bbox_height'))
            assert abs(float(row['timestamp'])-float(ref['timestamp'])) < 1e-6
            end = float(row['timestamp'])
            window = [r for r in b3 if r['track_id'] == row['track_id'] and end-.5 <= float(r['timestamp']) <= end]
            counts = collections.Counter(kind(r) for r in window)
            raw = b2_index[index]
            samples.append(dict(sequence=sequence, frame=ref['frame'], instance=ref['instance'],
                track_id=row['track_id'], reference=ref['reference'], b2_evidence=kind(row),
                b4_state=b4_index[index]['current_state'], dynamic_count=b4_index[index]['dynamic_count'],
                reason=row['geometry_reason'], raw_median=row['raw_r3d_median'], norm_median=row['norm_r3d_median'],
                moving_gates_evaluated=raw['moving_gates_evaluated'],
                raw_gate_pass=raw['moving_raw_gate_pass'], norm_gate_pass=raw['moving_norm_gate_pass'],
                window_detected_rows=len(window), window_moving=counts['M'], window_static=counts['S'],
                window_ambiguous=counts['A'], window_unreliable=counts['U']))
    reviewed = [r for r in samples if r['reference'] == 'D']
    missed = [r for r in reviewed if r['b4_state'] != 'D']
    summary = dict(scope='Existing four sequences, first 180 frames each; no rerun or threshold changes. '
        'M=motion passing current reliability gates, not independently verified motion truth. '
        'References are prior assistant-reviewed snapshots, not continuous interval labels. '
        '0.5-second histories are descriptive context including the sampled frame.',
        sequences=sequences,
        moving_rows=sum(t['moving_rows'] for t in tracks),
        consecutive_run_length_histogram=dict(collections.Counter(r['count'] for r in runs)),
        moving_support_resets=dict(collections.Counter(r['cause'] for r in resets)),
        confirmations=confirmations, identity_checked_references=len(samples),
        reviewed_motion=dict(count=len(reviewed), b2=dict(collections.Counter(r['b2_evidence'] for r in reviewed)),
            b4=dict(collections.Counter(r['b4_state'] for r in reviewed))),
        missed_reviewed_motion=dict(count=len(missed), b2=dict(collections.Counter(r['b2_evidence'] for r in missed)),
            reasons=dict(collections.Counter(r['reason'] for r in missed)),
            ambiguous_gate_failures=dict(collections.Counter(
                'RAW_AND_NORMALIZED' if r['raw_gate_pass'] == '0' else 'NORMALIZED_ONLY'
                for r in missed if r['b2_evidence'] == 'A')),
            no_moving_in_previous_half_second=sum(r['window_moving'] == 0 for r in missed)))
    summary['all_evidence'] = dict(sum((collections.Counter(s['evidence']) for s in sequences), collections.Counter()))
    for name, rows in [('tracks', tracks), ('moving_runs', runs), ('confirmations', confirmations),
                       ('moving_support_resets', resets), ('reviewed_samples', samples)]:
        write_csv(args.output / (name+'.csv'), rows)
    (args.output/'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
    (args.output/'input_sha256.json').write_text(json.dumps(provenance, indent=2)+'\n')
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
