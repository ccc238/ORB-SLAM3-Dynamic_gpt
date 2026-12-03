#!/usr/bin/env python3
"""Explain recorded B2 decisions with fixed, offline normalization diagnostics."""
import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def only(folder, pattern):
    paths = list(folder.glob(pattern))
    assert len(paths) == 1, (folder, pattern)
    return paths[0]


def key(row):
    return row['frame_id'], row['instance_id']


def save(path, records):
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)


def setting(text, name):
    values = [line.split(':', 1)[1].split('#')[0].strip() for line in text.splitlines()
              if line.startswith(name + ':')]
    assert len(values) == 1, name
    return float(values[0])


def decide(raw, normalized, high, config):
    if raw >= config['RawMovingThreshold'] and normalized >= config['NormMovingThreshold']:
        return 'M'
    if (raw <= config['RawStaticThreshold'] and normalized <= config['NormStaticThreshold']
            and high <= config['HighRatioStaticThreshold']):
        return 'S'
    return 'A'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=Path, required=True)
    parser.add_argument('--references', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    references = read(args.references)
    records, point_records, hashes = [], [], {}
    hash_paths = [args.references, Path(__file__), Path('src/B2MotionEvidence.cc'),
                  Path('src/Tracking.cc'), Path('src/Frame.cc'), Path('include/DepthNeighborhood.h')]
    for sequence in ('sitting_static', 'sitting_xyz', 'walking_static', 'walking_xyz'):
        folder = args.runs / (sequence + '_run')
        b2_path = only(folder, 'b2*/b2_instance_evidence.csv')
        point_path = b2_path.parent / 'b2_candidate_features.csv'
        b3_path = only(folder, 'b3_fusion_summary*.csv')
        config_path = folder/'effective_config.yaml'
        hash_paths.extend([b2_path, point_path, b3_path, config_path])
        b2 = {key(row): row for row in read(b2_path)}
        b3 = {key(row): row for row in read(b3_path)}
        text = config_path.read_text()
        config = {name: np.float32(setting(text, 'B2.Geometry.'+name)) for name in (
            'RawMovingThreshold', 'NormMovingThreshold', 'RawStaticThreshold',
            'NormStaticThreshold', 'HighRatioStaticThreshold', 'HighResidualNormThreshold')}
        assert setting(text, 'B2.Geometry.UseHighRatioMovingGate') == 0
        floor = np.float32(setting(text, 'B2.Geometry.Decision.SigmaFloorMeters'))
        assert '"background_mad"' in text
        selected = [r for r in references if r['sequence'] == sequence]
        wanted = {(r['frame'], r['instance']) for r in selected}
        points = collections.defaultdict(list)
        with point_path.open() as stream:
            for row in csv.DictReader(stream):
                if key(row) in wanted and row['valid'] == '1':
                    points[key(row)].append(tuple(float(row[n]) for n in (
                        'r3d', 'r3d_normalized', 'depth_curr', 'r2d', 'boundary_distance')))
        for ref in selected:
            index = ref['frame'], ref['instance']
            row, fusion = b2[index], b3[index]
            assert row['track_id'] == fusion['track_id'] == ref['track_id']
            assert abs(float(row['timestamp'])-float(ref['timestamp'])) < 1e-6
            assert all(fusion[n] == ref[n] for n in ('bbox_x', 'bbox_y', 'bbox_width', 'bbox_height'))
            state = {'GEOM_MOVING_CANDIDATE': 'M', 'GEOM_STATIC_CANDIDATE': 'S',
                     'GEOM_UNCERTAIN': 'A', 'GEOM_UNRELIABLE': 'U'}[row['geometry_state']]
            eligible = row['moving_gates_evaluated'] == '1'
            result = dict(sequence=sequence, frame=ref['frame'], instance=ref['instance'],
                track_id=ref['track_id'], reference=ref['reference'], eligible=int(eligible),
                b2=state, reason=row['decision_reason'], raw_median=float(row['median_r3d']),
                norm_median=float(row['median_normalized_r3d']),
                global_background_median=float(row['background_median_r3d']),
                global_background_sigma=float(row['background_sigma_r3d']),
                background_count=int(row['background_sample_count']),
                valid_count=int(row['valid_count']), raw_gate_pass=row['moving_raw_gate_pass'],
                norm_gate_pass=row['moving_norm_gate_pass'])
            for name in ('zero_normalized_fraction', 'point_global_agreement_fraction',
                         'global_norm_median', 'global_sigma_floor_norm_median',
                         'global_no_center_norm_median', 'global_point_moving_boundary_m'):
                result[name] = ''
            for name in ('global_only', 'global_sigma_floor_only', 'global_no_center', 'remove_moving_norm_gate'):
                result[name] = state  # Measurement failures stay blocked in every diagnostic.
            if eligible:
                a = np.asarray(points[index], dtype=np.float32)
                assert len(a) == int(row['valid_count'])
                raw = np.median(a[:, 0])
                norm = np.median(a[:, 1])
                high = np.float32(np.mean(a[:, 1] >= config['HighResidualNormThreshold']))
                assert abs(float(raw)-float(row['median_r3d'])) < 1e-6
                assert abs(float(norm)-float(row['median_normalized_r3d'])) < 1e-6
                assert abs(float(high)-float(row['high_residual_ratio'])) < 1e-6
                assert decide(raw, norm, high, config) == state
                mu = np.float32(row['background_median_r3d'])
                sigma = np.float32(row['background_sigma_r3d'])
                assert sigma >= floor
                global_norm = np.maximum(np.float32(0), a[:, 0]-mu)/sigma
                floor_norm = np.maximum(np.float32(0), a[:, 0]-mu)/floor
                no_center = a[:, 0]/sigma
                for name, values in [('global_only', global_norm), ('global_sigma_floor_only', floor_norm),
                                     ('global_no_center', no_center)]:
                    result[name] = decide(raw, np.median(values),
                        np.float32(np.mean(values >= config['HighResidualNormThreshold'])), config)
                result['remove_moving_norm_gate'] = 'M' if raw >= config['RawMovingThreshold'] else state
                result.update(zero_normalized_fraction=float(np.mean(a[:, 1] == 0)),
                    point_global_agreement_fraction=float(np.mean(np.abs(global_norm-a[:, 1]) < 1e-4)),
                    global_norm_median=float(np.median(global_norm)),
                    global_sigma_floor_norm_median=float(np.median(floor_norm)),
                    global_no_center_norm_median=float(np.median(no_center)),
                    global_point_moving_boundary_m=float(mu+config['NormMovingThreshold']*sigma))
                for i, point in enumerate(a):
                    point_records.append(dict(sequence=sequence, frame=ref['frame'], instance=ref['instance'],
                        track_id=ref['track_id'], reference=ref['reference'], raw=float(point[0]),
                        actual_normalized=float(point[1]), depth=float(point[2]), r2d=float(point[3]),
                        boundary_distance=float(point[4]), global_normalized=float(global_norm[i]),
                        global_sigma_floor_normalized=float(floor_norm[i]),
                        global_no_center_normalized=float(no_center[i])))
            records.append(result)
    moving = [r for r in records if r['reference'] == 'D']
    eligible_moving = [r for r in moving if r['eligible']]
    raw_pass = [r for r in eligible_moving if r['raw_gate_pass'] == '1']
    stats = {}
    for label in ('S', 'D'):
        selected = [r for r in records if r['reference'] == label and r['eligible']]
        stats[label] = dict(eligible=len(selected), medians={name: float(np.median([r[name] for r in selected]))
            for name in ('raw_median', 'norm_median', 'global_background_median', 'global_background_sigma')})
    summary = dict(scope='Existing no-high-ratio-gate logs, prior 63 assistant-reviewed snapshot labels; '
        'no independent ground truth. Global coefficients are logged fallback values, not necessarily '
        'the selected depth-bin coefficients. Numerical agreement does not prove fallback selection. '
        'Counterfactuals are arithmetic diagnostics only, with original reliability and raw gates preserved; '
        'no B4 replay or claimed accuracy improvement.', identity_checked=len(records),
        point_summary_decision_audit='Every eligible reference reproduces point count, raw/normalized medians, high ratio and B2 decision',
        reviewed_motion=dict(total=len(moving), eligible=len(eligible_moving),
            b2=dict(collections.Counter(r['b2'] for r in moving)),
            below_raw_moving_threshold=sum(r['raw_gate_pass'] == '0' for r in eligible_moving),
            raw_gate_pass=len(raw_pass), raw_pass_but_norm_fail=sum(r['norm_gate_pass'] == '0' for r in raw_pass),
            zero_normalized_median=sum(r['norm_median'] == 0 for r in eligible_moving),
            all_points_match_global_reference=sum(r['point_global_agreement_fraction'] == 1 for r in eligible_moving)),
        equal_instance_statistics=stats, diagnostics={})
    for name in ('b2', 'global_only', 'global_sigma_floor_only', 'global_no_center', 'remove_moving_norm_gate'):
        summary['diagnostics'][name] = {label: dict(collections.Counter(r[name] for r in records if r['reference'] == label))
                                       for label in ('S', 'D')}
    for path in hash_paths:
        hashes[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    save(args.output/'reviewed_normalization.csv', records)
    save(args.output/'reviewed_points.csv', point_records)
    (args.output/'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
    (args.output/'input_sha256.json').write_text(json.dumps(hashes, indent=2)+'\n')
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
