#!/usr/bin/env python3
"""Verify human region labels and measure the existing policy on labelled points."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics


def inside(x, y, vertices):
    hit = False
    for (a, b), (c, d) in zip(vertices, vertices[-1:]+vertices[:-1]):
        if (b > y) != (d > y) and x < (c-a)*(y-b)/(d-b)+a:
            hit = not hit
    return hit


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--packet', type=Path, required=True)
    p.add_argument('--labels', type=Path, required=True)
    p.add_argument('--capture', type=Path, required=True)
    p.add_argument('--walking-capture', type=Path)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    packet = json.loads(args.packet.read_text())
    labels = json.loads(args.labels.read_text())
    assert labels['annotation_source'] == 'HUMAN_REGION_ANNOTATION'
    assert labels['run_identity'] == packet['run_identity']
    sequences = {task['sequence'] for task in packet['tasks']}
    if 'runs' in packet['run_identity']:
        assert args.walking_capture and sequences == {'fr3_sitting_static', 'fr3_walking_xyz'}
        capture_paths = {'fr3_sitting_static': args.capture, 'fr3_walking_xyz': args.walking_capture}
        identities = packet['run_identity']['runs']
    else:
        assert len(sequences) == 1
        capture_paths = {next(iter(sequences)): args.capture}
        identities = {next(iter(sequences)): packet['run_identity']}
    for sequence, capture in capture_paths.items():
        identity = identities[sequence]
        assert hashlib.sha256((capture/'snapshots.csv').read_bytes()).hexdigest() == identity['capture_snapshots_sha256']
        digest = hashlib.sha256()
        with (capture/'points.csv').open('rb') as stream:
            for block in iter(lambda: stream.read(1024*1024), b''):
                digest.update(block)
        assert digest.hexdigest() == identity['capture_points_sha256']
    tasks = {t['task_id']: t for t in packet['tasks']}
    assert set(labels['regions']) <= tasks.keys()
    reconstructed = {}
    for tid, regions in labels['regions'].items():
        task = tasks[tid]
        assert labels['target_confirmed'].get(tid) is True, 'Target identity was not confirmed'
        for region in regions:
            assert region['label'] in ('STATIC', 'MOVING', 'UNKNOWN')
            vertices = region['vertices']
            assert len(vertices) >= 3
            assert all(len(v) == 2 and all(isinstance(a, (int, float)) and math.isfinite(a) for a in v)
                       and 0 <= v[0] <= 639 and 0 <= v[1] <= 479 for v in vertices)
        for point in task['points']:
            hits = {r['label'] for r in regions if inside(point['x'], point['y'], r['vertices'])}
            if hits:
                key = (tid, point['feature_index'])
                reconstructed[key] = dict(label=next(iter(hits)) if len(hits) == 1 else 'UNKNOWN',
                                          conflict=len(hits) > 1)
    exported = {}
    for row in labels['point_labels']:
        tid = row['task_id']
        task = tasks[tid]
        point = next(q for q in task['points'] if q['feature_index'] == row['feature_index'])
        assert all(row[k] == task[k] for k in ('frame_id', 'timestamp', 'instance_id', 'sequence'))
        assert row['x'] == point['x'] and row['y'] == point['y']
        key = (tid, row['feature_index'])
        assert key not in exported
        exported[key] = dict(label=row['label'], conflict=row['conflict'])
    assert exported == reconstructed, 'Exported point labels disagree with explicit regions'
    assert reconstructed, 'No labelled main ORB points'
    lookup = defaultdict(list)
    for (tid, feature), truth in reconstructed.items():
        task = tasks[tid]
        lookup[(task['sequence'], task['frame_id'], feature)].append((tid, task, truth))
    counts, residuals = defaultdict(Counter), defaultdict(list)
    matched_labels = set()
    snapshots = {}
    for sequence, capture in capture_paths.items():
        with (capture/'snapshots.csv').open() as stream:
            snapshots.update({(sequence, r['snapshot_id']): r for r in csv.DictReader(stream)})
    def captured_rows():
        for sequence, capture in capture_paths.items():
            with (capture/'points.csv').open() as stream:
                for row in csv.DictReader(stream):
                    yield sequence, row
    for sequence, row in captured_rows():
        key = (sequence, int(row['frame_id']), int(row['feature_index']))
        if key not in lookup:
            continue
        for tid, task, truth in lookup[key]:
            assert int(row['instance_id']) == task['instance_id']
            point = next(q for q in task['points'] if q['feature_index'] == key[2])
            assert float(row['u']) == point['x'] and float(row['v']) == point['y']
            matched_labels.add((tid, key[2]))
            phase = row['phase']
            group = counts[(sequence, phase, truth['label'])]
            group['labelled_observations'] += 1
            group['proposed_allowed'] += row['proposed_policy'] in ('0', '1')
            group['proposed_excluded'] += row['proposed_policy'] not in ('0', '1')
            group['has_association'] += row['has_map_point'] == '1'
            group['allowed_association'] += row['has_map_point'] == '1' and row['proposed_policy'] in ('0', '1')
            group['excluded_association'] += row['has_map_point'] == '1' and row['proposed_policy'] not in ('0', '1')
            group['no_association'] += row['has_map_point'] == '0'
            group['depth_quality_pass'] += row['depth_quality_valid'] == '1'
            group['pose_reliable'] += snapshots[(sequence, row['snapshot_id'])]['pose_reliable'] == '1'
            if row['map_residual_m']:
                residuals[(sequence, phase, truth['label'])].append(float(row['map_residual_m']))
    assert matched_labels == reconstructed.keys()
    args.output.mkdir(parents=True, exist_ok=False)
    output = [dict(sequence=k[0], phase=k[1], truth=k[2], **v,
                   map_residual_n=len(residuals[k]),
                   map_residual_median_m=statistics.median(residuals[k]) if residuals[k] else None)
              for k, v in sorted(counts.items())]
    result = dict(status='LABELS_VERIFIED_DEVELOPMENT_DIAGNOSIS',
                  labelled_points=len(reconstructed), labelled_tasks=len({k[0] for k in reconstructed}),
                  labels_sha256=hashlib.sha256(args.labels.read_bytes()).hexdigest(),
                  per_phase=output,
                  limitations=['Labels apply only to explicit regions in exact displayed frames.',
                               'No cross-frame propagation or instance-wide truth expansion.',
                               'Policy eligibility and association availability are reported separately.',
                               'This is development evidence, not independent testing or an ATE result.'])
    (args.output/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    (args.output/'verified_labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
