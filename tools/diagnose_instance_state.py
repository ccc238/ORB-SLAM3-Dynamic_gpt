#!/usr/bin/env python3
"""Audit original experiment and replay fixed B3 evidence through production B4.

This isolates temporal behavior. It does not estimate changed SLAM poses,
detector output, or dynamic recall on an independently labelled test set.
"""
import argparse
import collections
import csv
import hashlib
import io
import json
from pathlib import Path
import subprocess


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def key(row):
    return int(row['frame_id']), int(row['instance_id'])


def write_csv(path, values):
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(values[0]))
        writer.writeheader()
        writer.writerows(values)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('--replay', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    summary = {'scope': 'fixed-evidence replay; not an end-to-end rerun', 'sequences': {}}
    samples = rows(args.experiment / 'reviewed_samples.csv')
    reviewed = []
    categories = {'FUSION_UNRELIABLE': 1, 'FUSION_NOT_EVALUATED': 0,
                  'SEM_DYNAMIC_GEOM_MOVING': 2, 'SEM_DYNAMIC_GEOM_STATIC': 3,
                  'SEM_STATIC_GEOM_MOVING': 4, 'SEM_STATIC_GEOM_STATIC': 5}
    hashes = {}
    for sequence in ('sitting_static', 'sitting_xyz', 'walking_static', 'walking_xyz'):
        run = args.experiment / (sequence + '_run')
        b3_path = next(run.glob('b3_fusion_summary*.csv'))
        b4_path = next(run.glob('b4_state_summary*.csv'))
        association_path = next(run.glob('instance_association*.csv'))
        b2_path = next(run.glob('b2_evidence*/b2_instance_evidence.csv'))
        timing_path = run / 'frame_timing.csv'
        for path in (b3_path, b4_path, association_path, b2_path, timing_path):
            hashes[str(path.resolve())] = hashlib.sha256(path.read_bytes()).hexdigest()
        b3 = rows(b3_path)
        original = {key(row): row for row in rows(b4_path) if int(row['instance_id']) >= 0}
        associations = {key(row): row for row in rows(association_path) if row['row_type'] == 'INSTANCE'}
        frames = collections.defaultdict(list)
        for row in b3:
            frames[int(row['frame_id'])].append(row)
        protocol = []
        for timing in rows(timing_path):
            frame = int(timing['frame'])
            instances = frames[frame]
            protocol.append(f"{frame} {timing['timestamp']} {len(instances)}")
            for row in instances:
                identity = associations[key(row)]
                protocol.append(' '.join(map(str, [row['instance_id'], row['track_id'],
                    row['geometry_state'], categories[row['fusion_category']], row['fusion_reliable'],
                    row['semantic_dynamic_prior'], row['class_id'],
                    identity['allow_state_inheritance'], identity['allow_geometry_pair']])))
        evidence = '\n'.join(protocol) + '\n'
        (args.output / (sequence + '_evidence.txt')).write_text(evidence)
        replayed = {}
        for enabled in (0, 1):
            output = subprocess.check_output([str(args.replay.resolve()), str(enabled)], input=evidence, text=True)
            (args.output / f'{sequence}_replay_{enabled}.csv').write_text(output)
            replayed[enabled] = {key(row): row for row in csv.DictReader(io.StringIO(output))}
        assert set(original) == set(replayed[0]) == set(replayed[1]), sequence
        # Validate the replay harness against original states AND counters.
        mismatches = []
        for index, row in original.items():
            for old, new in [('current_state', 'state'), ('static_count', 'static_count'),
                             ('dynamic_count', 'dynamic_count'), ('recovery_count', 'recovery_count')]:
                if row[old] != replayed[0][index][new]:
                    mismatches.append((index, old, row[old], replayed[0][index][new]))
        if mismatches:
            raise AssertionError((sequence, mismatches[:10]))
        b2 = rows(b2_path)
        sufficient = [row for row in b2 if row['geometry_state'] in
                      ('GEOM_STATIC_CANDIDATE', 'GEOM_MOVING_CANDIDATE', 'GEOM_UNCERTAIN')]
        transitions = [row for row in replayed[1].values() if row['reason'] == 'S_TO_P_AMBIGUOUS']
        summary['sequences'][sequence] = {
            'baseline_replay_exact': True, 'instance_outputs': len(original),
            'before': dict(collections.Counter(row['current_state'] for row in original.values())),
            'after': dict(collections.Counter(row['state'] for row in replayed[1].values())),
            'static_revocations': len(transitions),
            'b2_decisions': dict(collections.Counter(row['geometry_state'] for row in b2)),
            'b2_reasons': dict(collections.Counter(row['decision_reason'] for row in b2)),
            # The archived experiment's thresholds, not fitted here. The
            # point-level high residual cutoff is separately fixed at 3.5.
            'moving_gates': {
                'evaluated_rows': len(sufficient),
                'raw_median_ge_0_020': sum(float(row['median_r3d']) >= .020 for row in sufficient),
                'norm_median_ge_0_40': sum(float(row['median_normalized_r3d']) >= .40 for row in sufficient),
                'high_ratio_ge_0_10': sum(float(row['high_residual_ratio']) >= .10 for row in sufficient),
                'note': 'counts of individual gates, not mutually exclusive causes'},
            'static_on_ambiguous_before': sum(row['current_state'] == 'S' and
                row['b3_reason'] == 'AMBIGUOUS_GEOMETRIC_EVIDENCE' for row in original.values()),
            'static_on_ambiguous_after': sum(replayed[1][key(row)]['state'] == 'S' and
                row['geometry_state'] == '4' for row in b3),
        }
        for sample in samples:
            if sample['sequence'] != sequence:
                continue
            index = int(sample['frame']), int(sample['instance'])
            reviewed.append(dict(sequence=sequence, frame=index[0], instance=index[1],
                reference=sample['reference'], subject=sample['subject'], before=sample['temporal'],
                after=replayed[1][index]['state'], reason=replayed[1][index]['reason']))
    summary['reviewed_samples'] = {}
    for method in ('before', 'after'):
        summary['reviewed_samples'][method] = {
            reference: dict(collections.Counter(row[method] for row in reviewed if row['reference'] == reference))
            for reference in ('S', 'D', 'U')}
    summary['input_sha256'] = hashes
    root = Path(__file__).resolve().parents[1]
    summary['source_sha256'] = {name: hashlib.sha256((root / name).read_bytes()).hexdigest() for name in
        ('src/B4TemporalStateMachine.cc', 'include/Deep/B4Config.h', 'tools/replay_b4_evidence.cc')}
    summary['replay_binary_sha256'] = hashlib.sha256(args.replay.read_bytes()).hexdigest()
    write_csv(args.output / 'reviewed_comparison.csv', reviewed)
    (args.output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({k: v for k, v in summary.items() if not k.endswith('sha256')}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
