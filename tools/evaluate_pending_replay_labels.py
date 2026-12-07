#!/usr/bin/env python3
"""Check B4 replay eligibility on frozen main-ORB associations and human labels."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path


def rows(path):
    with path.open(newline='') as stream:
        yield from csv.DictReader(stream)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--audit', type=Path, required=True)
    p.add_argument('--labels', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    truth = json.loads(args.labels.read_text())
    labels = {(r['sequence'], r['frame_id'], r['feature_index']): r for r in truth['point_labels']}
    results, changed_labels = {}, []
    for name, sequence in [('full_sitting', 'fr3_sitting_static'), ('full_walking', 'fr3_walking_xyz')]:
        scenarios = {s: {(int(r['frame_id']), int(r['instance_id'])): r for r in rows(args.audit/name/(s+'.csv'))}
                     for s in ['baseline', 'static_enter_1', 'static_enter_3', 'expiry_off']}
        counts = {scenario: Counter() for scenario in scenarios}
        for row in rows(args.source/(name+'_capture')/'points.csv'):
            if row['phase'] != 'pre_pose_optimization' or row['region'] != 'INTERIOR': continue
            key = (int(row['frame_id']), int(row['instance_id']))
            assert scenarios['baseline'][key]['current_state'] == row['current_state']
            associated = row['has_map_point'] == '1'
            label = labels.get((sequence, key[0], int(row['feature_index'])))
            baseline_allowed = row['proposed_policy'] in ('0', '1')
            assert baseline_allowed == (row['current_state'] == 'S')
            for scenario, states in scenarios.items():
                allowed = states[key]['current_state'] == 'S'
                count = counts[scenario]
                count['interior_points'] += 1
                count['associated'] += associated
                count['allowed_associations'] += associated and allowed
                count['additional_allowed_associations'] += associated and allowed and not baseline_allowed
                if label:
                    count['label_'+label['label']] += 1
                    count['labelled_associated_'+label['label']] += associated
                    count['labelled_allowed_associations_'+label['label']] += associated and allowed
                    count['labelled_additional_associations_'+label['label']] += associated and allowed and not baseline_allowed
                    if associated and allowed != baseline_allowed:
                        changed_labels.append(dict(sequence=sequence, scenario=scenario, task_id=label['task_id'],
                            frame_id=key[0], instance_id=key[1], feature_index=row['feature_index'], truth=label['label'],
                            before=row['current_state'], after=states[key]['current_state']))
        results[name] = {s: dict(c) for s, c in counts.items()}
    (args.output/'summary.json').write_text(json.dumps(dict(results=results, limitations=[
        'Frozen input associations only: no rematching, new maps, pose feedback or real SLAM run.',
        'Eligibility changes are not final optimizer inlier changes or trajectory effects.',
        'Existing region labels are development samples; no extrapolation to unlabelled frames.']), indent=2)+'\n')
    with (args.output/'changed_labelled_associations.csv').open('w', newline='') as stream:
        fields = ['sequence', 'scenario', 'task_id', 'frame_id', 'instance_id', 'feature_index', 'truth', 'before', 'after']
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader();writer.writerows(changed_labels)
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
