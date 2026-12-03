#!/usr/bin/env python3
"""Check sample identity before reusing reference labels; evaluate ATE with evo."""
import argparse
import collections
import csv
import json
from pathlib import Path

from evo.core import metrics, sync
from evo.tools import file_interface


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('validation', type=Path)
    parser.add_argument('--baseline', type=Path,
                        help='optional baseline runs; reference labels still come from experiment')
    args = parser.parse_args()
    samples = rows(args.experiment / 'reviewed_samples.csv')
    aligned = []
    trajectories = []
    actions = []
    for sequence in ('sitting_static', 'sitting_xyz', 'walking_static', 'walking_xyz'):
        original = (args.baseline or args.experiment) / (sequence + '_run')
        revised = args.validation / (sequence + '_run')
        b3 = {(row['frame_id'], row['instance_id']): row for row in
              rows(next(revised.glob('b3_fusion_summary*.csv')))}
        b4 = {(row['frame_id'], row['instance_id']): row for row in
              rows(next(revised.glob('b4_state_summary*.csv')))}
        original_b4 = {(row['frame_id'], row['instance_id']): row for row in
                       rows(next(original.glob('b4_state_summary*.csv')))}
        frontend = [row for row in rows(revised / 'dynamic_frontend.csv') if
                    row['row_type'] == 'INSTANCE' and row['b3_reason'] == 'AMBIGUOUS_GEOMETRIC_EVIDENCE']
        actions.append({'sequence': sequence, 'ambiguous_instance_rows': len(frontend),
                       'fine_allowed': sum(row['allow_fine'] == '1' for row in frontend),
                       'map_allowed': sum(row['allow_map'] == '1' for row in frontend)})
        for sample in samples:
            if sample['sequence'] != sequence:
                continue
            index = sample['frame'], sample['instance']
            current = b3.get(index)
            matches = current is not None and current['track_id'] == sample['track_id'] and all(
                current[name] == sample[name] for name in ('bbox_x', 'bbox_y', 'bbox_width', 'bbox_height'))
            matches = matches and abs(float(current['timestamp']) - float(sample['timestamp'])) < 1e-6
            aligned.append(dict(sequence=sequence, frame=sample['frame'], instance=sample['instance'],
                reference=sample['reference'], subject=sample['subject'], identity_checked=bool(matches),
                before=original_b4[index]['current_state'], after=b4[index]['current_state'] if matches else 'UNALIGNED'))
        manifest = json.loads((original / 'run_manifest.json').read_text())
        groundtruth = Path(manifest['command'][4]) / 'groundtruth.txt'
        comparison = {'sequence': sequence}
        for label, folder in [('original', original), ('revised', revised)]:
            reference, estimate = sync.associate_trajectories(
                file_interface.read_tum_trajectory_file(str(groundtruth)),
                file_interface.read_tum_trajectory_file(str(folder / 'CameraTrajectory.txt')), max_diff=.02)
            estimate.align(reference, correct_scale=False)
            ape = metrics.APE(metrics.PoseRelation.translation_part)
            ape.process_data((reference, estimate))
            comparison[label] = {'matched_poses': estimate.num_poses,
                'ate_rmse_m': float(ape.get_statistic(metrics.StatisticsType.rmse))}
        trajectories.append(comparison)
    result = {'scope': 'original assistant-reviewed labels reused only after timestamp, bbox and track identity checks; '
                       'single rerun, not independent ground truth',
              'samples_total': len(aligned), 'samples_identity_checked': sum(row['identity_checked'] for row in aligned),
              'baseline_runs': str((args.baseline or args.experiment).resolve()),
              'trajectory_protocol': 'evo APE translation, SE3 alignment without scale, timestamp max diff 0.02s',
              'trajectories': trajectories, 'ambiguous_actions': actions}
    for method in ('before', 'after'):
        result[method] = {label: dict(collections.Counter(row[method] for row in aligned
                         if row['reference'] == label and row['identity_checked'])) for label in ('S', 'D', 'U')}
    with (args.validation / 'checked_reference_comparison.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(aligned[0]))
        writer.writeheader()
        writer.writerows(aligned)
    (args.validation / 'evaluation.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
