#!/usr/bin/env python3
"""Audit point residuals, then sweep B2 gates and replay production B4.

Development analysis only: labels are the original assistant-reviewed samples.
No new thresholds are fitted or written to the production configuration.
"""
import argparse
import collections
import csv
import hashlib
import io
import json
from pathlib import Path
import subprocess

import numpy as np

SEQUENCES = ('sitting_static', 'sitting_xyz', 'walking_static', 'walking_xyz')
CATEGORY = {'FUSION_NOT_EVALUATED': 0, 'FUSION_UNRELIABLE': 1,
            'SEM_DYNAMIC_GEOM_MOVING': 2, 'SEM_DYNAMIC_GEOM_STATIC': 3,
            'SEM_STATIC_GEOM_MOVING': 4, 'SEM_STATIC_GEOM_STATIC': 5}
ELIGIBLE = {'GEOM_STATIC_CANDIDATE', 'GEOM_MOVING_CANDIDATE', 'GEOM_UNCERTAIN'}


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def key(row):
    return row['frame_id'], row['instance_id']


def save_csv(path, records):
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader(); writer.writerows(records)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('collection', type=Path)
    p.add_argument('--references', type=Path, required=True)
    p.add_argument('--replay', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args(); args.output.mkdir(parents=True, exist_ok=False)
    references = rows(args.references)
    data, audited, distributions, inputs = {}, [], [], {}
    for seq in SEQUENCES:
        folder = args.collection / (seq + '_run')
        b2_path = next(folder.glob('b2_evidence*/b2_instance_evidence.csv'))
        point_path = b2_path.parent / 'b2_candidate_features.csv'
        points = collections.defaultdict(list)
        # Stream invalid/unmatched candidates rather than retaining their dicts.
        with point_path.open() as stream:
            for row in csv.DictReader(stream):
                if row['valid'] == '1':
                    points[key(row)].append((float(row['r3d']), float(row['r3d_normalized'])))
        arrays = {k: np.asarray(v, dtype=np.float32) for k, v in points.items()}
        b2 = {key(row): row for row in rows(b2_path)}
        b3 = rows(next(folder.glob('b3_fusion_summary*.csv')))
        b3_by_key = {key(row): row for row in b3}
        b4 = {key(row): row for row in rows(next(folder.glob('b4_state_summary*.csv')))
              if int(row['instance_id']) >= 0}
        associations = {key(row): row for row in rows(next(folder.glob('instance_association*.csv')))
                        if row['row_type'] == 'INSTANCE'}
        for name in (b2_path, point_path, next(folder.glob('b3_fusion_summary*.csv')),
                     next(folder.glob('b4_state_summary*.csv')), next(folder.glob('instance_association*.csv')),
                     folder / 'frame_timing.csv'):
            inputs[str(name.resolve())] = hashlib.sha256(name.read_bytes()).hexdigest()
        for index, row in b2.items():
            if row['geometry_state'] not in ELIGIBLE:
                continue
            a = arrays[index]
            assert len(a) == int(row['valid_count']), (seq, index, 'valid count')
            assert abs(float(np.median(a[:, 0])) - float(row['median_r3d'])) < 1e-6
            assert abs(float(np.median(a[:, 1])) - float(row['median_normalized_r3d'])) < 1e-6
            assert abs(float(np.mean(a[:, 1] >= 3.5)) - float(row['high_residual_ratio'])) < 1e-6
        seq_references = []
        for sample in references:
            if sample['sequence'] != seq:
                continue
            index = sample['frame'], sample['instance']; current = b3_by_key[index]
            assert current['track_id'] == sample['track_id'] and all(current[n] == sample[n] for n in
                ('bbox_x', 'bbox_y', 'bbox_width', 'bbox_height')), (seq, index, 'sample identity')
            assert abs(float(current['timestamp']) - float(sample['timestamp'])) < 1e-6
            seq_references.append(sample)
            row = b2[index]; a = arrays.get(index)
            record = dict(sequence=seq, frame=index[0], instance=index[1], reference=sample['reference'],
                          eligible=row['geometry_state'] in ELIGIBLE, geometry=row['geometry_state'],
                          raw_median=row['median_r3d'], norm_median=row['median_normalized_r3d'],
                          valid_points=0 if a is None else len(a))
            for cutoff in (.4, .8, 1.5, 2.5, 3.5):
                record['fraction_ge_' + str(cutoff)] = float(np.mean(a[:, 1] >= cutoff)) if a is not None else None
            audited.append(record)
            if record['eligible'] and sample['reference'] in ('S', 'D'):
                distributions.append((sample['reference'], a))
        data[seq] = dict(b2=b2, b3=b3, b4=b4, arrays=arrays, associations=associations,
                         timing=rows(folder / 'frame_timing.csv'), references=seq_references)
    save_csv(args.output / 'reviewed_point_statistics.csv', audited)
    variants = [(f'point_{point}_ratio_{ratio}', point, ratio, True)
                for point in (.4, .8, 1.5, 2.5, 3.5) for ratio in (.07, .10, .15)]
    variants += [('no_high_ratio_veto', 3.5, .10, False)]
    inputs[str(args.references.resolve())] = hashlib.sha256(args.references.read_bytes()).hexdigest()
    summary = {'scope': __doc__, 'samples_identity_checked': len(audited), 'input_sha256': inputs,
               'replay_sha256': hashlib.sha256(args.replay.read_bytes()).hexdigest(),
               'analysis_source_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
               'point_summary_audit': 'all eligible instance counts, medians and legacy high ratios match',
               'variants': [], 'distribution_instances': dict(collections.Counter(x[0] for x in distributions))}
    flattened = []
    for name, point, ratio, use_gate in variants:
        result = dict(name=name, point_cutoff=point, ratio_threshold=ratio, use_ratio_gate=use_gate,
                      sequences={}, reviewed_b2={}, reviewed_b4={})
        labels = []
        for seq, d in data.items():
            frames = collections.defaultdict(list); decisions = {}
            for source in d['b3']:
                row = source.copy(); index = key(row); b = d['b2'][index]
                if b['geometry_state'] in ELIGIBLE:
                    high = np.float32(np.mean(d['arrays'][index][:, 1] >= np.float32(point)))
                    moving = (float(b['median_r3d']) >= np.float32(.020) and
                              float(b['median_normalized_r3d']) >= np.float32(.40) and
                              (not use_gate or high >= np.float32(ratio)))
                    static = (float(b['median_r3d']) <= np.float32(.018) and
                              float(b['median_normalized_r3d']) <= np.float32(.10) and high <= np.float32(.06))
                    if moving:
                        row.update(geometry_state='3', fusion_category='SEM_DYNAMIC_GEOM_MOVING', fusion_reliable='1')
                    elif static:
                        row.update(geometry_state='2', fusion_category='SEM_DYNAMIC_GEOM_STATIC', fusion_reliable='1')
                    else:
                        row.update(geometry_state='4', fusion_category='FUSION_UNRELIABLE', fusion_reliable='0')
                decisions[index] = ('D' if row['fusion_category'] == 'SEM_DYNAMIC_GEOM_MOVING' else
                                    'S' if row['fusion_category'] == 'SEM_DYNAMIC_GEOM_STATIC' else 'P')
                frames[int(row['frame_id'])].append(row)
            protocol = []
            for timing in d['timing']:
                instances = frames[int(timing['frame'])]
                protocol.append(f"{timing['frame']} {timing['timestamp']} {len(instances)}")
                for row in instances:
                    identity = d['associations'][key(row)]
                    protocol.append(' '.join(map(str, [row['instance_id'], row['track_id'], row['geometry_state'],
                        CATEGORY[row['fusion_category']], row['fusion_reliable'], row['semantic_dynamic_prior'],
                        row['class_id'], identity['allow_state_inheritance'], identity['allow_geometry_pair']])))
            output = subprocess.check_output([str(args.replay.resolve()), '1'], input='\n'.join(protocol)+'\n', text=True)
            replay = {key(row): row for row in csv.DictReader(io.StringIO(output))}
            assert set(replay) == set(d['b4'])
            if point == 3.5 and ratio == .10 and use_gate:
                for index, row in replay.items():
                    for old, new in [('current_state', 'state'), ('static_count', 'static_count'),
                                     ('dynamic_count', 'dynamic_count'), ('recovery_count', 'recovery_count')]:
                        assert d['b4'][index][old] == row[new], (seq, index, old, name)
            result['sequences'][seq] = {'b2': dict(collections.Counter(decisions.values())),
                                      'b4': dict(collections.Counter(row['state'] for row in replay.values()))}
            for sample in d['references']:
                index = sample['frame'], sample['instance']
                labels.append((sample['reference'], decisions[index], replay[index]['state']))
        for label in ('S', 'D', 'U'):
            result['reviewed_b2'][label] = dict(collections.Counter(b2 for ref, b2, b4 in labels if ref == label))
            result['reviewed_b4'][label] = dict(collections.Counter(b4 for ref, b2, b4 in labels if ref == label))
        summary['variants'].append(result)
        flattened.append(dict(name=name, point_cutoff=point, ratio_threshold=ratio, use_ratio_gate=use_gate,
            moving_evidence=sum(seq['b2'].get('D', 0) for seq in result['sequences'].values()),
            static_to_S=result['reviewed_b4']['S'].get('S', 0), static_to_D=result['reviewed_b4']['S'].get('D', 0),
            moving_to_S=result['reviewed_b4']['D'].get('S', 0), moving_to_D=result['reviewed_b4']['D'].get('D', 0),
            moving_to_P=result['reviewed_b4']['D'].get('P', 0)))
    summary['baseline_replay_audit'] = 'all four sequences reproduce original B4 states and Ns/Nd/Nr exactly'
    (args.output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
    save_csv(args.output / 'sweep.csv', flattened)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for label, color in [('S', '#237b54'), ('D', '#c43e45')]:
        selected = [a for ref, a in distributions if ref == label]
        for ax, column, limit in [(axes[0], 0, .08), (axes[1], 1, 5.)]:
            x = np.linspace(0, limit, 401)
            cdf = np.mean([np.mean(a[:, column, None] <= x, axis=0) for a in selected], axis=0)
            ax.plot(x, cdf, color=color, label=f'{label} reference ({len(selected)} eligible instances)')
            ax.set_ylabel('Mean within-instance CDF'); ax.legend(fontsize=8); ax.grid(alpha=.2)
            ax.set_ylim(0, 1.02)
    axes[0].set_xlabel('Point 3D residual (m)'); axes[1].set_xlabel('Point normalized residual')
    axes[0].axvline(.020, color='#777777', ls='--'); axes[1].axvline(3.5, color='#777777', ls='--')
    fig.suptitle('Development reference samples; equal weight per instance, not per point')
    fig.tight_layout(); fig.savefig(args.output / 'point_residual_distributions.png', dpi=180)
    print(json.dumps(flattened, indent=2))


if __name__ == '__main__':
    main()
