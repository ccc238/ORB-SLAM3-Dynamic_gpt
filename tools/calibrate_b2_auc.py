#!/usr/bin/env python3
"""Fit candidate B2 AUC thresholds from explicitly labeled static instance frames.

Labels CSV: evidence_csv,frame_id,instance_id,label
Paths are relative to the labels CSV. label must be static or moving; only
static rows fit the null. This does not infer truth from filenames or old B2.
"""
import argparse
import csv
import json
import math
from pathlib import Path

MATCH_KEYS = (
    'B2.Geometry.AUC.MaxDepthDifferenceMeters',
    'B2.Geometry.AUC.MinLocalBackground',
    'B2.Geometry.AUC.MinCoverage',
    'B2.Geometry.AUC.MinEffectiveBackground',
)


def quantile(values, probability):
    values = sorted(values)
    position = (len(values) - 1) * probability
    low = int(position)
    high = math.ceil(position)
    return values[low] + (values[high] - values[low]) * (position - low)


def load_evidence(path):
    metadata = dict(line.split('=', 1) for line in
                    (path.parent / 'b2_metadata.txt').read_text().splitlines() if '=' in line)
    if metadata.get('auc_algorithm') != 'depth_matched_auc_v1':
        raise ValueError(f'{path}: missing/unsupported AUC algorithm')
    rows = {}
    with path.open(newline='') as stream:
        for row in csv.DictReader(stream):
            key = (row['frame_id'], row['instance_id'])
            if key in rows:
                raise ValueError(f'{path}: duplicate instance-frame {key}; split reset runs')
            rows[key] = row
    # Reject mixed collection pipelines; source paths/dataset names may differ.
    signature = {k: v for k, v in metadata.items() if k.startswith((
        'B2.Candidate.', 'B2.Association.', 'B2.Reliability.', 'Depth.', 'Coarse.'))}
    for key in MATCH_KEYS + ('B2.Geometry.MinMatchedFeatures', 'B2.Geometry.MinMatchRatio',
                            'B2.Geometry.MinValidFeatures', 'B2.Geometry.MinValidMatchRatio',
                            'B2.Geometry.MinDepthMeters', 'B2.Geometry.MaxDepthMeters',
                            'B2.Geometry.BackgroundExclusionDilateRadius',
                            'B2.Geometry.Decision.MinBackgroundSamples', 'yolo_model_sha256'):
        signature[key] = metadata[key]
    return rows, metadata, signature


def calibrate(args):
    if not 0 < args.static_quantile < args.moving_quantile < 1:
        raise ValueError('Require 0 < static_quantile < moving_quantile < 1')
    if not math.isfinite(args.minimum_delta_gap_m) or args.minimum_delta_gap_m <= 0:
        raise ValueError('minimum_delta_gap_m must be positive and finite')
    if args.min_static_frames < 2:
        raise ValueError('min_static_frames must be >= 2')
    cache, seen, samples = {}, set(), []
    reference, metadata = None, None
    excluded = 0
    with args.labels.open(newline='') as stream:
        for label in csv.DictReader(stream):
            if label['label'] not in ('static', 'moving'):
                raise ValueError('Labels must explicitly be static or moving')
            path = (args.labels.parent / label['evidence_csv']).resolve()
            key = (path, label['frame_id'], label['instance_id'])
            if key in seen:
                raise ValueError(f'Duplicate label: {key}')
            seen.add(key)
            if path not in cache:
                cache[path] = load_evidence(path)
            rows, current_metadata, signature = cache[path]
            if reference is None:
                reference, metadata = signature, current_metadata
            elif signature != reference:
                raise ValueError('Collection parameters differ; calibrate separately')
            row = rows[(label['frame_id'], label['instance_id'])]
            a, d = float(row['auc_3d']), float(row['delta_3d_m'])
            eligible = (row['evidence_sufficient'] == '1' and row['auc_reference_reliable'] == '1'
                        and row['auc_geometry_state'] != 'GEOM_UNRELIABLE'
                        and int(row['auc_matched_count']) >= int(metadata['B2.Geometry.MinValidFeatures'])
                        and int(row['background_sample_count']) >= int(metadata['B2.Geometry.Decision.MinBackgroundSamples'])
                        and math.isfinite(a) and 0 <= a <= 1 and math.isfinite(d))
            if not eligible:
                excluded += 1
                continue
            samples.append((label['label'], a, d, str(path)))
    static = [r for r in samples if r[0] == 'static']
    if len(static) < args.min_static_frames:
        raise ValueError(f'Only {len(static)} eligible static instance frames; need {args.min_static_frames}')
    sa = quantile([r[1] for r in static], args.static_quantile)
    sd = quantile([r[2] for r in static], args.static_quantile)
    ma = max(quantile([r[1] for r in static], args.moving_quantile), sa + 1e-6)
    md = max(quantile([r[2] for r in static], args.moving_quantile), sd + args.minimum_delta_gap_m)
    if ma > 1:
        raise ValueError('Static AUC saturates at 1; cannot fit separated rank thresholds')
    thresholds = {'StaticThreshold': sa, 'MovingThreshold': ma,
                  'StaticDeltaMeters': sd, 'MovingDeltaMeters': md}
    lines = ['%YAML:1.0', '# Candidate thresholds; validate on held-out labeled sequences.',
             '# Merge these keys into a copy of the original config, without duplicate keys.',
             'B2.Geometry.AUC.Enable: 1']
    lines += [f'{key}: {metadata[key]}' for key in MATCH_KEYS]
    lines += [f'B2.Geometry.AUC.{key}: {value:.17g}' for key, value in thresholds.items()]
    args.output.write_text('\n'.join(lines) + '\n')
    report = {'algorithm': 'depth_matched_auc_v1', 'labels': str(args.labels.resolve()),
              'static_quantile': args.static_quantile, 'moving_quantile': args.moving_quantile,
              'minimum_delta_gap_m': args.minimum_delta_gap_m,
              'static_instance_frames': len(static), 'excluded_instance_frames': excluded,
              'source_files': sorted(str(p) for p in cache), 'collection_signature': reference,
              'thresholds': thresholds, 'groups': {}}
    for group in ('static', 'moving'):
        selected = [r for r in samples if r[0] == group]
        report['groups'][group] = {
            'count': len(selected),
            'static_candidate': sum(a <= sa and d <= sd for _, a, d, _ in selected),
            'moving_candidate': sum(a >= ma and d >= md for _, a, d, _ in selected),
        }
    report['note'] = ('Training statistics only. Adjacent instance frames are dependent. '
                      'Use separate contiguous sequences/runs for validation; these are not p values.')
    args.output.with_suffix('.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'static_instance_frames': len(static), 'thresholds': thresholds,
                      'output': str(args.output)}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--labels', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--static-quantile', type=float, default=.95)
    parser.add_argument('--moving-quantile', type=float, default=.99)
    parser.add_argument('--minimum-delta-gap-m', type=float, required=True,
                        help='Required operational metre-scale gap above static cutoff; not inferred from AUC')
    parser.add_argument('--min-static-frames', type=int, default=100)
    args = parser.parse_args()
    try:
        calibrate(args)
    except (ValueError, KeyError, OSError) as error:
        parser.exit(2, f'Calibration failed: {error}\n')


if __name__ == '__main__':
    main()
