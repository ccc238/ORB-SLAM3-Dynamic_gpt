#!/usr/bin/env python3
"""Audit main-ORB policy snapshots. Residual bins are descriptions, not truth labels."""
import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import statistics

import numpy as np


def rows(path):
    with path.open(newline='') as stream:
        yield from csv.DictReader(stream)


def number(row, key):
    try:
        value = float(row[key])
        return value if math.isfinite(value) else None
    except (ValueError, KeyError):
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    snapshots = {r['snapshot_id']: r for r in rows(args.capture/'snapshots.csv')}
    acquisitions = list(rows(args.capture/'acquisitions.csv'))
    assert len({r['frame_id'] for r in acquisitions}) == len(acquisitions)
    assert snapshots and all(r['input_hash_before'] == r['input_hash_after'] for r in snapshots.values())
    fine = list(rows(next(args.run.glob('fine_feature_policy_*.csv'))))
    coarse = list(rows(next(args.run.glob('coarse_feature_filter_*.csv'))))
    coarse_by_branch = defaultdict(list)
    for row in coarse:
        coarse_by_branch[(row['frame_id'], row['branch'])].append(row)
    validated_pose = {r['frame_id']: r for r in snapshots.values() if r['phase'] == 'pre_local_map'}
    excluded_rows = []
    all_groups, by_snapshot = defaultdict(Counter), defaultdict(Counter)
    residuals = defaultdict(list)
    feature_indices = defaultdict(set)
    same_id = defaultdict(lambda: defaultdict(list))
    for row in rows(args.capture/'points.csv'):
        sid = row['snapshot_id']
        snapshot = snapshots[sid]
        assert all(row[k] == snapshot[k] for k in ['frame_id', 'timestamp', 'phase', 'sequence_id', 'map_id'])
        i = int(row['feature_index'])
        assert i not in feature_indices[sid]
        feature_indices[sid].add(i)
        phase = row['phase']
        state = row['previous_state'] if phase == 'pre_coarse' else row['current_state']
        group = all_groups[(phase, row['region'], state)]
        group['features'] += 1
        matched = row['has_map_point'] == '1'
        rejected = row['proposed_policy'] in ('2', '3', '4', '5')
        outlier = row['outlier'] == '1'
        quality = row['depth_quality_valid'] == '1'
        group['associated'] += matched
        group['no_association'] += not matched
        group['policy_excluded_associated'] += matched and rejected
        group['policy_allowed_associated'] += matched and not rejected
        group['associated_nonoutlier'] += matched and not outlier
        group['depth_quality_pass'] += quality
        group['associated_quality_nonoutlier'] += matched and quality and not outlier
        valid_context = (matched and quality and not outlier and row['map_bad'] == '0'
                         and snapshot['pose_reliable'] == '1')
        # A diagnostic context is NOT a static-motion label or new acceptance rule.
        group['associated_quality_nonoutlier_reliable_pose'] += valid_context
        group['quality_reason_'+row['depth_quality_reason']] += 1
        value = number(row, 'map_residual_m')
        if valid_context and value is not None:
            residuals[(phase, row['region'], state)].append(value)
            for bound in (.005, .010, .020, .050):
                group[f'context_map_residual_le_{bound:.3f}m'] += value <= bound
        count = by_snapshot[sid]
        count['N'] += 1
        count['before'] += matched
        count['after'] += matched and not rejected
        if matched and rejected:
            count[{'2': 'P', '3': 'D', '4': 'boundary', '5': 'unknown'}[row['proposed_policy']]] += 1
        if phase in ('pre_pose_optimization', 'pre_coarse') and matched:
            same_id[sid][row['map_point_id']].append(row)
        if phase == 'pre_coarse' and matched and row['proposed_policy'] in ('2', '3'):
            records = coarse_by_branch[(row['frame_id'], row['branch'])]
            target_pose = validated_pose.get(row['frame_id'])
            if (len(records) == 1 and records[0]['coarse_policy_applied'] == '1'
                    and target_pose and target_pose['has_pose'] == '1'):
                z = number(row, 'depth_m')
                world = [number(row, 'world_'+axis) for axis in 'xyz']
                if z is not None and z > 0 and all(v is not None for v in world):
                    world = np.array(world+[1.])
                    predicted = np.array([sum(float(target_pose[f't{r}{c}'])*world[c] for c in range(4))
                                          for r in range(3)])
                    measured = np.array([(float(row['u_undist'])-float(target_pose['cx']))*z/float(target_pose['fx']),
                                         (float(row['v_undist'])-float(target_pose['cy']))*z/float(target_pose['fy']), z])
                    excluded_rows.append(dict(frame_id=row['frame_id'], snapshot_id=sid,
                        feature_index=row['feature_index'], instance_id=row['instance_id'],
                        previous_state=row['previous_state'], map_point_id=row['map_point_id'],
                        depth_quality_pass=row['depth_quality_valid'], outlier=row['outlier'],
                        validated_pose_reliable=target_pose['pose_reliable'],
                        map_residual_with_validated_pose_m=float(np.linalg.norm(measured-predicted))))
    for sid, snapshot in snapshots.items():
        assert feature_indices[sid] == set(range(int(snapshot['N'])))
        assert by_snapshot[sid]['N'] == int(snapshot['N'])
    fine_snapshots = {(r['frame_id'], r['phase']): sid for sid, r in snapshots.items()
                      if r['phase'] != 'pre_coarse'}
    assert len(fine_snapshots) == sum(r['phase'] != 'pre_coarse' for r in snapshots.values())
    checks = 0
    for row in fine:
        if row['phase'] not in ('pre_local_map', 'pre_pose_optimization'):
            continue
        count = by_snapshot[fine_snapshots[(row['frame_id'], row['phase'])]]
        for key, log_key in [('before', 'fine_matches_before'), ('after', 'fine_matches_after'),
                             ('P', 'fine_reject_P'), ('D', 'fine_reject_D'),
                             ('boundary', 'fine_reject_boundary'), ('unknown', 'fine_reject_unknown')]:
            assert count[key] == int(row[log_key]), (row['frame_id'], key, count[key], row[log_key])
            checks += 1
    # Coarse records may include fallback restoration. Do not equate proposed
    # exclusions with actual exclusions when the original algorithm falls back.
    coarse_counts = Counter()
    coarse_snapshots = defaultdict(list)
    for sid, snapshot in snapshots.items():
        if snapshot['phase'] == 'pre_coarse':
            coarse_snapshots[(snapshot['frame_id'], snapshot['branch'])].append(sid)
    for row in coarse:
        coarse_counts['attempts'] += 1
        for name in ['coarse_policy_rejected', 'coarse_policy_applied', 'coarse_fallback']:
            if name in row and row[name]:
                coarse_counts[name] += int(row[name])
        candidates = coarse_snapshots[(row['frame_id'], row['branch'])]
        records = coarse_by_branch[(row['frame_id'], row['branch'])]
        if len(candidates) == len(records) == 1:
            count = by_snapshot[candidates[0]]
            assert count['before'] == int(row['coarse_matches_before'])
            coarse_counts['before_count_checks'] += 1
            if row['skip_reason'] == 'NA':
                assert count['before']-count['after'] == int(row['coarse_policy_rejected'])
                coarse_counts['proposed_exclusion_checks'] += 1
    fields = ['phase', 'region', 'state'] + sorted(set().union(*(r.keys() for r in all_groups.values())))
    with (args.output/'point_funnel.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for key, count in sorted(all_groups.items()):
            writer.writerow(dict(zip(['phase', 'region', 'state'], key), **count))
    if excluded_rows:
        with (args.output/'coarse_excluded_with_validated_pose.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(excluded_rows[0]))
            writer.writeheader()
            writer.writerows(excluded_rows)
    # Inter-frame geometry from actual, unique, same-MapPoint associations.
    # Reject duplicate-ID ambiguity instead of selecting a convenient observation.
    pairs = Counter()
    pair_groups = defaultdict(list)
    with (args.output/'same_id_interframe.csv').open('w', newline='') as stream:
        fields = ['phase', 'frame_id', 'previous_frame_id', 'timestamp', 'dt_s', 'sequence_id', 'map_id',
                  'feature_index', 'map_point_id', 'region', 'state', 'two_pose_reliable',
                  'two_depth_quality_pass', 'two_nonoutlier', 'two_map_not_bad', 'raw_r3d_m']
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        streams = []
        for phase in ('pre_coarse', 'pre_pose_optimization'):
            grouped = defaultdict(list)
            for snapshot in snapshots.values():
                if snapshot['phase'] == phase:
                    grouped[snapshot['frame_id']].append(snapshot)
            # Multiple initial tracking attempts can have different inputs.
            # Exclude ambiguous frame attempts instead of silently picking one.
            ordered = sorted((group[0] for group in grouped.values() if len(group) == 1),
                             key=lambda r: int(r['frame_id']))
            pairs[phase+'_ambiguous_attempt_frames'] = sum(len(g) != 1 for g in grouped.values())
            streams.extend((phase, a, b) for a, b in zip(ordered, ordered[1:]))
        for phase, previous, current in streams:
            if (int(current['frame_id']) != int(previous['frame_id'])+1 or
                    any(current[k] != previous[k] for k in ['sequence_id', 'map_id'])):
                pairs['nonadjacent_or_epoch_breaks'] += 1
                continue
            old = same_id[previous['snapshot_id']]
            new = same_id[current['snapshot_id']]
            def transform(s):
                t = np.eye(4)
                for r in range(3):
                    for c in range(4):
                        t[r, c] = float(s[f't{r}{c}'])
                return t
            pose_current = validated_pose.get(current['frame_id']) if phase == 'pre_coarse' else current
            pose_previous = validated_pose.get(previous['frame_id']) if phase == 'pre_coarse' else previous
            if (not pose_current or not pose_previous or pose_current['has_pose'] != '1'
                    or pose_previous['has_pose'] != '1'):
                pairs['missing_pose_frame_pairs'] += 1
                continue
            relative = transform(pose_current) @ np.linalg.inv(transform(pose_previous))
            for identity in sorted(new.keys() & old.keys(), key=int):
                if len(new[identity]) != 1 or len(old[identity]) != 1:
                    pairs['duplicate_id_pair_excluded'] += 1
                    continue
                a, b = old[identity][0], new[identity][0]
                def project(row, s):
                    z = number(row, 'depth_m')
                    if z is None or z <= 0:
                        return None
                    return np.array([(float(row['u_undist'])-float(s['cx']))*z/float(s['fx']),
                                     (float(row['v_undist'])-float(s['cy']))*z/float(s['fy']), z, 1.])
                pa, pb = project(a, previous), project(b, current)
                if pa is None or pb is None:
                    pairs['invalid_endpoint_depth'] += 1
                    continue
                residual = float(np.linalg.norm((relative @ pa)[:3]-pb[:3]))
                quality = all(r['depth_quality_valid'] == '1' for r in (a, b))
                nonoutlier = all(r['outlier'] == '0' for r in (a, b))
                notbad = all(r['map_bad'] == '0' for r in (a, b))
                reliable = all(s['pose_reliable'] == '1' for s in (pose_previous, pose_current))
                state = b['previous_state'] if phase == 'pre_coarse' else b['current_state']
                pairs['unique_same_id_depth_pairs'] += 1
                if quality and nonoutlier and reliable and notbad:
                    pairs['descriptive_context_pairs'] += 1
                    pair_groups[(phase, b['region'], state)].append(residual)
                writer.writerow(dict(phase=phase, frame_id=current['frame_id'], previous_frame_id=previous['frame_id'],
                    timestamp=current['timestamp'], dt_s=float(current['timestamp'])-float(previous['timestamp']),
                    sequence_id=current['sequence_id'], map_id=current['map_id'], feature_index=b['feature_index'],
                    map_point_id=identity, region=b['region'], state=state,
                    two_pose_reliable=int(reliable), two_depth_quality_pass=int(quality),
                    two_nonoutlier=int(nonoutlier), two_map_not_bad=int(notbad), raw_r3d_m=residual))
    def describe(values):
        return dict(n=len(values), median_m=statistics.median(values),
                    p90_m=float(np.percentile(values, 90))) if values else dict(n=0)
    def serial_groups(groups):
        return [{**dict(zip(['phase', 'region', 'state'], key)), **count,
                 'map_residual': describe(residuals[key])} for key, count in sorted(groups.items())]
    summary = dict(acquired_frames=len(acquisitions), snapshots=len(snapshots),
        phases=dict(Counter(r['phase'] for r in snapshots.values())),
        frame_input_hash_checks=len(snapshots), frame_input_mutations=0,
        fine_log_scalar_checks=checks, coarse_actual_logs=dict(coarse_counts),
        groups=serial_groups(all_groups), same_id_pairs=dict(pairs),
        same_id_residual_groups=[dict(phase=k[0], region=k[1], state=k[2], **describe(v)) for k, v in sorted(pair_groups.items())],
        coarse_excluded_validated_pose_descriptions=len(excluded_rows),
        limitations=['All counts are feature observation/association uses, not independent physical points.',
            'Map residuals are point-to-map consistency; interframe residuals use actual same-ID endpoint measurements.',
            'Small residuals are not motion truth; associations and pose estimates may share fitting bias.',
            'P/D associations removed before matching or coarse filtering cannot be recovered by this diagnostic.',
            'No point-level motion labels exist in this output; no accuracy, static recovery rate or ATE claim.'])
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({k: v for k, v in summary.items() if k not in ['groups', 'same_id_residual_groups']}, indent=2))


if __name__ == '__main__':
    main()
