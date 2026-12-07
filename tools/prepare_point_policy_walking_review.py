#!/usr/bin/env python3
"""Select a few pending-instance contexts without using motion residual values."""
import argparse
import base64
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path

from PIL import Image, ImageDraw
from prepare_point_policy_review import read, stream_rows, digest, bbox


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture', type=Path, required=True)
    p.add_argument('--run', type=Path, required=True)
    p.add_argument('--dataset', type=Path, required=True)
    p.add_argument('--associations', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    snapshots = {r['snapshot_id']: r for r in read(args.capture/'snapshots.csv')
                 if r['phase'] == 'pre_pose_optimization'}
    support = Counter()
    for row in stream_rows(args.capture/'points.csv'):
        if (row['snapshot_id'] in snapshots and row['region'] == 'INTERIOR'
                and row['current_state'] == 'P' and row['has_map_point'] == '1'):
            support[(row['snapshot_id'], row['instance_id'])] += 1
    acquisitions = read(args.capture/'acquisitions.csv')
    start = float(acquisitions[0]['timestamp'])
    end = float(acquisitions[-1]['timestamp'])
    selected = []
    for third in range(3):
        group = [(key, n) for key, n in support.items()
                 if min(2, int(3*(float(snapshots[key[0]]['timestamp'])-start)/(end-start))) == third]
        if group:
            key, n = min(group, key=lambda item: (-item[1], int(snapshots[item[0][0]]['frame_id']), int(item[0][1])))
            selected.append((key, n))
    instances = read(next(args.run.glob('b3_fusion_summary_*.csv')))
    instance_lookup = {(r['frame_id'], r['instance_id']): r for r in instances}
    by_time = defaultdict(list)
    for row in instances:
        by_time[float(row['timestamp'])].append(row)
    associations = {}
    for line in args.associations.read_text().splitlines():
        if line.strip() and not line.startswith('#'):
            parts = line.split()
            associations[float(parts[0])] = parts
    tasks, targets, audit = [], {}, []
    for index, ((sid, instance_id), support_count) in enumerate(selected, 1):
        snapshot = snapshots[sid]
        instance = instance_lookup[(snapshot['frame_id'], instance_id)]
        timestamp = float(snapshot['timestamp'])
        sample_id = f'W{index:02d}'
        image_path = args.dataset/associations[timestamp][1]
        image = image_path.read_bytes()
        task = dict(task_id=f'{sample_id}_f{snapshot["frame_id"]}', sample_id=sample_id,
                    sequence='fr3_walking_xyz', frame_id=int(snapshot['frame_id']), timestamp=timestamp,
                    instance_id=int(instance_id), snapshot_id=int(sid), phase=snapshot['phase'],
                    rgb_sha256=hashlib.sha256(image).hexdigest(),
                    rgb='data:image/png;base64,'+base64.b64encode(image).decode(),
                    bbox=list(bbox(instance)[1:]), points=[])
        tasks.append(task)
        targets[(sid, instance_id)] = task
        context = [(t, fields) for t, fields in sorted(associations.items()) if timestamp-1.25 <= t <= timestamp+1.25]
        images, durations = [], []
        for k, (t, fields) in enumerate(context):
            rgb = Image.open(args.dataset/fields[1]).convert('RGB')
            draw = ImageDraw.Draw(rgb)
            matches = [r for r in by_time[t] if r['track_id'] == instance['track_id']]
            if len(matches) == 1:
                x, y, w, h = bbox(matches[0])[1:]
                draw.rectangle((x, y, x+w, y+h), outline='#ffe02b', width=3)
            draw.rectangle((0, 0, 380, 25), fill='black')
            draw.text((7, 6), f'{sample_id}  {t:.6f}', fill='white')
            images.append(rgb)
            durations.append(max(10, round(1000*(context[k+1][0]-t))) if k+1 < len(context) else 40)
        images[0].save(args.output/(sample_id+'.gif'), save_all=True, append_images=images[1:],
                       duration=durations, loop=0)
        audit.append(dict(sample_id=sample_id, frame_id=task['frame_id'], instance_id=int(instance_id),
                          pending_associated_count=support_count, context_frames=len(images),
                          criterion='Within each equal timestamp third, maximum pending-interior association count; tie earliest frame then instance. No residual ranking.'))
    for row in stream_rows(args.capture/'points.csv'):
        key = (row['snapshot_id'], row['instance_id'])
        if key in targets:
            targets[key]['points'].append(dict(feature_index=int(row['feature_index']), x=float(row['u']), y=float(row['v'])))
    assert tasks and all(t['points'] for t in tasks)
    packet = dict(version=1, run_identity=dict(run=str(args.run.resolve()),
        run_manifest_sha256=digest(args.run/'run_manifest.json'), capture_snapshots_sha256=digest(args.capture/'snapshots.csv'),
        capture_points_sha256=digest(args.capture/'points.csv')), tasks=tasks,
        selection='One target frame per temporal third by available association count; no residual ranking.',
        labels='Explicit per-frame human regions only; no inherited instance motion truth.')
    (args.output/'packet.json').write_text(json.dumps(packet, ensure_ascii=False))
    (args.output.parent/'walking_review_selection_private.json').write_text(json.dumps(audit, indent=2))
    template = Path(__file__).with_name('point_policy_review.html').read_text()
    (args.output/'index.html').write_text(template.replace('/*PACKET_DATA*/null', json.dumps(packet, ensure_ascii=False).replace('</', '<\\/')))
    print(json.dumps(dict(tasks=len(tasks), clips=len(tasks))))


if __name__ == '__main__':
    main()
