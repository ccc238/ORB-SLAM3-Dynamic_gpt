#!/usr/bin/env python3
"""Create a small human review of P-point candidates; never prefill motion truth."""
import argparse
import base64
from collections import defaultdict
import hashlib
import io
import json
from pathlib import Path

from PIL import Image, ImageDraw
from prepare_point_policy_review import stream_rows, read, digest, bbox


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--profile', type=Path, required=True)
    p.add_argument('--dataset', type=Path, required=True)
    p.add_argument('--associations', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    candidates = read(args.profile/'full_walking/review_candidates.csv')
    assert candidates, 'No candidate to annotate'
    run = args.source/'full_walking_run'
    capture = args.source/'full_walking_capture'
    instance_rows = read(next(run.glob('b3_fusion_summary_*.csv')))
    instances = {(int(r['frame_id']), int(r['instance_id'])): r for r in instance_rows}
    by_time = defaultdict(list)
    for r in instance_rows: by_time[float(r['timestamp'])].append(r)
    snapshots = {int(r['frame_id']): r for r in read(capture/'snapshots.csv') if r['phase'] == 'pre_pose_optimization'}
    associations = {}
    for line in args.associations.read_text().splitlines():
        if line.strip() and not line.startswith('#'):
            fields = line.split();associations[float(fields[0])] = fields
    # Group nearby candidate frames of one current-run track into one clip.
    groups = defaultdict(list)
    for r in candidates: groups[int(r['track_id'])].append(r)
    ids = {int(r['map_point_id']) for r in candidates}
    observations = defaultdict(list)
    for r in stream_rows(capture/'points.csv'):
        if r['phase'] == 'pre_pose_optimization' and r['map_point_id'] and int(r['map_point_id']) in ids:
            observations[(int(r['frame_id']), int(r['map_point_id']))].append(r)
    tasks = []
    for index, (track, values) in enumerate(sorted(groups.items()), 1):
        sid = f'P{index:02d}'
        times = [float(r['timestamp']) for r in values]
        center = .5*(min(times)+max(times))
        context = [(t, fields) for t, fields in sorted(associations.items()) if center-1.25 <= t <= center+1.25]
        images, durations = [], []
        for k, (t, fields) in enumerate(context):
            image = Image.open(args.dataset/fields[1]).convert('RGB')
            draw = ImageDraw.Draw(image)
            targets = [r for r in by_time[t] if int(r['track_id']) == track]
            if len(targets) == 1:
                target = targets[0];x, y, w, h = bbox(target)[1:]
                draw.rectangle((x, y, x+w, y+h), outline='yellow', width=3)
                for identity in ids:
                    points = observations.get((int(target['frame_id']), identity), [])
                    if len(points) == 1 and int(points[0]['track_id']) == track:
                        u, v = float(points[0]['u']), float(points[0]['v'])
                        draw.ellipse((u-5, v-5, u+5, v+5), outline='white', width=2)
            draw.rectangle((0, 0, 420, 25), fill='black');draw.text((6, 6), f'{sid}  {t:.6f}', fill='white')
            images.append(image)
            durations.append(max(10, round(1000*(context[k+1][0]-t))) if k+1 < len(context) else 40)
        images[0].save(args.output/(sid+'.gif'), save_all=True, append_images=images[1:], duration=durations, loop=0)
        grouped = defaultdict(list)
        for row in values: grouped[(int(row['frame_id']), int(row['instance_id']))].append(row)
        for (frame, instance_id), points in sorted(grouped.items()):
            instance = instances[(frame, instance_id)]
            timestamp = float(instance['timestamp']);path = args.dataset/associations[timestamp][1];raw = path.read_bytes()
            task = dict(task_id=f'{sid}_f{frame}', sample_id=sid, sequence='fr3_walking_xyz', frame_id=frame,
                timestamp=timestamp, instance_id=instance_id, snapshot_id=int(snapshots[frame]['snapshot_id']),
                phase='pre_pose_optimization', rgb_sha256=hashlib.sha256(raw).hexdigest(),
                rgb='data:image/png;base64,'+base64.b64encode(raw).decode(), bbox=list(bbox(instance)[1:]),
                points=[dict(feature_index=int(r['feature_index']), x=float(r['u']), y=float(r['v'])) for r in points])
            tasks.append(task)
            image = Image.open(io.BytesIO(raw)).convert('RGB');draw = ImageDraw.Draw(image)
            x, y, w, h = task['bbox'];draw.rectangle((x, y, x+w, y+h), outline='yellow', width=3)
            for point in task['points']:
                u, v = point['x'], point['y'];draw.ellipse((u-5, v-5, u+5, v+5), outline='white', width=2)
            image.save(args.output/(task['task_id']+'.png'))
            for point in task['points']:
                u, v = point['x'], point['y']
                image.crop((int(u)-80, int(v)-80, int(u)+80, int(v)+80)).resize((480, 480)).save(args.output/(task['task_id']+'_zoom.png'))
    identity = dict(run=str(run.resolve()), run_manifest_sha256=digest(run/'run_manifest.json'),
        capture_snapshots_sha256=digest(capture/'snapshots.csv'), capture_points_sha256=digest(capture/'points.csv'))
    packet = dict(version=1, run_identity=identity, packet_id=digest(args.profile/'full_walking/review_candidates.csv'),
        tasks=tasks, export_filename='pending_point_labels.json',
        labels='Only displayed point observations in explicit human regions. No static label is prefilled.',
        selection='All observations in the predeclared evidence-based review-candidate subset; not a random sample of all P points.')
    (args.output/'packet.json').write_text(json.dumps(packet, ensure_ascii=False))
    template = Path(__file__).with_name('point_policy_review.html').read_text()
    (args.output/'index.html').write_text(template.replace('/*PACKET_DATA*/null', json.dumps(packet, ensure_ascii=False).replace('</', '<\\/')))
    (args.output/'instructions.txt').write_text('本包只有两个静态帧中的同一个待确认点。先看 P01.gif，白色圆圈表示该地图ID在当前帧有唯一实际关联时的位置，不是人工真值。\n在页面确认目标后，圈住白点所在的小区域，标静止/运动/无法确认。不要因为它残差小或本包被选出就判断静止；不能确认时请选择无法确认。\n标签只属于显示的帧。导出文件名 pending_point_labels.json，不覆盖之前的 point_region_labels.json。\n')
    print(json.dumps(dict(tasks=len(tasks), point_observations=sum(len(t['points']) for t in tasks), clips=len(groups))))


if __name__ == '__main__':
    main()
