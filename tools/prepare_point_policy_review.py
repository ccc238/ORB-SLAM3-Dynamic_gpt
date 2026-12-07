#!/usr/bin/env python3
"""Prepare a blind, local region-labeling packet for captured main ORB points."""
import argparse
import base64
import csv
import hashlib
import json
from pathlib import Path
import shutil


def read(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def stream_rows(path):
    with path.open(newline='') as stream:
        yield from csv.DictReader(stream)


def digest(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            value.update(block)
    return value.hexdigest()


def bbox(row):
    return tuple(int(row[k]) for k in ('class_id', 'bbox_x', 'bbox_y', 'bbox_width', 'bbox_height'))


def box_iou(a, b):
    _, x, y, w, h = bbox(a)
    _, u, v, s, t = bbox(b)
    overlap = max(0, min(x+w, u+s)-max(x, u))*max(0, min(y+h, v+t)-max(y, v))
    return overlap/(w*h+s*t-overlap) if w*h+s*t-overlap else 0.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, required=True)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--associations', type=Path, required=True)
    parser.add_argument('--old-support', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--samples', nargs='+', help='Explicit previously labelled clip IDs to review')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    tasks = []
    original = args.old_support/'analysis/human_review'
    clips = read(original/'labels_to_fill.csv')
    if args.samples:
        assert set(args.samples) <= {r['sample_id'] for r in clips}
        clips = [r for r in clips if r['sample_id'] in args.samples]
    selection = {r['sample_id']: r for r in read(args.old_support/'analysis/sample_selection_private.csv')}
    old_instances = {(float(r['timestamp']), r['instance_id']): r
                     for r in read(next((args.old_support/'shadow_full').glob('b3_fusion_summary_*.csv')))}
    new_instances = read(next(args.run.glob('b3_fusion_summary_*.csv')))
    by_time = {}
    for r in new_instances:
        by_time.setdefault(float(r['timestamp']), []).append(r)
    associations = {}
    for line in args.associations.read_text().splitlines():
        if line.strip() and not line.startswith('#'):
            fields = line.split()
            associations[float(fields[0])] = fields
    snapshots = read(args.capture/'snapshots.csv')
    # First available capture for each frame: original ORB indices are preserved
    # by all existing policy passes. No residual or decision based selection.
    by_frame = {}
    for r in snapshots:
        by_frame.setdefault(int(r['frame_id']), r)
    identity_audit = []
    targets = {}
    for clip in clips:
        sid = clip['sample_id']
        chosen = selection[sid]
        center = float(chosen['center_timestamp'])
        old_track = chosen['track_id']
        window = []
        for (timestamp, _), old in old_instances.items():
            if old['track_id'] != old_track or not (float(clip['start_timestamp']) <= timestamp <= float(clip['end_timestamp'])):
                continue
            # Track IDs and labels are never transferred between runs. A box
            # overlap proposes the visual target; the annotator must confirm it.
            ranked = sorted(((box_iou(old, r), r) for r in by_time.get(timestamp, [])
                             if r['class_id'] == old['class_id']), key=lambda x: -x[0])
            best = ranked[0][0] if ranked else 0.
            second = ranked[1][0] if len(ranked) > 1 else 0.
            matches = [ranked[0][1]] if best >= .8 and best-second >= .3 else []
            identity_audit.append(dict(sample_id=sid, timestamp=timestamp, old_instance_id=old['instance_id'],
                                       proposed_target_count=len(matches), best_box_iou=best,
                                       box_iou_margin=best-second, requires_human_confirmation=True))
            if len(matches) != 1:
                continue
            new = matches[0]
            frame = int(new['frame_id'])
            if frame in by_frame:
                window.append((timestamp, frame, new))
        if not window:
            continue
        selected = {}
        for target in (center-.5, center, center+.5):
            item = min(window, key=lambda x: (abs(x[0]-target), x[1]))
            selected[item[1]] = item
        shutil.copy2(original/(sid+'.gif'), args.output/(sid+'.gif'))
        for timestamp, frame, instance in sorted(selected.values()):
            snapshot = by_frame[frame]
            fields = associations[timestamp]
            image = args.dataset/fields[1]
            image_bytes = image.read_bytes()
            task_id = f'{sid}_f{frame}'
            task = dict(task_id=task_id, sample_id=sid, sequence='fr3_sitting_static',
                        frame_id=frame, timestamp=timestamp, instance_id=int(instance['instance_id']),
                        snapshot_id=int(snapshot['snapshot_id']), phase=snapshot['phase'],
                        rgb_sha256=hashlib.sha256(image_bytes).hexdigest(),
                        rgb='data:image/png;base64,'+base64.b64encode(image_bytes).decode(),
                        bbox=list(bbox(instance)[1:]), points=[])
            tasks.append(task)
            targets[(snapshot['snapshot_id'], instance['instance_id'])] = task
    for row in stream_rows(args.capture/'points.csv'):
        key = (row['snapshot_id'], row['instance_id'])
        if key in targets:
            # No motion scores, associations, quality, policy or state is exposed
            # to the annotator. All target features use the same neutral marker.
            targets[key]['points'].append(dict(feature_index=int(row['feature_index']),
                                              x=float(row['u']), y=float(row['v'])))
    assert tasks and all(t['points'] for t in tasks)
    run_identity = dict(run=str(args.run.resolve()),
                        run_manifest_sha256=hashlib.sha256((args.run/'run_manifest.json').read_bytes()).hexdigest(),
                        capture_snapshots_sha256=digest(args.capture/'snapshots.csv'),
                        capture_points_sha256=digest(args.capture/'points.csv'))
    packet = dict(version=1, run_identity=run_identity, tasks=tasks,
                  selection='Three timestamps closest to original clip center minus 0.5s, center, plus 0.5s; no score/state ranking.',
                  labels='STATIC/MOVING/UNKNOWN regions within displayed target; only explicitly drawn regions label points.')
    (args.output/'packet.json').write_text(json.dumps(packet, ensure_ascii=False))
    (args.output/'identity_audit.json').write_text(json.dumps(identity_audit, indent=2))
    template = Path(__file__).with_name('point_policy_review.html').read_text()
    (args.output/'index.html').write_text(template.replace('/*PACKET_DATA*/null', json.dumps(packet, ensure_ascii=False).replace('</', '<\\/')))
    (args.output/'instructions.txt').write_text(
        '先观看每段 GIF 的时间上下文，再标注黄色目标框内的区域。白点只表示实际主 ORB 点。\n'
        '选择“静止”“运动”“无法确认”，点击画多边形，双击或点击“完成区域”闭合。\n'
        '只标明确区域；遮挡、边缘、深度不可见不能从单帧猜测运动。未画区域保持未标注。\n'
        '不同类别重叠区域导出为 UNKNOWN。标注只对应当前帧，不跨帧或整个人传播。\n'
        '完成后点击“导出标注”，保存 point_region_labels.json；本地页面会自动保存草稿。\n'
        '现有整人局部动作描述只用于选片，不自动生成任何点级真值。\n')
    print(json.dumps(dict(tasks=len(tasks), clips=len({t['sample_id'] for t in tasks}),
                          identity_checks=len(identity_audit),
                          unmatched_identity_rows=sum(r['proposed_target_count'] != 1 for r in identity_audit)), indent=2))


if __name__ == '__main__':
    main()
