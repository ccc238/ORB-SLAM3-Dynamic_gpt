#!/usr/bin/env python3
"""Rerun archived instance-state inputs with only B4 ambiguity revocation enabled."""
import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def load(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--build-dir', type=Path, default=ROOT / 'build_static_quality')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    summary = {'scope': 'single end-to-end rerun per sequence; no transferred reference labels', 'runs': []}
    summary['runtime_sha256'] = {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in
        (args.build_dir / 'bin/ablation_sequence', args.build_dir / 'lib/libORB_SLAM3.so')}
    for sequence in ('sitting_static', 'sitting_xyz', 'walking_static', 'walking_xyz'):
        original = args.experiment / (sequence + '_run')
        manifest = json.loads((original / 'run_manifest.json').read_text())
        config = args.output / (sequence + '.yaml')
        text = (original / 'effective_config.yaml').read_text()
        if any(line.startswith('B4.RevokeStaticOnAmbiguous:') for line in text.splitlines()):
            raise ValueError('expected an archived baseline without ambiguity revocation')
        config.write_text(text + '\nB4.RevokeStaticOnAmbiguous: 1\n')
        output = args.output / (sequence + '_run')
        command = [sys.executable, str(ROOT / 'tools/run_ablation.py'), '--mode', 'rgbd',
                   '--config', str(config.resolve()), '--build-dir', str(args.build_dir.resolve()),
                   '--sequence', manifest['command'][4], '--associations', manifest['command'][5],
                   '--output', str(output.resolve()), '--max-frames', '180', '--no-pace', '--timeout', '1200']
        print('START', sequence, flush=True)
        with (args.output / (sequence + '_launcher.log')).open('w') as stream:
            result = subprocess.run(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
        if result.returncode:
            raise RuntimeError(f'{sequence}: exit {result.returncode}, see {output / "run.log"}')
        comparison = {'sequence': sequence, 'command': command, 'exit_code': result.returncode}
        for name, folder in [('original', original), ('revised', output)]:
            timing = load(folder / 'frame_timing.csv')
            b4 = [row for row in load(next(folder.glob('b4_state_summary*.csv')))
                  if int(row['instance_id']) >= 0]
            comparison[name] = {
                'frames': len(timing),
                'tracking_states': dict(collections.Counter(row['state'] for row in timing)),
                'camera_poses': sum(bool(line.strip()) and not line.startswith('#') for line in
                                    (folder / 'CameraTrajectory.txt').read_text().splitlines()),
                'instance_outputs': len(b4),
                'b4_states': dict(collections.Counter(row['current_state'] for row in b4)),
                'ambiguous_static': sum(row['b3_reason'] == 'AMBIGUOUS_GEOMETRIC_EVIDENCE' and
                                        row['current_state'] == 'S' for row in b4),
                'ambiguous_revocations': sum(row['transition_reason'] == 'S_TO_P_AMBIGUOUS' for row in b4),
            }
        summary['runs'].append(comparison)
        (args.output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
        print('DONE', sequence, json.dumps(comparison['revised']), flush=True)
    current = {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in
        (args.build_dir / 'bin/ablation_sequence', args.build_dir / 'lib/libORB_SLAM3.so')}
    if current != summary['runtime_sha256']:
        raise RuntimeError('runtime changed during sequence validation')


if __name__ == '__main__':
    main()
