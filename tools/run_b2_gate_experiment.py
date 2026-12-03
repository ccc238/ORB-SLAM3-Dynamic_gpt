#!/usr/bin/env python3
"""Collect per-point evidence or run an explicit B2 moving-gate ablation."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SEQUENCES = ('sitting_static', 'sitting_xyz', 'walking_static', 'walking_xyz')


def patch(text, changes):
    for key, value in changes.items():
        pattern = '^' + re.escape(key) + ':.*$'
        if re.search(pattern, text, re.M):
            text = re.sub(pattern, key + ': ' + str(value), text, flags=re.M)
        else:
            text += '\n' + key + ': ' + str(value) + '\n'
    return text


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--reference', required=True, type=Path)
    p.add_argument('--build-dir', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--variant', choices=('baseline', 'no_high_ratio'), required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    runtime = {str(path.resolve()): hashlib.sha256(path.read_bytes()).hexdigest() for path in
               (args.build_dir / 'bin/ablation_sequence', args.build_dir / 'lib/libORB_SLAM3.so')}
    manifest = {'variant': args.variant, 'runtime_sha256': runtime, 'runs': [],
                'scope': 'four first-180-frame development sequences; B4 phase-one fix enabled; '
                         'raw/normalized median thresholds and static rule preserved'}
    for seq in SEQUENCES:
        original = args.reference / (seq + '_run')
        source = json.loads((original / 'run_manifest.json').read_text())
        text = patch((original / 'effective_config.yaml').read_text(), {
            'B2.Debug.SaveFeatureCsv': 1, 'B2.Debug.SaveSummaryCsv': 1,
            'B2.Geometry.HighResidualNormThreshold': 3.5,
            'B2.Geometry.UseHighRatioMovingGate': int(args.variant == 'baseline'),
            'B4.RevokeStaticOnAmbiguous': 1})
        config = args.output / (seq + '.yaml'); config.write_text(text)
        command = [sys.executable, str(ROOT / 'tools/run_ablation.py'), '--mode', 'rgbd',
                   '--config', str(config.resolve()), '--build-dir', str(args.build_dir.resolve()),
                   '--sequence', source['command'][4], '--associations', source['command'][5],
                   '--output', str((args.output / (seq + '_run')).resolve()),
                   '--max-frames', '180', '--no-pace', '--timeout', '1200']
        print('START', args.variant, seq, flush=True)
        with (args.output / (seq + '_launcher.log')).open('w') as stream:
            result = subprocess.run(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
        manifest['runs'].append({'sequence': seq, 'command': command, 'exit_code': result.returncode})
        (args.output / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        print('DONE', args.variant, seq, result.returncode, flush=True)
        if result.returncode:
            raise RuntimeError('sequence failed; inspect launcher/run logs')
    for path, digest in runtime.items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != digest:
            raise RuntimeError('runtime changed during collection')


if __name__ == '__main__':
    main()
