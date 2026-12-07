#!/usr/bin/env python3
"""Copy a frozen baseline into explicit, independent Stage2 ablations."""
import argparse
import hashlib
import json
from pathlib import Path
import re


def prepare(baseline, output):
    text = baseline.read_text()
    if re.search(r'^\s*Stage2\.', text, re.M):
        raise ValueError('Baseline already has Stage2 keys; choose the frozen input YAML')
    output.mkdir(parents=True, exist_ok=False)
    switches = ['BackgroundRetry', 'CoarseMapSupport', 'DepthRecovery', 'ReferenceGuard', 'PairGuard']
    runs = {'off': set(), 'record_only': set(), 'retry': {'BackgroundRetry'}, 'map_support': {'CoarseMapSupport'},
            'reference_guard': {'ReferenceGuard'}, 'pair_guard': {'PairGuard'},
            'depth_recovery': {'DepthRecovery', 'ReferenceGuard'}, 'combined': set(switches)}
    manifest = {'baseline_path': str(baseline.resolve()), 'baseline_sha256': hashlib.sha256(baseline.read_bytes()).hexdigest(), 'runs': {}}
    for name, on in runs.items():
        suffix = '\n# Stage2 ablation; original baseline content above is preserved.\n'
        suffix += f'Stage2.Record: {int(name != "off")}\n'
        suffix += ''.join(f'Stage2.{key}.Enable: {int(key in on)}\n' for key in switches)
        data = text.rstrip() + '\n' + suffix
        path = output / (name + '.yaml')
        path.write_text(data)
        manifest['runs'][name] = dict(file=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(), switches=sorted(on))
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    prepare(args.baseline, args.output)
