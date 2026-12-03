#!/usr/bin/env python3
"""Run the unified OpenCV YAML without extra command-line dataset arguments."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]


def run_settings(config):
    # Run.* intentionally accepts only JSON-quoted strings and integers, both
    # valid OpenCV YAML scalars. Algorithm keys remain owned by the C++ reader.
    settings = {}
    for number, line in enumerate(config.read_text().splitlines(), 1):
        if not line.startswith('Run.'):
            continue
        key, separator, value = line.partition(':')
        if not separator or key in settings:
            raise ValueError(f'Invalid or duplicate Run key on line {number}: {key}')
        try:
            settings[key] = json.loads(value.strip())
        except ValueError as error:
            raise ValueError(f'{key}: use a double-quoted string or integer; '
                             'put comments on separate lines') from error
    expected = {
        'Run.Mode': str, 'Run.BuildDir': str, 'Run.Sequence': str,
        'Run.Associations': str, 'Run.OutputRoot': str,
        'Run.MaxFrames': int, 'Run.Viewer': int, 'Run.Pace': int,
        'Run.TimeoutSeconds': int,
    }
    if settings.keys() != expected.keys():
        raise ValueError(f'Missing Run keys: {sorted(expected.keys() - settings.keys())}; '
                         f'unknown keys: {sorted(settings.keys() - expected.keys())}')
    for key, kind in expected.items():
        if type(settings[key]) is not kind or (kind is str and not settings[key]):
            raise ValueError(f'{key} must be a nonempty string or an integer as documented')
    if settings['Run.Mode'] not in ('rgbd', 'stereo'):
        raise ValueError('Run.Mode must be "rgbd" or "stereo"')
    if settings['Run.MaxFrames'] < 0 or settings['Run.TimeoutSeconds'] <= 0:
        raise ValueError('Run.MaxFrames must be >= 0 and Run.TimeoutSeconds must be > 0')
    if any(settings[key] not in (0, 1) for key in ('Run.Viewer', 'Run.Pace')):
        raise ValueError('Run.Viewer and Run.Pace must be 0 or 1')
    return settings


def repo_path(value):
    path = Path(value).expanduser()
    return (path if path.is_absolute() else ROOT / path).resolve()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path)
    parser.add_argument('--dry-run', action='store_true', help='validate paths and print command')
    args = parser.parse_args()
    try:
        config = args.config.resolve(strict=True)
        settings = run_settings(config)
        build = repo_path(settings['Run.BuildDir'])
        sequence = repo_path(settings['Run.Sequence'])
        association = repo_path(settings['Run.Associations'])
        for path in (build/'bin/ablation_sequence', build/'lib/libORB_SLAM3.so',
                     ROOT/'Vocabulary/ORBvoc.txt', association):
            if not path.is_file():
                raise ValueError(f'Missing file: {path}')
        if not sequence.is_dir():
            raise ValueError(f'Missing dataset: {sequence}')
        stamp = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
        output = repo_path(settings['Run.OutputRoot']) / f'{config.stem}_{stamp}'
        command = [sys.executable, str(ROOT/'tools/run_ablation.py'),
                   '--mode', settings['Run.Mode'], '--config', str(config),
                   '--build-dir', str(build), '--sequence', str(sequence),
                   '--associations', str(association), '--output', str(output),
                   '--max-frames', str(settings['Run.MaxFrames']),
                   '--timeout', str(settings['Run.TimeoutSeconds'])]
        if settings['Run.Viewer']:
            command.append('--viewer')
        if not settings['Run.Pace']:
            command.append('--no-pace')
        if args.dry_run:
            import shlex
            print(shlex.join(command))
            return 0
        return subprocess.call(command, cwd=ROOT)
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    sys.exit(main())
