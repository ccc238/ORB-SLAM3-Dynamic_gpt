#!/usr/bin/env python3
"""Schema/integration and identity/denominator regression checks."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
from summarize_stage1_diagnostics import read, summarize, write


def main(binary):
    with tempfile.TemporaryDirectory(prefix='stage1_check_') as tmp:
        root = Path(tmp)
        source = root / 'capture'
        source.mkdir()
        disabled = dict(os.environ)
        disabled.pop('ORB_STAGE1_DIAGNOSTIC_DIR', None)
        subprocess.run([str(binary.resolve())], env=disabled, check=True)
        assert not list(source.iterdir())
        env = dict(os.environ, ORB_STAGE1_DIAGNOSTIC_DIR=str(source))
        subprocess.run([str(binary.resolve())], env=env, check=True)
        result = summarize(source, root / 'summary')
        assert result['actual_added_optimizer_observations'] == 0
        assert result['added_inlier_survival_rate'] is None
        assert result['zero_added_moving_status'] == 'NOT_EVALUATED'
        assert len(read(root / 'summary' / 'p_class_summary.csv')) == 4
        assert read(source / 'stage1_frames.csv')[0]['ground_truth_status'] == 'NOT_EVALUATED'
        repeated = subprocess.run([str(binary.resolve())], env=env, capture_output=True)
        assert repeated.returncode != 0
        # Synthetic additions: changed identity, outlier and missing result
        # must all count as non-survivors under the original input denominator.
        features = read(source / 'stage1_features.csv')
        pre = [r for r in features if r['stage'] == 'pre_policy']
        assert [r['raw_mask_inside'] for r in pre] == ['1', '1', '0', '0']
        assert [r['expanded_mask_excluded'] for r in pre] == ['1', '1', '1', '0']
        assert [r['mask_boundary_band'] for r in pre] == ['0', '1', '1', '0']
        for r in features:
            r.update(map_point_id=str(100 + int(r['feature_index'])), map_observations='2',
                     optimizer_eligible='1', shadow_candidate='1')
            if r['stage'] == 'optimizer_result' and r['feature_index'] == '1':
                r['map_point_id'] = '999'
            if r['stage'] == 'optimizer_result' and r['feature_index'] == '2':
                r['outlier'] = '1'
        features = [r for r in features if not (r['stage'] == 'optimizer_result' and r['feature_index'] == '3')]
        synthetic = root / 'synthetic'
        synthetic.mkdir()
        for name in ('stage1_instances.csv', 'stage1_frames.csv'):
            (synthetic / name).write_bytes((source / name).read_bytes())
        write(synthetic / 'stage1_features.csv', list(features[0]), features)
        labels = read(root / 'summary' / 'point_labels_template.csv')
        for r in labels:
            r.update(map_point_id=str(100 + int(r['feature_index'])), motion_truth='MOVING',
                     local_motion_label='LOCAL_MOVING', label_source='synthetic-test-only')
        write(root / 'labels.csv', list(labels[0]), labels)
        result = summarize(synthetic, root / 'labeled', root / 'labels.csv')
        assert result['actual_added_optimizer_observations'] == 4
        assert result['actual_added_inliers'] == 1
        assert result['added_inlier_survival_rate'] == 0.25
        assert result['zero_added_moving_status'] == 'FAIL'
        assert result['added_labeled_moving_at_input'] == 4
        assert result['added_labeled_moving_inliers'] == 1
        for row in labels:
            row['motion_truth'] = 'STATIC'
        write(root / 'static_labels.csv', list(labels[0]), labels)
        result = summarize(synthetic, root / 'static_labeled', root / 'static_labels.csv')
        assert result['zero_added_moving_status'] == 'PASS_ON_FINITE_LABELS'
        assert result['motion_label_coverage'] == 1
        result = summarize(synthetic, root / 'unknown')
        assert result['added_motion_unknown'] == 4
        assert result['zero_added_moving_status'] == 'NOT_EVALUATED'
        print('Stage1 CSV schema, identities, labels, empty denominators and survival checks passed')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    main(parser.parse_args().binary)
