#!/usr/bin/env python3
"""Run production helper/CSV integration tests with isolated synthetic inputs."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
from summarize_stage1_diagnostics import read, write
from summarize_stage2_diagnostics import audit
from prepare_stage2_configs import prepare


def main(binary):
    with tempfile.TemporaryDirectory(prefix='stage2_test_') as temp:
        root=Path(temp)
        capture=root/'capture';capture.mkdir()
        env=dict(os.environ,ORB_STAGE1_DIAGNOSTIC_DIR=str(capture))
        subprocess.run([str(binary.resolve())],env=env,check=True)
        frames=read(capture/'stage2_frames.csv');pairs=read(capture/'stage2_background_pairs.csv')
        assert len(frames)==1 and frames[0]['reference_count']=='60'
        assert len(pairs)==60 and len({r['map_point_id'] for r in pairs})==60
        assert all(float(r['residual_m'])==0 for r in pairs)
        metrics=audit(capture,root/'summary',control=capture)
        assert metrics['stage1_control_metrics']['experiment_mode']=='STAGE2_UPSTREAM_SUPPORT'
        assert metrics['reference_reason_frames']=={'STABLE':1}
        assert metrics['longest_weak_frames']==0
        assert metrics['retry_zero_new_moving_status']=='NOT_EVALUATED'
        assert metrics['control_comparison']['shared_timestamp_frames']==2
        assert metrics['coarse_retry_unique_inputs']==1
        assert metrics['retry_optimizer_inputs']==1
        assert metrics['retry_final_inliers']==1
        assert metrics['coarse_measurement_missing_frames']==1
        labels=read(root/'summary'/'stage2_labels_template.csv')
        assert len(labels)==1
        labels[0].update(motion_truth='MOVING',local_motion_label='LOCAL_MOVING',label_source='synthetic-safety-check')
        write(root/'labels.csv',list(labels[0]),labels)
        labeled=audit(capture,root/'labeled',labels=root/'labels.csv')
        assert labeled['retry_zero_new_moving_status']=='FAIL'
        assert labeled['retry_labeled_moving_inputs']==1
        assert labeled['coarse_retry_labeled_moving_inliers']==1
        baseline=root/'baseline.yaml'
        baseline.write_text('%YAML:1.0\nB4.StaticEnterCount: 6\nB2.Geometry.Decision.MinBackgroundSamples: 50\n')
        before=baseline.read_bytes()
        manifest=prepare(baseline,root/'configs')
        assert baseline.read_bytes()==before
        assert len(manifest['runs'])==8
        assert manifest['runs']['depth_recovery']['switches']==['DepthRecovery','ReferenceGuard']
        for row in manifest['runs'].values():
            text=(root/'configs'/row['file']).read_text()
            assert 'B4.StaticEnterCount: 6' in text
            assert 'B2.Geometry.Decision.MinBackgroundSamples: 50' in text
        print('PASS Stage2 CSV identities/residual vectors, Stage1 mode reuse, weak denominators and independent configs')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('binary',type=Path)
    main(p.parse_args().binary)
