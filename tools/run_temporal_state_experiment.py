#!/usr/bin/env python3
"""Collect a full real sequence for temporal-state analysis, without core edits."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from run_instance_state_experiment import ROOT, patch, inputs, digest

def capture_controls(out):
    manifest=json.loads((out/'manifest.json').read_text())
    assert manifest['core_and_runtime_unchanged']
    for path,value in manifest['hashes_after'].items():
        assert digest(path)==value,'Runtime/source changed again: '+path
    manifest['controls']=[]
    for seq in ('sitting_static','sitting_xyz'):
        ds,assoc,_=inputs(seq);cfg=out/(seq+'.yaml')
        cfg.write_text(patch((out/'walking_static.yaml').read_text(),{'Run.Sequence':json.dumps(str(ds)),
            'Run.Associations':json.dumps(str(assoc)),'Run.MaxFrames':180}))
        cmd=[sys.executable,str(ROOT/'tools/run_ablation.py'),'--mode','rgbd','--config',str(cfg),
            '--build-dir',str(ROOT/'build_static_quality'),'--sequence',str(ds),'--associations',str(assoc),
            '--output',str(out/(seq+'_run')),'--max-frames','180','--no-pace','--timeout','1200']
        record={'sequence':seq,'command':cmd};manifest['controls'].append(record)
        print('START control',seq,flush=True)
        with (out/(seq+'_launcher.log')).open('w') as f:r=subprocess.run(cmd,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT)
        record['exit_code']=r.returncode
        (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
        print('DONE control',seq,r.returncode,flush=True)
        if r.returncode:raise RuntimeError(str(out/(seq+'_launcher.log')))
    manifest['control_hashes_after']={p:digest(p) for p in manifest['hashes_after']}
    assert manifest['control_hashes_after']==manifest['hashes_after']
    (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))

def main():
    if len(sys.argv)==3 and sys.argv[1]=='--controls-only':
        capture_controls(Path(sys.argv[2]).resolve());return
    out=ROOT/'results'/('temporal_state_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    out.mkdir(exist_ok=False)
    (ROOT/'results/temporal_state_latest.txt').write_text(str(out)+'\n')
    old=Path((ROOT/'results/instance_state_latest.txt').read_text().strip())
    paths=['configs/unified_rgbd.yaml','src/B4TemporalStateMachine.cc','src/B2MotionEvidence.cc','src/Tracking.cc',
        'build_static_quality/bin/ablation_sequence','build_static_quality/lib/libORB_SLAM3.so',
        '/home/aaa/models/yolo/yolo11s-seg.onnx']
    hashes={str((ROOT/p).resolve()):digest(ROOT/p) for p in paths}
    manifest=dict(created_at=datetime.now().astimezone().isoformat(),
        branch=subprocess.check_output(['git','branch','--show-current'],cwd=ROOT,text=True).strip(),
        commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        hashes_before=hashes,reused_instance_experiment=str(old),runs=[])
    ds,assoc,rows=inputs('walking_static')
    cfg=out/'walking_static.yaml'
    cfg.write_text(patch((ROOT/'configs/unified_rgbd.yaml').read_text(),{'Camera.RGB':0,
        'Run.Sequence':json.dumps(str(ds)),'Run.Associations':json.dumps(str(assoc)),
        'Run.MaxFrames':0,'Run.Pace':0,'Run.Viewer':0,'Run.OutputRoot':json.dumps(str(out)),
        'B2.Debug.OutputDir':'"."','B2.Debug.ShowOverlay':0,'B3.Debug.ShowOverlay':0,
        'B4.Debug.ShowOverlay':0,'DynamicFrontend.Debug.ShowOverlay':0,'Yolo.ShowMask':0}))
    cmd=[sys.executable,str(ROOT/'tools/run_ablation.py'),'--mode','rgbd','--config',str(cfg),
        '--build-dir',str(ROOT/'build_static_quality'),'--sequence',str(ds),'--associations',str(assoc),
        '--output',str(out/'walking_static_run'),'--max-frames','0','--no-pace','--timeout','1800']
    manifest['runs'].append(dict(sequence='walking_static',frames=len(rows),command=cmd))
    (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    print('START full walking_static',len(rows),'frames; OUTPUT',out,flush=True)
    with (out/'launcher.log').open('w') as f:r=subprocess.run(cmd,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT)
    manifest['runs'][0]['exit_code']=r.returncode
    manifest['hashes_after']={p:digest(p) for p in hashes}
    manifest['core_and_runtime_unchanged']=manifest['hashes_after']==hashes
    (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    print('DONE',r.returncode,flush=True)
    if r.returncode:raise SystemExit(r.returncode)
    capture_controls(out)

if __name__=='__main__':main()
