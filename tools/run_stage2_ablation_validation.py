#!/usr/bin/env python3
"""Run full Stage2 ablations into new, exclusive directories; never edit baseline."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time
from prepare_stage2_configs import prepare

ROOT=Path(__file__).resolve().parents[1]


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--build-dir',type=Path,default=ROOT/'build_stage2_diagnostics')
    p.add_argument('--datasets',nargs='+',choices=['walking_xyz','sitting_static'],default=['walking_xyz','sitting_static'])
    p.add_argument('--variants',nargs='+')
    p.add_argument('--repeat-suffix',default='')
    args=p.parse_args()
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=False)
    baseline=ROOT/'configs/unified_rgbd.yaml'
    manifest=prepare(baseline,output/'configs')
    builds=args.build_dir.resolve()
    plan=dict(created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        baseline_sha256=digest(baseline), executable_sha256=digest(builds/'bin/ablation_sequence'),
        library_sha256=digest(builds/'lib/libORB_SLAM3.so'),
        model_sha256=digest(Path('/home/aaa/models/yolo/yolo11s-seg.onnx')),
        vocabulary_sha256=digest(ROOT/'Vocabulary/ORBvoc.txt'),
        evaluation=dict(association_max_difference_s=.02,alignment='SE3',scale=1,
            rpe_step='consecutive input acquisition indices i,i+1; both endpoints associated',
            rpe_rotation_unit='rad',ate_statistics=['rmse','median','p95'],
            labels='Old capture labels not transferred by MapPoint ID; unknown without fresh identity verification'),
        max_frames=0,viewer=0,pace=0,OMP_NUM_THREADS=1,runs=[])
    datasets=args.datasets
    for dataset in datasets:
        sequence=Path('/home/aaa/Datasets/TUM')/('rgbd_dataset_freiburg3_'+dataset)
        association=sequence/'associate.txt'
        records=[]
        for line in association.read_text().splitlines():
            if line.strip() and not line.startswith('#'):
                fields=line.split();records.append(fields)
        hashes=[]
        for fields in records:
            for rel in (fields[1],fields[3]):
                hashes.append((rel,digest(sequence/rel)))
        (output/(dataset+'_image_sha256.json')).write_text(json.dumps(hashes,indent=2)+'\n')
        plan[dataset]=dict(sequence=str(sequence),associations=str(association),frames=len(records),
            associations_sha256=digest(association),groundtruth=str(sequence/'groundtruth.txt'),
            groundtruth_sha256=digest(sequence/'groundtruth.txt'),
            image_manifest_sha256=digest(output/(dataset+'_image_sha256.json')))
        for variant in manifest['runs']:
            if args.variants and variant not in args.variants:continue
            name=dataset+'__'+variant+args.repeat_suffix
            plan['runs'].append(dict(name=name,dataset=dataset,variant=variant,
                config=str(output/'configs'/manifest['runs'][variant]['file']),
                switches=manifest['runs'][variant]['switches'],run=str(output/'runs'/name),capture=str(output/'captures'/name)))
    (output/'execution_plan.json').write_text(json.dumps(plan,indent=2)+'\n')
    env=os.environ.copy()
    for key in ('ORB_B2_CAPTURE_DIR','ORB_B2_SOURCE_CAPTURE_DIR','ORB_POINT_POLICY_DIAGNOSTIC_DIR','ORB_STAGE1_DIAGNOSTIC_DIR'):
        env.pop(key,None)
    env.update(OMP_NUM_THREADS='1',QT_QPA_PLATFORM='offscreen',LIBGL_ALWAYS_SOFTWARE='1')
    states=[]
    for item in plan['runs']:
        capture=Path(item['capture']);capture.mkdir(parents=True,exist_ok=False)
        runenv=dict(env,ORB_STAGE1_DIAGNOSTIC_DIR=str(capture))
        cmd=[sys.executable,str(ROOT/'tools/run_ablation.py'),'--mode','rgbd','--config',item['config'],
             '--build-dir',str(builds),'--sequence',plan[item['dataset']]['sequence'],
             '--associations',plan[item['dataset']]['associations'],'--output',item['run'],
             '--max-frames','0','--timeout','3600','--no-pace']
        record=dict(**item,status='RUNNING',started_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                    command=cmd,environment={k:runenv[k] for k in ('OMP_NUM_THREADS','QT_QPA_PLATFORM','LIBGL_ALWAYS_SOFTWARE','ORB_STAGE1_DIAGNOSTIC_DIR')})
        states.append(record)
        (output/'execution_status.json').write_text(json.dumps(states,indent=2)+'\n')
        print('START '+item['name'],flush=True)
        start=time.perf_counter()
        with (output/(item['name']+'_driver.log')).open('w') as log:
            result=subprocess.run(cmd,cwd=ROOT,env=runenv,stdout=log,stderr=subprocess.STDOUT)
        record.update(exit_code=result.returncode,status='COMPLETE' if result.returncode==0 else 'FAILED',
            duration_s=time.perf_counter()-start,finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
        (output/'execution_status.json').write_text(json.dumps(states,indent=2)+'\n')
        print(record['status']+' '+item['name']+' '+str(round(record['duration_s'],1))+'s',flush=True)
        if result.returncode:
            print((output/(item['name']+'_driver.log')).read_text()[-2000:],flush=True)
    assert digest(baseline)==plan['baseline_sha256'],'Baseline YAML changed during execution'
    print('ALL RUNS FINISHED '+str(output),flush=True)
    return int(any(r.get('exit_code') for r in states))


if __name__=='__main__':raise SystemExit(main())
