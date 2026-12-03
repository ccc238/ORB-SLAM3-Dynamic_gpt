#!/usr/bin/env python3
"""Capture actual project outputs and render two proposal problem figures.

Example: /home/aaa/.venvs/orbslam-evo/bin/python tools/create_problem_figures.py
Existing results and core algorithms are never overwritten.
"""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def patch_yaml(text,changes):
    for key,value in changes.items():
        pattern=r'^'+re.escape(key)+r':.*$'
        if re.search(pattern,text,re.M):text=re.sub(pattern,key+': '+str(value),text,flags=re.M)
        else:text+='\n'+key+': '+str(value)+'\n'
    return text

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path);p.add_argument('--render-only',type=Path)
    args=p.parse_args()
    if args.render_only:
        from render_problem_figures import render
        render(args.render_only.resolve());return
    out=(args.output or ROOT/'results'/('proposal_problems_'+datetime.now().strftime('%Y%m%d_%H%M%S'))).resolve()
    out.mkdir(parents=True,exist_ok=False)
    (ROOT/'results/proposal_problems_latest.txt').write_text(str(out))
    build=ROOT/'build_static_quality'; cfg=ROOT/'configs/unified_rgbd.yaml';mode0=ROOT/'configs/frontend_modes/rgbd_tum3/mode0_original.yaml'
    detector_text=patch_yaml(cfg.read_text(),{'Camera.RGB':0,'Run.Viewer':0,'Yolo.ShowMask':0,
        'Yolo.SaveMask':0,'Yolo.SaveOverlay':0,'DynamicFrontend.Debug.ShowOverlay':0,'DynamicFrontend.Debug.SaveOverlay':0})
    detector=out/'detector_bgr.yaml';detector.write_text(detector_text)
    baseline=out/'control_mode0.yaml';baseline.write_text(patch_yaml(mode0.read_text(),{'Camera.RGB':0,'Run.Viewer':0}))
    manifest={'created_at':datetime.now().astimezone().isoformat(),
        'branch':subprocess.check_output(['git','branch','--show-current'],cwd=ROOT,text=True).strip(),
        'commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        'status':subprocess.check_output(['git','status','--porcelain','--untracked-files=no'],cwd=ROOT,text=True),
        'source_configs':[str(cfg),str(mode0)],'commands':[],
        'notes':['Existing project ORBextractor and pre-octree mask exclusion, not cv2.ORB.',
          'Capture uses OpenCV imread BGR with Camera.RGB=0 in isolated config copies; original YAML is untouched.',
          'Problem2 control is modified build Mode0, not claimed to be independently untouched ORB-SLAM3.',
          'Detector/A3 are replayed outside the disabled SLAM frontend, so masks are observations for visualization only.',
          'Returned Frame MapPoint associations are not guaranteed final optimizer inliers.',
          'observed_map_subset.csv contains last-observed coordinate snapshots, not a final/full map.'],
        'hashes':{}}
    sources=['src/ORBextractor.cc','src/Tracking.cc','src/System.cc','src/MapPoint.cc','src/Deep/DynamicDetector.cc',
        'src/Deep/InstanceTrackManager.cc','build_static_quality/bin/ablation_sequence','build_static_quality/lib/libORB_SLAM3.so',
        'tools/export_problem_evidence.cc','tools/create_problem_figures.py','configs/unified_rgbd.yaml']
    sources += ['/home/aaa/models/yolo/yolo11s-seg.onnx',str(detector),str(baseline)]
    for name in sources:
        path=Path(name);path=path if path.is_absolute() else ROOT/path
        manifest['hashes'][str(path)]=sha(path)
    flags=(build/'CMakeFiles/ablation_sequence.dir/flags.make').read_text().splitlines()
    includes=shlex.split(next(l.split(' = ',1)[1] for l in flags if l.startswith('CXX_INCLUDES =')))
    compile_command=['/usr/bin/c++','-std=c++14','-O2',*includes,'-c',str(ROOT/'tools/export_problem_evidence.cc'),'-o',str(out/'export.o')]
    link=shlex.split((build/'CMakeFiles/ablation_sequence.dir/link.txt').read_text())
    link[link.index('CMakeFiles/ablation_sequence.dir/tools/ablation_sequence.cc.o')]=str(out/'export.o')
    link[link.index('-o')+1]=str(out/'export_problem_evidence')
    manifest['build_commands']=[compile_command,link]
    with (out/'build.log').open('w') as log:
        subprocess.run(compile_command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(link,cwd=build,stdout=log,stderr=subprocess.STDOUT,check=True)
    manifest['runs']=[]
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
    for name,mode,sequence,limit in [('problem1_capture','features','sitting_static',24),('problem2_capture','tracking','walking_xyz',150)]:
        folder=out/name;(folder/'masks').mkdir(parents=True)
        dataset=Path('/home/aaa/Datasets/TUM')/('rgbd_dataset_freiburg3_'+sequence)
        association=Path('/home/aaa/dynamic_slam_experiments/associations')/('fr3_'+sequence+'_associations.txt')
        command=[str(out/'export_problem_evidence'),mode,str(detector),str(baseline),str(dataset),str(association),str(folder),str(limit),str(ROOT/'Vocabulary/ORBvoc.txt')]
        manifest['commands'].append(command)
        run={'name':name,'mode':mode,'dataset':str(dataset),'associations':str(association),'limit':limit,
             'association_sha256':sha(association),'command':command}
        manifest['runs'].append(run);(folder/'command.txt').write_text(shlex.join(command)+'\n')
        (out/'manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
        print('Running',name,flush=True)
        env=os.environ.copy();env['LD_LIBRARY_PATH']=':'.join([str(build/'lib'),str(ROOT/'third_party_ort/onnxruntime-linux-x64-1.17.3/lib'),env.get('LD_LIBRARY_PATH','')])
        with (folder/'run.log').open('w') as log:
            result=subprocess.run(command,cwd=folder,env=env,stdout=log,stderr=subprocess.STDOUT)
        (folder/'exit_code.txt').write_text(str(result.returncode));run['exit_code']=result.returncode
        (out/'manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
        if result.returncode:raise RuntimeError('Capture failed: '+str(folder/'run.log'))
        print('Completed',name,flush=True)
    from render_problem_figures import render
    render(out)
    print('OUTPUT',out,flush=True)

if __name__=='__main__':main()
