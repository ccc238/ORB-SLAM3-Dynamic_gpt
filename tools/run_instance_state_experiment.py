#!/usr/bin/env python3
"""Capture the current, unchanged RGB-D implementation in exclusive directories.

Run with the plotting venv Python. No thresholds are fitted on these samples.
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

ROOT = Path(__file__).resolve().parents[1]
SEQUENCES = ('sitting_static', 'sitting_xyz', 'walking_static', 'walking_xyz')

def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def patch(text, changes):
    for key, value in changes.items():
        pattern = '^' + re.escape(key) + ':.*$'
        if re.search(pattern, text, re.M):
            text = re.sub(pattern, key + ': ' + str(value), text, flags=re.M)
        else:
            text += '\n' + key + ': ' + str(value) + '\n'
    return text

def inputs(sequence):
    dataset = Path('/home/aaa/Datasets/TUM/rgbd_dataset_freiburg3_' + sequence)
    assoc = Path('/home/aaa/dynamic_slam_experiments/associations/fr3_' + sequence + '_associations.txt')
    rows = [line.split() for line in assoc.read_text().splitlines() if line.strip() and not line.startswith('#')]
    return dataset, assoc, rows

def review_sheets(out):
    from PIL import Image, ImageDraw, ImageFont
    font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', 18)
    folder = out/'review'; folder.mkdir()
    for sequence in SEQUENCES:
        dataset, _, rows = inputs(sequence)
        canvas = Image.new('RGB', (1280, 5*270+50), 'white')
        draw = ImageDraw.Draw(canvas)
        draw.text((12, 8), sequence + ' | 原始RGB盲核查（不显示算法状态）', font=font, fill='#12365a')
        for j, frame in enumerate(range(0, 181, 10)):
            row = rows[frame]
            im = Image.open(dataset/row[1]).convert('RGB').resize((320,240))
            x,y = j%4*320, 50+j//4*270
            canvas.paste(im, (x,y))
            draw.text((x+3,y+242), f'f={frame}  t={row[0]}',font=font,fill='black')
        canvas.save(folder/(sequence+'_blind.png'))

def main():
    p=argparse.ArgumentParser(); p.add_argument('--output', type=Path); p.add_argument('--frames',type=int,default=180)
    args=p.parse_args()
    out=(args.output or ROOT/'results'/('instance_state_'+datetime.now().strftime('%Y%m%d_%H%M%S'))).resolve()
    out.mkdir(parents=True, exist_ok=False)
    (ROOT/'results/instance_state_latest.txt').write_text(str(out)+'\n')
    files=['configs/unified_rgbd.yaml','build_static_quality/bin/ablation_sequence',
           'build_static_quality/lib/libORB_SLAM3.so','src/Tracking.cc','src/B2MotionEvidence.cc',
           'src/B4TemporalStateMachine.cc','src/Deep/InstanceTrackManager.cc','src/Deep/DynamicDetector.cc']
    files += ['/home/aaa/models/yolo/yolo11s-seg.onnx']
    hashes={str((ROOT/f).resolve()):digest(ROOT/f) for f in files}
    manifest=dict(created_at=datetime.now().astimezone().isoformat(),
        branch=subprocess.check_output(['git','branch','--show-current'],cwd=ROOT,text=True).strip(),
        commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        hashes_before=hashes, runs=[],
        protocol='Single run per sequence, first 180 frames; existing Mode3 thresholds unchanged. '
                 'Evaluation reference labels are image-reviewed, not independent human ground truth. '
                 'Semantic baseline assigns D to the exact same detected instances; not a separately run hard-mask SLAM.')
    review_sheets(out)
    base=(ROOT/'configs/unified_rgbd.yaml').read_text()
    for sequence in SEQUENCES:
        dataset, assoc, _ = inputs(sequence)
        config=out/(sequence+'.yaml')
        config.write_text(patch(base, {'Camera.RGB':0, 'Run.Viewer':0,'Run.Pace':0,
            'Run.MaxFrames':args.frames, 'Run.Sequence':json.dumps(str(dataset)),
            'Run.Associations':json.dumps(str(assoc)), 'Run.OutputRoot':json.dumps(str(out)),
            'B2.Debug.OutputDir':'"."','B2.Debug.SaveSummaryCsv':1,'B3.Debug.SaveSummaryCsv':1,
            'B4.Debug.SaveSummaryCsv':1,'Yolo.ShowMask':0,'B2.Debug.ShowOverlay':0,
            'B3.Debug.ShowOverlay':0,'B4.Debug.ShowOverlay':0,'DynamicFrontend.Debug.ShowOverlay':0}))
        run=out/(sequence+'_run')
        cmd=[sys.executable,str(ROOT/'tools/run_ablation.py'),'--mode','rgbd','--config',str(config),
             '--build-dir',str(ROOT/'build_static_quality'),'--sequence',str(dataset),
             '--associations',str(assoc),'--output',str(run),'--max-frames',str(args.frames),
             '--no-pace','--timeout','1200']
        record=dict(sequence=sequence,command=cmd,config_sha256=digest(config),association_sha256=digest(assoc))
        manifest['runs'].append(record)
        (out/'manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
        print('START',sequence,flush=True)
        with (out/(sequence+'_launcher.log')).open('w') as log:
            result=subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        record['exit_code']=result.returncode
        print('DONE',sequence,'exit',result.returncode,flush=True)
        (out/'manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
        if result.returncode: raise RuntimeError(str(run/'run.log'))
    manifest['hashes_after']={path:digest(path) for path in hashes}
    manifest['core_and_runtime_unchanged']=manifest['hashes_after']==hashes
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
    print('OUTPUT',out,flush=True)

if __name__=='__main__':main()
