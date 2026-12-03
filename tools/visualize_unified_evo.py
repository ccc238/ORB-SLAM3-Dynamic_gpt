#!/usr/bin/env python3
"""Evaluate completed unified runs with evo and export reproducible report figures.

Run with the Python interpreter from the existing orbslam-evo environment.
"""
import argparse
import copy
import csv
from datetime import datetime
import hashlib
import io
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import zipfile


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--runs',type=Path,default=Path('results/unified'))
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[1]
    out=(args.output or root/'results'/('evo_unified_'+datetime.now().strftime('%Y%m%d_%H%M%S'))).resolve()
    out.mkdir(parents=True,exist_ok=False)
    cache=out/'matplotlib_cache';cache.mkdir()
    os.environ['MPLCONFIGDIR']=str(cache)
    os.environ['MPLBACKEND']='Agg'
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import evo
    from evo.core import sync
    from evo.tools import file_interface,settings
    settings.SETTINGS.plot_backend='Agg'
    settings.SETTINGS.global_logfile_enabled=False
    from evo.tools import plot
    settings.SETTINGS.plot_figsize=[9,6]
    plt.rcParams.update({'savefig.dpi':300,'font.size':11})
    config=out/'evo_plot_settings.json'
    config.write_text(json.dumps({'plot_backend':'Agg','global_logfile_enabled':False,
        'plot_figsize':[10,6],'plot_fontscale':1.1,'plot_split':False,'plot_usetex':False},indent=2))
    bindir=Path(sys.executable).parent
    manifests=[]
    for folder in sorted(args.runs.resolve().iterdir()):
        path=folder/'run_manifest.json'
        if not path.exists():continue
        m=json.loads(path.read_text())
        if m.get('exit_code')==0 and m.get('validation_status')==0:
            manifests.append((folder,m))
    if not manifests:raise RuntimeError('No successful completed runs')
    summaries=[];curves=[];commands=[];provenance=[]
    env=os.environ.copy()

    def call(command,folder,logname):
        command=list(map(str,command));commands.append(command)
        (folder/(logname+'_command.txt')).write_text(shlex.join(command)+'\n')
        with (folder/(logname+'.txt')).open('w') as log:
            subprocess.run(command,env=env,cwd=folder,stdout=log,stderr=subprocess.STDOUT,check=True)

    for source,m in manifests:
        dataset=Path(m['command'][4]);gt=dataset/'groundtruth.txt';est=source/'CameraTrajectory.txt'
        if not gt.is_file() or not est.is_file():raise RuntimeError('Missing trajectory: '+str(source))
        seq=dataset.name.replace('rgbd_dataset_freiburg3_','')
        folder=out/seq;folder.mkdir()
        reference=folder/'GroundTruth.tum';prediction=folder/'Improved_ORB_SLAM3.tum'
        shutil.copy2(gt,reference);shutil.copy2(est,prediction)
        shutil.copy2(source/'run_manifest.json',folder/'source_run_manifest.json')
        shutil.copy2(source/'effective_config.yaml',folder/'effective_config.yaml')
        tr,te=sync.associate_trajectories(file_interface.read_tum_trajectory_file(str(reference)),
            file_interface.read_tum_trajectory_file(str(prediction)),max_diff=.02)
        row={'sequence':seq,'input_poses':sum(1 for l in est.read_text().splitlines() if l.strip() and not l.startswith('#')),
             'gt_matched':te.num_poses,'rpe_pairs':te.num_poses-1,'source_run':str(source)}
        per_metric={}
        for name,tool,relation in [('ate','evo_ape','trans_part'),('rpe_translation','evo_rpe','trans_part'),('rpe_rotation','evo_rpe','angle_deg')]:
            command=[bindir/tool,'tum',reference,prediction,'--align','--pose_relation',relation,
                '--t_max_diff','0.02','--plot_mode','xy','--plot_x_dimension','seconds',
                '--save_results',folder/(name+'.zip'),'--save_plot',folder/(name+'.png'),
                '--config',config,'--no_warnings']
            if tool=='evo_rpe':command+=['--delta','1','--delta_unit','f','--all_pairs']
            call(command,folder,name)
            with zipfile.ZipFile(folder/(name+'.zip')) as z:
                stats=json.loads(z.read('stats.json'));errors=np.load(io.BytesIO(z.read('error_array.npy')))
                names=z.namelist()
                xname='seconds_from_start.npy' if 'seconds_from_start.npy' in names else 'timestamps.npy'
                times=np.load(io.BytesIO(z.read(xname))) if xname in names else np.arange(len(errors))
                if xname=='timestamps.npy':times=times-times[0]
                per_metric[name]=(times,errors,stats)
                for key in ['rmse','median','mean','std','min','max']:row[name+'_'+key]=stats[key]
                if name.startswith('rpe'):row['rpe_pairs']=len(errors)
        for mode in ['xy','xyz']:
            call([bindir/'evo_traj','tum',prediction,'--ref',reference,'--align','--sync',
                '--t_max_diff','0.02','--plot_mode',mode,'--plot_relative_time',
                '--save_plot',folder/('trajectory_'+mode+'.png'),'--config',config,'--no_warnings'],folder,'trajectory_'+mode)
        aligned=copy.deepcopy(te);aligned.align(tr,correct_scale=False)
        curves.append((seq,tr,aligned,per_metric))
        summaries.append(row)
        provenance.append({'sequence':seq,'source_run':str(source),'groundtruth':str(gt),'trajectory':str(est),
            'groundtruth_sha256':hashlib.sha256(gt.read_bytes()).hexdigest(),
            'trajectory_sha256':hashlib.sha256(est.read_bytes()).hexdigest()})
        print(json.dumps({k:row[k] for k in ['sequence','gt_matched','ate_rmse','rpe_translation_rmse','rpe_rotation_rmse']}),flush=True)

    with (out/'summary.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(summaries[0]));writer.writeheader();writer.writerows(summaries)
    (out/'summary.json').write_text(json.dumps(summaries,indent=2))
    (out/'manifest.json').write_text(json.dumps({'evo_version':evo.__version__,'alignment':'SE(3), no scale correction',
        'timestamp_tolerance_seconds':.02,'sync':'nearest_time','rpe':'delta=1 associated frame, all_pairs',
        'translation_unit':'m','rotation_unit':'deg','provenance':provenance,'commands':commands},indent=2))

    overview=out/'overview';overview.mkdir()
    def save(fig,name):
        for ext in ['png','pdf','svg']:fig.savefig(overview/(name+'.'+ext),dpi=300,bbox_inches='tight')
        plt.close(fig)
    fig=plt.figure(figsize=(13,10))
    for i,(seq,tr,te,metrics) in enumerate(curves):
        ax=plot.prepare_axis(fig,plot.PlotMode.xy,subplot_arg=221+i)
        plot.traj(ax,plot.PlotMode.xy,tr,style='--',color='#444444',label='Ground truth')
        plot.traj(ax,plot.PlotMode.xy,te,color='#137eab',label='Improved ORB-SLAM3')
        ax.set_title(seq+' | ATE RMSE = '+f"{metrics['ate'][2]['rmse']:.4f} m")
        ax.legend(fontsize=9)
    fig.suptitle('Trajectory comparison: SE(3) alignment, no scale correction',fontsize=15)
    fig.tight_layout(rect=(0,0,1,.96));save(fig,'01_trajectory_comparison')

    for name,title,unit,filename in [('ate','Absolute trajectory error','m','02_ate_error'),
        ('rpe_translation','Relative translation error (delta = 1 frame)','m','03_rpe_translation'),
        ('rpe_rotation','Relative rotation error (delta = 1 frame)','deg','04_rpe_rotation')]:
        fig,axes=plt.subplots(2,2,figsize=(13,8))
        for ax,(seq,_,__,metrics) in zip(axes.flat,curves):
            times,errors,stats=metrics[name]
            ax.plot(times,errors,color='#137eab',linewidth=.8,label='Error')
            ax.axhline(stats['rmse'],color='#d36b2e',linestyle='--',label=f"RMSE {stats['rmse']:.4f} {unit}")
            ax.set(title=seq,xlabel='Time since first associated pose (s)',ylabel='Error ('+unit+')')
            ax.legend(fontsize=9);ax.grid(alpha=.25)
        fig.suptitle(title,fontsize=15);fig.tight_layout(rect=(0,0,1,.96));save(fig,filename)

    readme='''evo 可视化与评价结果

对象：results/unified 中4条已完成的单次运行，未重新运行SLAM。
协议：SE(3)对齐，无尺度校正；最近时间戳关联，最大时间差0.02秒。
ATE：evo_ape trans_part，单位米。
RPE：evo_rpe，相邻已关联姿态 delta=1 frame，all_pairs；平移米，旋转度。
若存在时间关联缺口，相邻已关联姿态不一定是连续原始图像帧。

overview：4序列轨迹、ATE、平移RPE、旋转RPE总览，均含PNG、PDF和SVG。
各序列目录：evo原生轨迹/误差图、原始结果zip、终端统计、完整命令及有效配置。
summary.csv/json：各序列RMSE、中位数、均值、标准差等。
manifest.json：evo版本、协议、输入哈希和全部命令。

图表仅比较改进系统与轨迹真值，不包含原版ORB-SLAM3或其他方法对照。
每序列只有一次运行；不能据此得出统计显著性或相对原版精度提升结论。
复现：使用 /home/aaa/.venvs/orbslam-evo/bin/python tools/visualize_unified_evo.py。
'''
    (out/'使用说明.txt').write_text(readme,encoding='utf-8')
    archive=out/'evo可视化结果.zip'
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
        for p in sorted(out.rglob('*')):
            if p.is_file() and p!=archive and cache not in p.parents:z.write(p,p.relative_to(out))
    (root/'results/evo_unified_latest.txt').write_text(str(out))
    print('OUTPUT',out,flush=True)


if __name__=='__main__':main()
