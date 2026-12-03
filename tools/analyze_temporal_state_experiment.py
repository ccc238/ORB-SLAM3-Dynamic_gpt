#!/usr/bin/env python3
"""Evaluate natural temporal outputs and replay real inputs through existing B4.

Controlled evidence suppression is explicitly distinct from natural observations.
No synthetic moving/static evidence is introduced.
"""
import argparse
from collections import Counter,defaultdict
from datetime import datetime
import csv
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import base64
from io import BytesIO
import zipfile

from run_instance_state_experiment import ROOT,inputs,digest

FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'

def read(p):
    with Path(p).open() as f:return list(csv.DictReader(f))
def write(p,rows):
    if rows:
        with Path(p).open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def save(p,value):Path(p).write_text(json.dumps(value,ensure_ascii=False,indent=2))
def load_run(folder):
    return (read(next(folder.glob('b3_fusion_summary_*.csv'))),
        read(next(folder.glob('b4_state_summary_*.csv'))),
        read(next(folder.glob('instance_association_*.csv'))),read(folder/'frame_timing.csv'))

def export_input(folder,target):
    b3,b4,association,timing=load_run(folder)
    byframe=defaultdict(list);aindex={};removed=defaultdict(list)
    for r in b3:byframe[int(r['frame_id'])].append(r)
    for r in association:
        if r['row_type']=='INSTANCE':aindex[int(r['frame_id']),int(r['instance_id']),int(r['track_id'])]=r
        elif r['association_status']=='TERMINATED':removed[int(r['frame_id'])].append(int(r['track_id']))
    cats={'FUSION_UNRELIABLE':1,'SEM_DYNAMIC_GEOM_MOVING':2,'SEM_DYNAMIC_GEOM_STATIC':3}
    lines=[];lastsequence=None
    for t in timing:
        f=int(t['frame']);rows=byframe[f];seqs={aindex[f,int(r['instance_id']),int(r['track_id'])]['sequence_id'] for r in rows}
        if len(seqs)>1:raise ValueError('multiple identity sequences')
        seq=next(iter(seqs),lastsequence)
        reset=int(lastsequence is not None and seq!=lastsequence)
        lastsequence=seq
        lines.append(' '.join(map(str,[f,t['timestamp'],len(rows),len(removed[f]),reset,*removed[f]])))
        for r in rows:
            a=aindex[f,int(r['instance_id']),int(r['track_id'])]
            values=[r['instance_id'],r['track_id'],cats[r['fusion_category']],r['fusion_reliable'],r['geometry_state'],
                a['allow_state_inheritance'],a['allow_geometry_pair'],int(a['state_reset_reason']=='REACQUIRED_RESET_TO_P'),
                *[r[k] for k in ('bbox_x','bbox_y','bbox_width','bbox_height')]]
            lines.append(' '.join(map(str,values)))
    target.write_text('\n'.join(lines)+'\n')
    return b3,b4,association,timing

def compile_replay(out,manifest):
    build=ROOT/'build_static_quality'
    runtime=out/'runtime'
    if not runtime.exists():
        (runtime/'lib').mkdir(parents=True)
        shutil.copy2(build/'lib/libORB_SLAM3.so',runtime/'lib/libORB_SLAM3.so')
        shutil.copytree(ROOT/'include',runtime/'include')
        shutil.copy2(build/'bin/ablation_sequence',runtime/'ablation_sequence')
        shutil.copy2(ROOT/'src/B4TemporalStateMachine.cc',runtime/'B4TemporalStateMachine.cc')
    assert digest(runtime/'lib/libORB_SLAM3.so')==manifest['hashes_after'][str(build/'lib/libORB_SLAM3.so')]
    flags=(build/'CMakeFiles/ablation_sequence.dir/flags.make').read_text().splitlines()
    includes=shlex.split(next(s.split(' = ',1)[1] for s in flags if s.startswith('CXX_INCLUDES =')))
    obj=out/'replay.o';exe=out/'replay_temporal_state'
    cmd=['/usr/bin/c++','-std=c++14','-O2','-I'+str(runtime/'include'),*includes,'-c',str(ROOT/'tools/replay_temporal_state.cc'),'-o',str(obj)]
    link=shlex.split((build/'CMakeFiles/ablation_sequence.dir/link.txt').read_text())
    link[link.index('CMakeFiles/ablation_sequence.dir/tools/ablation_sequence.cc.o')]=str(obj)
    link[link.index('-o')+1]=str(exe)
    link[link.index('lib/libORB_SLAM3.so')]=str(runtime/'lib/libORB_SLAM3.so')
    manifest['build_commands']=[cmd,link]
    with (out/'replay_build.log').open('w') as f:
        subprocess.run(cmd,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,check=True)
        subprocess.run(link,cwd=build,stdout=f,stderr=subprocess.STDOUT,check=True)
    return exe

def invoke(exe,cfg,source,target,expiry,manifest,suppress=-1,begin=-1,end=-1):
    cmd=list(map(str,[exe,cfg,source,target,expiry,suppress,begin,end,1]))
    env=os.environ.copy();env['LD_LIBRARY_PATH']=str(exe.parent/'runtime/lib')+':'+str(ROOT/'third_party_ort/onnxruntime-linux-x64-1.17.3/lib')
    subprocess.run(cmd,cwd=target.parent,env=env,check=True,capture_output=True)
    manifest.setdefault('replay_commands',[]).append(cmd)
    return read(target)

def validate_replay(original,replayed):
    a={(r['frame_id'],r['instance_id'],r['track_id']):r for r in original}
    b={(r['frame'],r['instance'],r['track']):r for r in replayed}
    differences=[]
    if a.keys()!=b.keys():raise ValueError('Replay keys differ')
    for key,r in a.items():
        for x,y in [('current_state','state'),('static_count','static_count'),('dynamic_count','dynamic_count'),
            ('recovery_count','recovery_count'),('counter_expired','counter_expired'),('static_state_expired','static_expired')]:
            if r[x]!=b[key][y]:differences.append(dict(key=key,field=x,actual=r[x],replay=b[key][y]))
    return differences

def switches(rows,key):
    return sum(a[key]!=b[key] for a,b in zip(rows,rows[1:]) if int(b['frame'])==int(a['frame'])+1)

def plot(out,sequence,b3,replays):
    os.environ.setdefault('MPLCONFIGDIR',str(out/'mpl_cache'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    plt.rcParams['font.family']=FontProperties(fname=FONT).get_name();plt.rcParams['axes.unicode_minus']=False
    fig,axes=plt.subplots(3,1,figsize=(15,9),sharex=True,layout='constrained')
    colors=plt.get_cmap('tab10');ids=sorted({int(r['track_id']) for r in b3})
    zero=min(float(r['timestamp']) for r in b3)
    for j,track in enumerate(ids):
        rows=[r for r in b3 if int(r['track_id'])==track]
        x=[float(r['timestamp'])-zero for r in rows]
        y=[0 if r['fusion_category']=='SEM_DYNAMIC_GEOM_STATIC' else (2 if r['fusion_category']=='SEM_DYNAMIC_GEOM_MOVING' else 1) for r in rows]
        axes[0].scatter(x,y,s=8,color=colors(j%10),label='ID'+str(track))
        for ax,kind in zip(axes[1:],('expiry','no_expiry')):
            rr=[r for r in replays[kind] if int(r['track'])==track and int(r['instance'])>=0]
            ax.scatter([float(r['timestamp'])-zero for r in rr],[{'S':0,'P':1,'D':2}[r['state']] for r in rr],s=8,color=colors(j%10))
    for ax,title in zip(axes,('真实单帧语义几何输出（同一输入流）','当前状态机：有效期开启','状态机回放：仅关闭有效期')):
        ax.set_yticks([0,1,2],['静止 S','待定 P','动态 D']);ax.set_ylim(-.35,2.35);ax.grid(alpha=.2);ax.set_title(title,color='#12365a')
    if sequence=='walking_static':
        _,_,frames=inputs(sequence)
        for ax in axes:
            for lo,hi,label in [(50,65,'黑衣起身'),(110,120,'格衫起身'),(470,500,'格衫坐稳'),(620,640,'黑衣坐稳')]:
                ax.axvspan(float(frames[lo][0])-zero,float(frames[hi][0])-zero,color='gray',alpha=.15)
        axes[0].text(.01,.94,'灰带：目视事件时间区间；人物离开视野后ID可变化',transform=axes[0].transAxes,va='top',color='#b52a2a')
    axes[0].legend(ncols=min(8,len(ids)),fontsize=8,loc='upper right');axes[-1].set_xlabel('图像采集时间 / s（相对本序列首帧）')
    fig.suptitle(sequence+'：真实证据上的时序对照（非重新运行SLAM的精度比较）',color='#12365a')
    fig.savefig(out/(sequence+'_temporal_states.png'),dpi=220);plt.close(fig)

def controlled_plot(out,baseline,suppressed,track):
    import matplotlib.pyplot as plt
    rows={kind:[r for r in rs if int(r['track'])==track and int(r['instance'])>=0 and 60<=int(r['frame'])<=150] for kind,rs in suppressed.items()}
    fig,axes=plt.subplots(2,1,figsize=(13,6),sharex=True,layout='constrained')
    for kind,rs in rows.items():
        x=[int(r['frame']) for r in rs]
        axes[0].step(x,[{'S':0,'P':1,'D':2}[r['state']] for r in rs],where='post',label=kind)
        axes[1].plot(x,[float(r['evidence_age']) for r in rs],label=kind)
    for ax in axes:ax.axvspan(80,120,color='red',alpha=.09);ax.grid(alpha=.2);ax.legend()
    axes[0].set_yticks([0,1,2],['静止 S','待定 P','动态 D']);axes[0].set_ylim(-.2,2.3)
    axes[1].axhline(.3,color='red',ls='--',label='静态有效期0.30 s');axes[1].set_ylabel('可靠证据年龄 / s');axes[1].set_xlabel('原始图像帧号')
    fig.suptitle(f'受控证据中断回放：真实sitting_static输入，帧80～120屏蔽ID{track}的证据可用性；不补造运动证据',color='#12365a')
    fig.savefig(out/'controlled_evidence_gap.png',dpi=220);plt.close(fig)

def natural_metrics(out,dataset):
    stable=[]
    for seq,lo,hi,fixedtrack in [('sitting_static',40,150,None),('sitting_xyz',20,60,None),
        ('walking_static',500,550,24),('walking_static',640,716,25)]:
        b3,_,_,_,replays=dataset[seq]
        center=[r for r in b3 if int(r['frame_id'])==50]
        track=fixedtrack if fixedtrack is not None else int(min(center,key=lambda r:float(r['bbox_x'])+.5*float(r['bbox_width']))['track_id'])
        stream=[]
        for r in b3:
            if int(r['track_id'])==track and lo<=int(r['frame_id'])<=hi:
                stream.append(dict(frame=r['frame_id'],timestamp=r['timestamp'],
                    state='S' if r['fusion_category']=='SEM_DYNAMIC_GEOM_STATIC' else ('D' if r['fusion_category']=='SEM_DYNAMIC_GEOM_MOVING' else 'P')))
        methods={'单帧融合':stream}
        for name,key in [('当前状态机','expiry'),('关闭有效期回放','no_expiry')]:
            methods[name]=[r for r in replays[key] if int(r['track'])==track and int(r['instance'])>=0 and lo<=int(r['frame'])<=hi]
        for method,rows in methods.items():
            stable.append(dict(sequence=seq,track=track,start_frame=lo,end_frame=hi,method=method,
                observed_frames=len(rows),duration_s=float(rows[-1]['timestamp'])-float(rows[0]['timestamp']),
                changes=switches(rows,'state'),S=sum(r['state']=='S' for r in rows),P=sum(r['state']=='P' for r in rows),D=sum(r['state']=='D' for r in rows)))
    # Person-to-ID mapping checked on real frames in review/walking_static_id_review.png.
    labels=[dict(subject='黑衣人物',kind='起身',track=0,lower=50,upper=65,monitor_end=180),
            dict(subject='格衫人物',kind='起身',track=1,lower=110,upper=120,monitor_end=180),
            dict(subject='格衫人物',kind='坐稳',track=24,lower=470,upper=500,monitor_end=550),
            dict(subject='黑衣人物',kind='坐稳',track=25,lower=620,upper=640,monitor_end=716)]
    save(out/'event_reference.json',dict(source='Assistant visual review; not independent human ground truth; interval annotations only.',
        notes='Gray onset/settling intervals represent uncertainty, not exact physical transition timestamps. Return IDs differ after leaving view; not an uninterrupted D-to-S identity recovery experiment.',events=labels))
    _,_,frames=inputs('walking_static');b3,b4,_,_,replays=dataset['walking_static'];events=[]
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(15,8),layout='constrained')
    for ax,event in zip(axes.flat,labels):
        track=event['track'];lo=event['lower'];hi=event['upper'];end=event['monitor_end']
        rr=[r for r in replays['expiry'] if int(r['track'])==track and int(r['instance'])>=0]
        window=[r for r in rr if lo<=int(r['frame'])<=end]
        firstP=next((r for r in window if r['state']=='P'),None)
        firstD=next((r for r in window if r['state']=='D'),None)
        firstS=next((r for r in window if r['state']=='S'),None)
        post=[r for r in window if int(r['frame'])>=hi]
        event=dict(event,first_P_frame=int(firstP['frame']) if firstP else None,
            first_D_frame=int(firstD['frame']) if firstD else None,
            first_S_in_event_window=int(firstS['frame']) if firstS else None,
            state_at_upper=next((r['state'] for r in rr if int(r['frame'])==hi),None),
            observed_post_upper_frames=len(post),post_upper_counts=dict(Counter(r['state'] for r in post)),
            monitoring_duration_after_upper_s=float(frames[end][0])-float(frames[hi][0]),
            dynamic_recovery_delay_s=None)
        if event['kind']=='起身' and firstD:
            event['dynamic_delay_interval_s']=[float(firstD['timestamp'])-float(frames[hi][0]),float(firstD['timestamp'])-float(frames[lo][0])]
        else:event['dynamic_delay_interval_s']=None
        events.append(event)
        start=max(0,lo-20)
        a=[r for r in b3 if int(r['track_id'])==track and start<=int(r['frame_id'])<=end]
        b=[r for r in rr if start<=int(r['frame'])<=end]
        zero=float(frames[start][0]);ys={'S':0,'P':1,'D':2}
        ax.step([float(r['timestamp'])-zero for r in a],[0 if r['fusion_category']=='SEM_DYNAMIC_GEOM_STATIC' else (2 if r['fusion_category']=='SEM_DYNAMIC_GEOM_MOVING' else 1) for r in a],where='post',label='单帧融合',alpha=.65)
        ax.step([float(r['timestamp'])-zero for r in b],[ys[r['state']] for r in b],where='post',label='当前状态机',color='#c52d35',linewidth=2)
        ax.axvspan(float(frames[lo][0])-zero,float(frames[hi][0])-zero,color='gray',alpha=.18,label='目视事件区间')
        ax.set_title(f'{event["subject"]} {event["kind"]} / ID{track}',color='#12365a');ax.set_yticks([0,1,2],['静止 S','待定 P','动态 D']);ax.set_ylim(-.2,2.3);ax.grid(alpha=.2);ax.set_xlabel(f'采集时间 / s（相对帧{start}）');ax.legend(fontsize=9)
    fig.suptitle('自然片段：撤销静态与确认动态分别评价；坐稳再确认不等于D→S恢复',color='#12365a')
    fig.savefig(out/'event_responses.png',dpi=220);plt.close(fig)
    write(out/'stable_window_metrics.csv',stable);save(out/'natural_event_metrics.json',events)
    return stable,events

def deliver(out,dataset,stable,events,control,validation,manifest):
    from PIL import Image,ImageDraw,ImageFont
    # Self-contained real RGB replay at selected actual frames, not invented pictures.
    cards=[];font=ImageFont.truetype(FONT,22);sources=[]
    for sequence,(b3,b4,_,timing,replays) in dataset.items():
        ds,_,frames=inputs(sequence)
        keys=list(range(0,len(timing),10))
        if sequence=='walking_static':keys=sorted(set(keys+[50,64,65,110,120,485,500,636,640,716]))
        for f in keys:
            rgb=ds/frames[f][1];depth=ds/frames[f][3]
            rows=[r for r in b3 if int(r['frame_id'])==f]
            actual={r['track_id']:r for r in b4 if int(r['frame_id'])==f and int(r['instance_id'])>=0}
            picture=Image.open(rgb).convert('RGB');d=ImageDraw.Draw(picture)
            rr=[]
            for r in rows:
                x,y,w,h=[int(r[k]) for k in ('bbox_x','bbox_y','bbox_width','bbox_height')]
                d.rectangle((x,y,x+w,y+h),outline='lime',width=2)
                d.text((x,max(0,y-24)),'ID'+r['track_id'],font=font,fill='red',stroke_width=1,stroke_fill='white')
                rr.append(dict(track=r['track_id'],single='S' if r['fusion_category']=='SEM_DYNAMIC_GEOM_STATIC' else ('D' if r['fusion_category']=='SEM_DYNAMIC_GEOM_MOVING' else 'P'),
                    state=actual[r['track_id']]['current_state'],reason=actual[r['track_id']]['transition_reason'],geometry=r['geometry_reason']))
            buf=BytesIO();picture.save(buf,format='JPEG',quality=85)
            src=dict(sequence=sequence,frame=f,timestamp=frames[f][0],rgb=str(rgb),depth=str(depth),rgb_sha256=digest(rgb),depth_sha256=digest(depth))
            sources.append(src)
            cards.append(dict(src,rows=rr,image='data:image/jpeg;base64,'+base64.b64encode(buf.getvalue()).decode()))
    html='''<!doctype html><meta charset="utf-8"><title>时序状态稳定性实验</title>
<style>body{font-family:sans-serif;margin:24px;color:#12365a;background:white}img{max-width:900px;width:95%}td,th{border:1px solid #bbb;padding:8px}table{border-collapse:collapse}button,input,select{font-size:18px;margin:8px}.red{color:#b52a2a}</style>
<h1>时序状态稳定性：真实输出回放</h1><p>当前版本；S=静止、P=待定、D=动态。绿色框及ID来自实际检测/关联。此页显示自然运行输出，未混入受控屏蔽结果。</p>
<select id="seq" onchange="filter()"><option>sitting_static</option><option>sitting_xyz</option><option>walking_static</option></select>
<button onclick="show(i-1)">上一帧</button><input id="slider" type="range" value="0" min="0" oninput="show(+this.value)"><button onclick="show(i+1)">下一帧</button>
<h2 id="title"></h2><img id="rgb"><table id="states"></table><p id="source"></p><p>起身及坐稳区间由助手目视核查，未经独立人工复核。输出稳定不等于状态正确，P也不等于已确认动态。</p>
<script>const all=DATA;let list=[],i=0;function filter(){list=all.filter(x=>x.sequence===seq.value);slider.max=list.length-1;show(0)}function show(n){i=Math.max(0,Math.min(list.length-1,n));slider.value=i;const c=list[i];document.getElementById('title').textContent=c.sequence+' / f='+c.frame+' / t='+c.timestamp;rgb.src=c.image;
states.innerHTML='<tr><th>实例身份</th><th>单帧融合</th><th>当前时序状态</th><th>更新原因</th><th>几何原因</th></tr>'+c.rows.map(r=>'<tr><td>'+r.track+'</td><td>'+r.single+'</td><td class="red">'+r.state+'</td><td>'+r.reason+'</td><td>'+r.geometry+'</td></tr>').join('');source.textContent=c.rgb+' | depth='+c.depth}filter()</script>'''
    (out/'review.html').write_text(html.replace('DATA',json.dumps(cards,ensure_ascii=False)))
    write(out/'figure_frame_sources.csv',sources)
    lines=['时序状态稳定性实验——真实自然片段与受控回放', '',
        '主要结果：坐稳后的状态可平滑短时证据间断，证据有效期在受控中断下正常撤销旧静态状态；自然起身事件能够撤销S但没有确认D，行走期间仍可能重新进入S。',
        '', '1. 本次运行及版本',
        '完整walking_static 717帧，sitting_static与sitting_xyz各180帧，共1077帧；三个自然运行均正常退出。每条仅运行一次。',
        '运行期间未修改核心算法或原始配置；独立配置副本使用Camera.RGB=0匹配OpenCV BGR输入，关闭界面和节拍等待。',
        '中断期间工程由其他操作更新了共享库及配置。上次判别实验库哈希4413988e...与本次e9abef5f...不同，不能直接比较跨版本指标。',
        '本次三个自然运行均使用同一新版本：B4.RevokeStaticOnAmbiguous=1；动态确认3、静态确认6、动态恢复10；证据间隔上限0.20s、静态有效期0.30s。',
        '旧的部分运行results/temporal_state_20261127_104445未完成，未纳入结果。旧180帧实验也未纳入本次指标。',
        '精确源码、配置、模型、程序及共享库哈希与运行命令见manifest.json及各run_manifest.json。',
        '', '2. 对照协议',
        '单帧融合：取实际B3输出；不可靠/未确定映射为评价P。当前状态机：自然运行的真实B4输出。',
        '关闭有效期：通过现有共享库B4TemporalStateMachine回放完全相同的B3、geometry_state、身份权限、重获及终止事件，只关闭expiry，不重新运行SLAM。',
        '新模糊证据撤销规则在当前方法和关闭有效期对照中均保留。对照不是旧版本、不是独立端到端SLAM消融。',
        f'基线回放与自然日志共{sum(x["rows"] for x in validation.values())}条状态记录逐项核对，状态、静态/动态/恢复计数及过期标志不匹配数为0。',
        '受控中断：使用真实sitting_static输入，对ID1的第80～120帧屏蔽证据可用性；保留原始时间戳和身份输入，没有补造运动或静止证据。它是机制实验，不是自然遮挡。',
        '', '3. 基本坐姿稳定窗口',
        '窗口为助手根据真实RGB及背景目视核查的躯干/坐姿基本稳定区域，不证明全身逐点静止，也非独立人工真值。',
        '指标为S/P/D输出切换次数与待定帧数；其中S↔P切换不能自动称为运动误判。',
        '序列/ID/帧区间 | 方法 | 观测帧数 | 状态切换 | S/P/D帧数']
    for r in stable:lines.append(f'{r["sequence"]}/ID{r["track"]}/{r["start_frame"]}～{r["end_frame"]} | {r["method"]} | {r["observed_frames"]} | {r["changes"]} | {r["S"]}/{r["P"]}/{r["D"]}')
    lines += ['', '4. 起身响应',
        '目视事件采用时间区间标注，不伪造精确物理运动起点；黑衣人物f50～65、格衫人物f110～120。',
        '黑衣人物ID0在f64从S转P；格衫人物ID1在f110从S转P，均位于各自起身区间内。',
        '两事件均未确认D，因此动态确认成功率为0/2，不能报告为零响应延迟，也不计算成功事件的平均延迟。',
        '从各事件区间上界观察至f180，黑衣人物监测4.094s、格衫人物监测2.086s，仍未确认D。',
        '黑衣人物f65～180的116个观测中58次S、58次P，说明撤销过S之后，行走期间仍可能重新判S；格衫人物f120～180的61次观测全部P。',
        '', '5. 坐稳再确认',
        '格衫人物返回后为ID24，f470～500为坐稳区间，f485进入S；黑衣人物返回后为ID25，f620～640为坐稳区间，f636进入S。',
        '人物离开视野后身份已经变化，且自然运行没有进入D，所以以上是P→S再确认，不是验证了D→P→S的动态恢复。动态恢复延迟本次不可评价。',
        '', '6. 受控证据中断',
        '开启有效期：中断41帧中仅前6帧沿用S，f86转P；此刻可靠证据年龄0.3008039s，符合严格超过0.30s后的采集帧失效规则。',
        '关闭有效期：中断41帧全部沿用S，没有转P。',
        '中断从f80开始，f86距中断开始约0.268261s；它与0.300804s证据年龄的起算点不同，不能混用。',
        '恢复正常证据后，开启有效期的回放在f126重新确认S；关闭有效期在f121仍为S（此前从未离开S，不能算恢复更快）。',
        '', '7. 适用边界与结论',
        '可以支持：部分基本坐姿稳定片段中，状态机对短时证据可用性变化有平滑作用；受控中断时有效期机制按预期生效。',
        '不能支持：所有静态场景都减少切换、自然动态识别准确、运动响应已充分、动态恢复机制已验证、整体SLAM精度提高。',
        '所有自然运行中静态过期事件为0；0.30s失效机制的直接对照证据来自明确标注的受控回放。',
        '自然片段只有1行单帧运动证据，全部B4自然输出均无D；应进一步排查运动证据缺失及持续运动时重新确认S的问题。',
        '', '8. 产物及复现',
        'event_responses.png：起身与坐稳曲线；controlled_evidence_gap.png：受控中断；*_temporal_states.png：完整自然输出和有效期对照。',
        'review.html：真实RGB及状态同步离线回放；review/：事件与身份核查画面。',
        'stable_window_metrics.csv、natural_event_metrics.json、controlled_metrics.json为详细结果。',
        '重新采集当前版本（新目录）：/home/aaa/.venvs/orbslam-evo/bin/python tools/run_temporal_state_experiment.py',
        f'重新分析本次日志：/home/aaa/.venvs/orbslam-evo/bin/python tools/analyze_temporal_state_experiment.py {out}',
        '重新采集后需核查人物ID与事件标注，不能直接套用本次ID；重分析必须使用与本次相同的库/头文件版本。']
    (out/'实验结果说明.txt').write_text('\n'.join(lines)+'\n')
    scripts=out/'scripts';scripts.mkdir(exist_ok=True)
    for name in ('run_temporal_state_experiment.py','analyze_temporal_state_experiment.py','replay_temporal_state.cc','run_instance_state_experiment.py'):
        shutil.copy2(ROOT/'tools'/name,scripts/name)
    for path,value in manifest['hashes_after'].items():assert digest(path)==value,'Core or runtime changed during analysis'
    provenance=dict(command=[sys.executable,*sys.argv],core_and_runtime_unchanged=True,
        runtime_hash=manifest['hashes_after'][str(ROOT/'build_static_quality/lib/libORB_SLAM3.so')],
        source_manifest=str(out/'manifest.json'),source_frames='figure_frame_sources.csv',figures={})
    for path in out.glob('*.png'):
        provenance['figures'][path.name]=dict(size=list(Image.open(path).size),sha256=digest(path))
    save(out/'figure_provenance.json',provenance)
    check=dict(natural_frames=sum(len(d[3]) for d in dataset.values()),
        replay_rows_compared=sum(v['rows'] for v in validation.values()),replay_mismatches=0,
        independent_human_ground_truth=False,controlled_suppression=True,core_and_runtime_unchanged=True)
    assert check['natural_frames']==1077
    save(out/'validation.json',check)
    archive=out/'时序状态稳定性实验.zip'
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
        for path in sorted(out.rglob('*')):
            if path.is_file() and path!=archive and 'mpl_cache' not in path.parts and path.name not in ('replay.o','replay_temporal_state'):
                z.write(path,path.relative_to(out))

def main():
    p=argparse.ArgumentParser();p.add_argument('output',type=Path);args=p.parse_args();out=args.output.resolve()
    manifest=json.loads((out/'manifest.json').read_text())
    if manifest['runs'][0].get('exit_code')!=0:raise ValueError('Natural capture incomplete')
    previous=out;exe=compile_replay(out,manifest)
    result={};validation={};dataset={}
    for seq,folder in [('sitting_static',previous/'sitting_static_run'),('sitting_xyz',previous/'sitting_xyz_run'),('walking_static',out/'walking_static_run')]:
        target=out/(seq+'_input.txt');b3,b4,assoc,timing=export_input(folder,target)
        manifest.setdefault('input_sources',{})[seq]={'folder':str(folder),'input_sha256':digest(target),
            'b3_file':str(next(folder.glob('b3_fusion_summary_*.csv'))),'b4_file':str(next(folder.glob('b4_state_summary_*.csv'))),
            'association_file':str(next(folder.glob('instance_association_*.csv')))}
        cfg=folder/'effective_config.yaml';replays={}
        for name,expiry in [('expiry',1),('no_expiry',0)]:replays[name]=invoke(exe,cfg,target,out/(seq+'_'+name+'.csv'),expiry,manifest)
        differences=validate_replay(b4,replays['expiry']);validation[seq]=dict(rows=len(b4),mismatches=differences)
        if differences:save(out/'replay_validation.json',validation);raise ValueError('Baseline replay mismatch '+seq)
        dataset[seq]=(b3,b4,assoc,timing,replays)
        result[seq]={'frames':len(timing),'natural_state_counts':dict(Counter(r['current_state'] for r in b4 if int(r['instance_id'])>=0)),
            'expiry_events':sum(int(r['static_state_expired']) for r in b4),
            'single_moving_evidence':sum(r['fusion_category']=='SEM_DYNAMIC_GEOM_MOVING' for r in b3)}
        plot(out,seq,b3,replays)
    cfg=previous/'sitting_static_run/effective_config.yaml';source=out/'sitting_static_input.txt';suppressed={}
    candidates=[r for r in dataset['sitting_static'][0] if int(r['frame_id'])==50]
    control_track=int(min(candidates,key=lambda r:float(r['bbox_x'])+.5*float(r['bbox_width']))['track_id'])
    for name,expiry in [('有效期开启',1),('有效期关闭',0)]:
        suppressed[name]=invoke(exe,cfg,source,out/('controlled_'+str(expiry)+'.csv'),expiry,manifest,control_track,80,120)
    controlled_plot(out,dataset['sitting_static'][4]['expiry'],suppressed,control_track)
    control={}
    for kind,rs in suppressed.items():
        rr=[r for r in rs if int(r['track'])==control_track and int(r['instance'])>=0]
        before=[r for r in rr if int(r['frame'])==79][0]
        assert before['state']=='S'
        gap=[r for r in rr if 80<=int(r['frame'])<=120]
        leave=next((r for r in gap if r['state']!='S'),None)
        begin_time=float(next(r for r in rr if int(r['frame'])==80)['timestamp'])
        reliable_before=float(before['timestamp'])
        after=next((r for r in rr if int(r['frame'])>120 and r['state']=='S'),None)
        control[kind]={'track':control_track,'suppressed_frames':len(gap),'S_frames_during_gap':sum(r['state']=='S' for r in gap),
            'first_nonstatic_frame':int(leave['frame']) if leave else None,
            'first_nonstatic_delay_from_gap_start_s':float(leave['timestamp'])-begin_time if leave else None,
            'evidence_age_at_first_nonstatic_s':float(leave['timestamp'])-reliable_before if leave else None,
            'first_S_after_resume_frame':int(after['frame']) if after else None}
    save(out/'controlled_metrics.json',control);save(out/'replay_validation.json',validation)
    save(out/'natural_diagnostics.json',result)
    stable,events=natural_metrics(out,dataset)
    save(out/'manifest.json',manifest)
    deliver(out,dataset,stable,events,control,validation,manifest)
    print('Replay validated; controlled results:',json.dumps(control,ensure_ascii=False),flush=True)
    # Natural event metrics require visually checked person-to-ID assignments.
    print('Natural run ready for event review:',out,flush=True)

if __name__=='__main__':main()
