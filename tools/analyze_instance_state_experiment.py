#!/usr/bin/env python3
"""Blind review sheets and descriptive evaluation of real instance-state outputs.

Reference JSON must be image-reviewed; unknown/local-motion samples stay excluded.
This does not infer ground truth from sequence names or model predictions.
"""
import argparse
from collections import Counter
import csv
import hashlib
import json
import os
from pathlib import Path
import sys
import base64
from io import BytesIO
import shutil
import zipfile

from run_instance_state_experiment import SEQUENCES, inputs

FRAMES = list(range(20, 161, 20))
FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'

def read(path):
    with path.open() as f:return list(csv.DictReader(f))

def csvout(path,rows):
    if not rows:return
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def capture_rows(out,sequence):
    run=out/(sequence+'_run')
    b3=read(next(run.glob('b3_fusion_summary_*.csv')))
    b4=read(next(run.glob('b4_state_summary_*.csv')))
    return b3,{(r['frame_id'],r['instance_id'],r['track_id']):r for r in b4 if int(r['instance_id'])>=0}

def review(out):
    from PIL import Image,ImageDraw,ImageFont
    font=ImageFont.truetype(FONT,17)
    for sequence in SEQUENCES:
        dataset,_,rows=inputs(sequence)
        b3,_=capture_rows(out,sequence)
        canvas=Image.new('RGB',(1280,70+8*290),'white');d=ImageDraw.Draw(canvas)
        d.text((10,8),sequence+'：中心帧前后5帧盲核查；框来自实际YOLO；不显示判别输出',font=font,fill='#12365a')
        for j,frame in enumerate(FRAMES):
            y=65+j*290
            for k,f in enumerate((frame-5,frame,frame+5)):
                im=Image.open(dataset/rows[f][1]).convert('RGB').resize((400,300))
                # 0.6 scaling keeps full RGB aspect; label areas do not cover scene.
                im=im.resize((360,270))
                x=180+k*365;canvas.paste(im,(x,y));d.text((x,y),str(f),font=font,fill='red')
                if k==1:
                    for r in b3:
                        if int(r['frame_id'])!=frame:continue
                        bx,by,bw,bh=[float(r[n])*.5625 for n in ('bbox_x','bbox_y','bbox_width','bbox_height')]
                        d.rectangle((x+bx,y+by,x+bx+bw,y+by+bh),outline='#00ff00',width=2)
                        d.text((x+bx,y+by), 'i'+r['instance_id'],font=font,fill='red',stroke_width=1,stroke_fill='white')
            d.text((5,y+30),f'中心帧 {frame}',font=font,fill='black')
            d.text((5,y+65),rows[frame][0],font=font,fill='black')
        canvas.save(out/'review'/(sequence+'_triplets.png'))

def evaluate(out, references):
    ref=json.loads(references.read_text())
    evaluated=[];all_outputs=[];diagnostics=[]
    for sequence in SEQUENCES:
        dataset,assoc,frames=inputs(sequence)
        b3,b4=capture_rows(out,sequence)
        assert len({(r['frame_id'],r['instance_id'],r['track_id']) for r in b3})==len(b3)
        reasons=Counter()
        for r in b3:
            assert abs(float(r['timestamp'])-float(frames[int(r['frame_id'])][0]))<1e-6
            key=(r['frame_id'],r['instance_id'],r['track_id'])
            if key not in b4:raise ValueError('Missing B4 row '+str(key))
            state=b4[key]['current_state']
            assert state in ('S','D','P')
            geo='S' if r['fusion_category']=='SEM_DYNAMIC_GEOM_STATIC' else ('D' if r['fusion_category']=='SEM_DYNAMIC_GEOM_MOVING' else 'P')
            # Confirm actual enum strings before using this mapping.
            if r['fusion_category'] not in ('SEM_DYNAMIC_GEOM_STATIC','SEM_DYNAMIC_GEOM_MOVING','SEM_DYNAMIC_GEOM_UNCERTAIN','FUSION_UNRELIABLE'):
                raise ValueError('Unexpected fusion enum '+r['fusion_category'])
            item=dict(sequence=sequence,frame=int(r['frame_id']),timestamp=r['timestamp'],
                instance=int(r['instance_id']),track_id=int(r['track_id']),
                bbox_x=r['bbox_x'],bbox_y=r['bbox_y'],bbox_width=r['bbox_width'],bbox_height=r['bbox_height'],
                single_frame=geo,temporal=state,geometry_reason=r['geometry_reason'],
                raw_residual=r['raw_r3d_median'],normalized_residual=r['norm_r3d_median'],
                state_reason=b4[key]['transition_reason'],rgb=str(dataset/frames[int(r['frame_id'])][1]),
                depth=str(dataset/frames[int(r['frame_id'])][3]))
            all_outputs.append(item);reasons[r['geometry_reason']]+=1
            if item['frame'] in FRAMES:
                label=ref['labels'][sequence][str(item['frame'])][str(item['instance'])]
                evaluated.append(dict(item,reference=label['state'],subject=label['subject'],reference_note=label['note']))
        diagnostics.append(dict(sequence=sequence,instance_outputs=len(b3),
            geometry_reasons=dict(reasons),single_frame_counts=dict(Counter(x['single_frame'] for x in all_outputs if x['sequence']==sequence)),
            temporal_counts=dict(Counter(x['temporal'] for x in all_outputs if x['sequence']==sequence))))
    csvout(out/'all_instance_outputs.csv',all_outputs);csvout(out/'reviewed_samples.csv',evaluated)
    summary=[]
    for sequence in (*SEQUENCES,'ALL'):
        sample=[r for r in evaluated if (sequence=='ALL' or r['sequence']==sequence) and r['reference'] in ('S','D')]
        for method,key in [('语义直接判动态','semantic'),('单帧几何融合','single_frame'),('完整时序方法','temporal')]:
            counts=Counter((r['reference'],'D' if key=='semantic' else r[key]) for r in sample)
            ns=sum(r['reference']=='S' for r in sample);nd=len(sample)-ns
            n=len(sample);pending=sum(v for (a,b),v in counts.items() if b=='P')
            correct=counts['S','S']+counts['D','D']
            summary.append(dict(sequence=sequence,method=method,N=n,reference_S=ns,reference_D=nd,
                S_to_S=counts['S','S'],S_to_D=counts['S','D'],S_to_P=counts['S','P'],
                D_to_S=counts['D','S'],D_to_D=counts['D','D'],D_to_P=counts['D','P'],
                static_false_dynamic_rate=counts['S','D']/ns if ns else None,
                moving_false_static_rate=counts['D','S']/nd if nd else None,
                pending_rate=pending/n if n else None,decision_coverage=(n-pending)/n if n else None,
                correct_decision_yield=correct/n if n else None,
                accuracy_on_decided=correct/(n-pending) if n>pending else None))
    csvout(out/'metrics.csv',summary)
    (out/'metrics.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False))
    (out/'diagnostics.json').write_text(json.dumps(diagnostics,indent=2,ensure_ascii=False))
    render(out,evaluated,summary)
    html_review(out,evaluated)
    report(out,evaluated,summary,diagnostics,references)
    print(json.dumps([r for r in summary if r['sequence']=='ALL'],indent=2,ensure_ascii=False))

def render(out,samples,summary):
    os.environ.setdefault('MPLCONFIGDIR',str(out/'mpl_cache'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    from PIL import Image,ImageDraw,ImageFont
    prop=FontProperties(fname=FONT);plt.rcParams['font.family']=prop.get_name()
    plt.rcParams['axes.unicode_minus']=False
    fig,axes=plt.subplots(1,3,figsize=(15,4.5),layout='constrained')
    aggregate=[r for r in summary if r['sequence']=='ALL']
    for ax,r in zip(axes,aggregate):
        mat=[[r['S_to_S'],r['S_to_D'],r['S_to_P']],[r['D_to_S'],r['D_to_D'],r['D_to_P']]]
        ax.imshow(mat,cmap='Blues',vmin=0,vmax=max(x['reference_S'] for x in aggregate))
        for i in range(2):
            for j in range(3):ax.text(j,i,str(mat[i][j]),ha='center',va='center',fontsize=18,color='red')
        ax.set_xticks([0,1,2],['静止 S','动态 D','待定 P']);ax.set_yticks([0,1],['基本静止','明显运动'])
        ax.set_title(r['method'],color='#12365a',fontsize=14);ax.set_xlabel('实际输出');ax.set_ylabel('目视参考标签')
    fig.suptitle('实例运动状态判别：初步目视参考评价（检测条件下；未经独立人工复核）',color='#12365a',fontsize=15)
    fig.savefig(out/'confusion_matrices.png',dpi=220);plt.close(fig)
    fig,ax=plt.subplots(figsize=(12,5),layout='constrained')
    import numpy as np
    x=np.arange(3);w=.23
    for j,(field,title,color) in enumerate([('static_false_dynamic_rate','静止误判动态率','#db4545'),('moving_false_static_rate','运动误判静止率','#d9a52e'),('pending_rate','待定比例','#6d8299')]):
        values=[r[field]*100 for r in aggregate]
        bars=ax.bar(x+(j-1)*w,values,w,label=title,color=color)
        ax.bar_label(bars,fmt='%.1f%%',padding=3)
    ax.set_xticks(x,[r['method'] for r in aggregate]);ax.set_ylabel('比例（%）');ax.set_ylim(0,113);ax.legend()
    ax.set_title('错误与待定同时报告；低误判不等于高判别能力',color='#12365a',fontsize=16)
    fig.savefig(out/'metrics_comparison.png',dpi=220);plt.close(fig)
    # All sampled detections are visible, including ambiguous labels.
    for sequence in SEQUENCES:
        rows=[r for r in samples if r['sequence']==sequence]
        canvas=Image.new('RGB',(2560,120+len(FRAMES)*510),'white');draw=ImageDraw.Draw(canvas)
        font=ImageFont.truetype(FONT,25)
        draw.text((15,15),sequence+' | 蓝：参考标签；红：实际输出；局部动作/边界遮挡保留为U',font=font,fill='#12365a')
        for j,f in enumerate(FRAMES):
            rs=[r for r in rows if r['frame']==f]
            if not rs:continue
            im=Image.open(rs[0]['rgb']).convert('RGB').resize((640,480));d=ImageDraw.Draw(im)
            for r in rs:
                bx,by,bw,bh=[int(float(r[k])) for k in ('bbox_x','bbox_y','bbox_width','bbox_height')]
                d.rectangle((bx,by,bx+bw,by+bh),outline='lime',width=3)
                d.text((bx,max(0,by-25)),str(r['instance']),font=font,fill='red',stroke_width=1,stroke_fill='white')
            y=100+j*510;canvas.paste(im,(10,y))
            draw.text((675,y+5),f'帧 {f} | t={rs[0]["timestamp"]}',font=font,fill='#12365a')
            for k,r in enumerate(rs):
                text=f'i{r["instance"]} / ID{r["track_id"]} {r["subject"]}：参考={r["reference"]}；单帧={r["single_frame"]}；时序={r["temporal"]}'
                draw.text((675,y+60+k*155),text,font=font,fill='#12365a')
                draw.text((675,y+100+k*155),r['geometry_reason']+' | '+r['reference_note'],font=font,fill='#b52a2a')
        canvas.save(out/(sequence+'_reviewed.png'),dpi=(200,200))
    # Compact PPT figure: all selected examples have explicit actual-frame provenance.
    chosen=[('sitting_static',100),('sitting_xyz',120),('walking_static',80),('walking_xyz',60)]
    canvas=Image.new('RGB',(2800,1550),'white');d=ImageDraw.Draw(canvas)
    title=ImageFont.truetype(FONT,44);font=ImageFont.truetype(FONT,29);small=ImageFont.truetype(FONT,24)
    d.text((45,20),'实例运动状态判别：真实运行与初步目视参考对照',font=title,fill='#12365a')
    d.text((45,88),'S：静止；D：动态；P：待定；U：参考难判定。绿色框为实际检测结果。',font=font,fill='#12365a')
    provenance=[]
    for j,(sequence,frame) in enumerate(chosen):
        rows=[r for r in samples if r['sequence']==sequence and r['frame']==frame]
        im=Image.open(rows[0]['rgb']).convert('RGB').resize((640,480));dr=ImageDraw.Draw(im)
        for r in rows:
            bx,by,bw,bh=[int(float(r[k])) for k in ('bbox_x','bbox_y','bbox_width','bbox_height')]
            dr.rectangle((bx,by,bx+bw,by+bh),outline='lime',width=3)
            dr.text((bx,max(0,by-28)),'i'+str(r['instance']),font=font,fill='red',stroke_width=1,stroke_fill='white')
        x=45+j%2*1380;y=160+j//2*650
        d.text((x,y),f'{sequence} / f={frame}',font=font,fill='#12365a')
        canvas.paste(im,(x,y+50))
        for k,r in enumerate(rows):
            tx=x+660;ty=y+65+k*175
            d.text((tx,ty),f'i{r["instance"]} {r["subject"]}',font=font,fill='#12365a')
            d.text((tx,ty+40),f'参考 {r["reference"]} | 单帧 {r["single_frame"]} | 时序 {r["temporal"]}',font=font,fill='#b52a2a')
            d.text((tx,ty+85),r['geometry_reason'],font=small,fill='#b52a2a')
        d.text((x,y+545),'t='+rows[0]['timestamp'],font=small,fill='#12365a')
        provenance.extend(rows)
    d.text((45,1480),'短片段、单次运行；参考标签由助手目视核查，尚未经独立人工复核；不代表逐点运动真值。',font=small,fill='#12365a')
    canvas.save(out/'qualitative_examples.png',dpi=(220,220))
    (out/'qualitative_examples.json').write_text(json.dumps(provenance,indent=2,ensure_ascii=False))

def html_review(out,samples):
    from PIL import Image
    cards=[]
    for sequence in SEQUENCES:
        dataset,_,frames=inputs(sequence)
        for f in FRAMES:
            rows=[r for r in samples if r['sequence']==sequence and r['frame']==f]
            images=[]
            for k in (f-5,f,f+5):
                buf=BytesIO();Image.open(dataset/frames[k][1]).convert('RGB').save(buf,format='JPEG',quality=85)
                images.append('data:image/jpeg;base64,'+base64.b64encode(buf.getvalue()).decode())
            cards.append(dict(sequence=sequence,frame=f,rows=rows,images=images))
    template='''<!doctype html><meta charset="utf-8"><title>实例状态实验回放</title>
<style>body{font-family:sans-serif;margin:24px;background:white;color:#12365a}img{width:32.5%}table{border-collapse:collapse;width:100%}td,th{border:1px solid #ccc;padding:9px}button,select,input{font-size:18px;margin:8px}.red{color:#b52a2a}</style>
<h1>实例运动状态判别实验：真实RGB同步回放</h1><p>助手目视参考标签，未经独立人工复核。S=基本静止，D=明显运动，U=参考难判定；算法P=待定。语义基线对同一检测实例全部输出D。</p>
<button onclick="step(-1)">上一组</button><input id="slider" type="range" min="0" max="31" value="0" oninput="show(+this.value)"><button onclick="step(1)">下一组</button>
<h2 id="name"></h2><p>左：前5帧；中：中心帧；右：后5帧。请结合桌面等背景判断相机与人物运动。</p><div id="images"></div><table id="table"></table><p id="source"></p>
<script>const cards=CARDS;let index=0;function step(n){show(Math.max(0,Math.min(cards.length-1,index+n)))}
function show(i){index=i;slider.value=i;const c=cards[i];document.getElementById('name').textContent=c.sequence+' / f='+c.frame;
document.getElementById('images').innerHTML=c.images.map(src=>'<img src="'+src+'">').join('');
const head='<tr><th>实例/ID</th><th>人物</th><th>目视参考</th><th>单帧融合</th><th>完整时序</th><th>参考说明</th><th>几何原因</th></tr>';
document.getElementById('table').innerHTML=head+c.rows.map(r=>'<tr><td>'+r.instance+'/'+r.track_id+'</td><td>'+r.subject+'</td><td>'+r.reference+'</td><td>'+r.single_frame+'</td><td class="red">'+r.temporal+'</td><td>'+r.reference_note+'</td><td>'+r.geometry_reason+'</td></tr>').join('');
document.getElementById('source').textContent=c.rows.map(r=>'t='+r.timestamp+' | '+r.rgb+' | depth='+r.depth).join(' ; ')}show(0)</script>'''
    (out/'review.html').write_text(template.replace('CARDS',json.dumps(cards,ensure_ascii=False)))

def report(out,samples,summary,diagnostics,references):
    from PIL import Image
    manifest=json.loads((out/'manifest.json').read_text())
    aggregate=[r for r in summary if r['sequence']=='ALL']
    lines=['实例运动状态判别实验——当前配置初步测试结果',
        '', '结论：本次短片段测试支持基本静止实例的保留，但暴露了明显运动实例误判静止和大量待定问题。不能据此宣称运动判别方法已验证有效。',
        '', '1. 运行条件',
        '四条序列各取最初180帧，共720帧；每条仅运行一次。原始RGB与深度均实际送入当前SLAM程序。',
        '实际程序：build_static_quality/bin/ablation_sequence；共享库：build_static_quality/lib/libORB_SLAM3.so。',
        '模型：/home/aaa/models/yolo/yolo11s-seg.onnx。',
        '当前Mode3、background_mad、可靠性门控与B4有效期开启；AUC和StaticQuality关闭。全部算法阈值保留。',
        '独立配置副本Camera.RGB=0对应程序cv::imread的BGR输入；关闭界面、不等待时间戳。原始配置未覆盖。',
        f'分支：{manifest["branch"]}；提交：{manifest["commit"]}。源码有既有未提交改动，因此运行身份以配置和程序/库哈希为准。',
        '源码、模型、配置、可执行程序及共享库哈希见manifest.json与各run_manifest.json。',
        '', '2. 参考标注与评价口径',
        '固定抽取中心帧20、40、60、80、100、120、140、160，核查前后各5帧RGB及更长接触表。',
        '标签由助手目视核查；没有独立人工复核，也没有人物的物理运动真值。不得写成“人工真值测试集”。',
        'S=相对场景的躯干/坐姿基本稳定，不代表全身或所有特征点严格静止；D=明显起身、行走或整体姿态变化；U=局部动作、截断、重复检测或不确定。',
        f'共核查{len(samples)}个检测实例-时刻样本，其中S=18、D=21、U=24；主表仅评价39个S/D参考样本。',
        '统计条件为“已检测到的实例”，不包含检测漏检，不能称为端到端动态目标召回率。相邻样本相关，不进行显著性或置信区间推断。',
        '语义基线为对同一批实际检测实例直接赋D的规则基线；没有另跑硬掩膜SLAM。单帧方法取同一次运行中的B3输出；完整方法取B4最终状态。',
        'B3不可靠或不确定输出均映射P，仅表示本次评价中的无确定判别；它与B4待定状态的内部语义不完全相同。',
        '', '3. 汇总结果',
        '方法 | 基本静止参考：S/D/P | 明显运动参考：S/D/P | 静止误判动态率 | 运动误判静止率 | 待定比例 | 判定覆盖率']
    for r in aggregate:
        lines.append(f'{r["method"]} | {r["S_to_S"]}/{r["S_to_D"]}/{r["S_to_P"]} | {r["D_to_S"]}/{r["D_to_D"]}/{r["D_to_P"]} | '
            f'{r["static_false_dynamic_rate"]:.2%} | {r["moving_false_static_rate"]:.2%} | {r["pending_rate"]:.2%} | {r["decision_coverage"]:.2%}')
    lines += ['', '完整方法的基本静止参考18例中17例输出S、1例输出P；明显运动参考21例中12例输出S、9例输出P、0例输出D。',
        '这些结果只描述本次小规模参考样本，不代表完整序列或所有场景。待定也不能自动计为正确动态识别。',
        '', '4. 所有实际输出的诊断统计（未逐项标注，不计算准确率）',
        '序列 | 检测实例输出行数 | 单帧S/D/P | 时序S/D/P']
    for r in diagnostics:
        a=r['single_frame_counts'];b=r['temporal_counts']
        lines.append(f'{r["sequence"]} | {r["instance_outputs"]} | {a.get("S",0)}/{a.get("D",0)}/{a.get("P",0)} | {b.get("S",0)}/{b.get("D",0)}/{b.get("P",0)}')
    lines += ['', '5. 可核验的问题案例',
        'walking_static，帧80，黑衣人物：参考D，B3无确定判别、B4仍S，原因AMBIGUOUS_GEOMETRIC_EVIDENCE / UNRELIABLE_EVIDENCE_FREEZE。',
        'walking_xyz，帧60，格衫人物：参考D，B3和B4均S；原始三维残差中值约0.01505m，归一化中值0，日志为GEOMETRY_STATIC_EVIDENCE。',
        '两个案例说明：历史静态状态在不确定证据期间可能继续保留；部分可见运动仅产生较小的相邻帧残差并落入静态判定。',
        '当前静态原始残差阈值0.018m、动态进入计数3；全部未标注输出中，walking_xyz仅2行单帧动态证据，所有序列均未进入B4的D状态。',
        '尚不能仅凭本实验把根因归结为某一个阈值；位姿补偿、候选匹配、背景分布及跨帧时间尺度仍需单独核查。',
        '本次仅测量与分析，没有调整算法、阈值或覆盖已有结果。状态误判也不直接等于观测已经参与位姿优化或进入地图，后者需第四章的动作日志确认。',
        '', '6. 交付与复现',
        'confusion_matrices.png：主结果；metrics_comparison.png：错误与待定比例；qualitative_examples.png：典型真实画面；review.html：离线连续帧核查。',
        'metrics.csv/json：总体及分序列结果；reviewed_samples.csv：逐样本结果；reference_labels.json：参考标签及口径；all_instance_outputs.csv：全部输出。',
        'review/：不显示判别状态的核查图；*_reviewed.png：全部抽样实例；*_run/：真实轨迹、状态日志、配置与运行清单。',
        '重新采集（自动创建全新目录，不覆盖本次结果）：',
        '/home/aaa/.venvs/orbslam-evo/bin/python tools/run_instance_state_experiment.py',
        '重新分析本次数据：',
        f'/home/aaa/.venvs/orbslam-evo/bin/python tools/analyze_instance_state_experiment.py {out} --references {references.resolve()}',
        '新采集的数据应重新核查实例对应关系和参考标签，不能未经检查直接复用本次标签。',
        '', '下一步应优先独立复核标签，再检查运动证据漏检、静态判定条件及不确定期静态沿用；另用独立片段定标与测试。']
    (out/'实验结果说明.txt').write_text('\n'.join(lines)+'\n')
    scripts=out/'scripts';scripts.mkdir(exist_ok=True)
    for name in ('run_instance_state_experiment.py','analyze_instance_state_experiment.py'):
        shutil.copy2(Path(__file__).parent/name,scripts/name)
    source_rows=[]
    for sequence in SEQUENCES:
        dataset,assoc,frames=inputs(sequence)
        for i,row in enumerate(frames[:180]):
            source_rows.append(dict(sequence=sequence,frame=i,rgb_timestamp=row[0],rgb=str(dataset/row[1]),
                rgb_sha256=hashlib.sha256((dataset/row[1]).read_bytes()).hexdigest(),depth_timestamp=row[2],
                depth=str(dataset/row[3]),depth_sha256=hashlib.sha256((dataset/row[3]).read_bytes()).hexdigest()))
    csvout(out/'frame_sources.csv',source_rows)
    checks={'frames':len(source_rows),'reviewed_detections':len(samples),
        'evaluated_samples':sum(r['reference'] in ('S','D') for r in samples),
        'core_and_runtime_unchanged':manifest['core_and_runtime_unchanged'],
        'reference_is_independent_human_ground_truth':False,'runs':{}}
    for sequence in SEQUENCES:
        run=out/(sequence+'_run');timings=read(run/'frame_timing.csv')
        assert len(timings)==180 and int((run/'exit_code.txt').read_text())==0
        checks['runs'][sequence]=dict(frames=len(timings),exit_code=0,tracking_states=dict(Counter(r['state'] for r in timings)))
    for r in summary:
        assert sum(r[k] for k in ('S_to_S','S_to_D','S_to_P','D_to_S','D_to_D','D_to_P'))==r['N']
    assert checks['evaluated_samples']==39 and checks['core_and_runtime_unchanged']
    provenance={'reference_labels_sha256':hashlib.sha256(references.read_bytes()).hexdigest(),
        'metrics_sha256':hashlib.sha256((out/'metrics.csv').read_bytes()).hexdigest(),
        'command':[sys.executable,*sys.argv], 'source_manifest':str(out/'manifest.json'),
        'frame_sources':str(out/'frame_sources.csv'), 'png_files':{}}
    for path in out.glob('*.png'):
        provenance['png_files'][path.name]={'size':list(Image.open(path).size),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
    (out/'figure_provenance.json').write_text(json.dumps(provenance,indent=2,ensure_ascii=False))
    (out/'validation.json').write_text(json.dumps(checks,indent=2,ensure_ascii=False))
    archive=out/'实例运动状态判别实验.zip'
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
        for path in sorted(out.rglob('*')):
            if path.is_file() and path!=archive and 'mpl_cache' not in path.parts:
                z.write(path,path.relative_to(out))

def main():
    p=argparse.ArgumentParser();p.add_argument('output',type=Path);p.add_argument('--review',action='store_true');p.add_argument('--references',type=Path)
    args=p.parse_args();out=args.output.resolve()
    if args.review:review(out)
    if args.references:evaluate(out,args.references)

if __name__=='__main__':main()
