#!/usr/bin/env python3
"""Render actual YOLO/A3 component replay records into report figures and an offline viewer."""
import argparse
import base64
from collections import Counter, defaultdict
import csv
import io
import json
import math
from pathlib import Path
from PIL import Image, ImageDraw, ImageFilter, ImageFont
import numpy as np

FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLD='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
PALETTE=['#00a6b5','#eb8034','#8661c1','#da5367','#408654','#427dde','#b69617','#b4508c']
STATUS={'NEW_TRACK':'新建轨迹','CONTINUOUS_CONFIRMED':'连续关联确认','REACQUIRED':'重关联','AMBIGUOUS':'关联歧义'}
INK='#243746'; MUTED='#536977'

def label(im,xy,s,size=24,fill=INK,bold=False):
    ImageDraw.Draw(im).text(xy,s,font=ImageFont.truetype(BOLD if bold else FONT,size),fill=fill)

def color(t): return PALETTE[int(t)%len(PALETTE)]

def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args()
    run=a.run.resolve(); meta=json.loads((run/'manifest.json').read_text())
    if not (run/'exit_code.txt').exists() or (run/'exit_code.txt').read_text().strip()!='0':
        raise RuntimeError('Replay must finish successfully before rendering')
    frames=list(csv.DictReader((run/'frames.csv').open()))
    rows=list(csv.DictReader((run/'instances.csv').open()));by=defaultdict(list)
    for r in rows:by[int(r['frame_id'])].append(r)
    for k in by:by[k].sort(key=lambda r:int(r['track_id']))
    output=run/'figures';output.mkdir(exist_ok=True)
    n=len(frames)

    def raw(f):return Image.open(Path(meta['sequence'])/frames[f]['rgb']).convert('RGB')

    def render(f,mode='track',trail=False,focus=None):
        im=raw(f);overlay=Image.new('RGBA',im.size)
        ordered=sorted(by[f],key=lambda r:r['track_id']==focus)
        for r in ordered:
            mask=Image.open(run/r['mask']).convert('L')
            c=color(r['track_id'] if mode=='track' else r['instance_id'])
            layer=Image.new('RGBA',im.size,c);layer.putalpha(mask.point(lambda v:int(v*.30)))
            overlay=Image.alpha_composite(overlay,layer)
            edge=np.asarray(mask,dtype=np.int16)-np.asarray(mask.filter(ImageFilter.MinFilter(3)),dtype=np.int16)
            rim=Image.new('RGBA',im.size,c);rim.putalpha(Image.fromarray(np.clip(edge,0,255).astype('uint8')))
            overlay=Image.alpha_composite(overlay,rim)
        im=Image.alpha_composite(im.convert('RGBA'),overlay).convert('RGB');d=ImageDraw.Draw(im)
        if trail:
            for r in by[f]:
                points=[]
                for k in range(max(0,f-18),f+1):
                    old=next((q for q in by[k] if q['track_id']==r['track_id']),None)
                    if old:points.append((float(old['x'])+float(old['w'])/2,float(old['y'])+float(old['h'])/2))
                    elif len(points)>1:d.line(points,fill=color(r['track_id']),width=3);points=[]
                if len(points)>1:d.line(points,fill=color(r['track_id']),width=3)
        for r in ordered:
            c=color(r['track_id'] if mode=='track' else r['instance_id']);x,y,w,h=[int(r[k]) for k in ['x','y','w','h']]
            d.rectangle((x,y,x+w,y+h),outline=c,width=2)
            name=(f"ID {r['track_id']}" if mode=='track' else f"person {float(r['confidence']):.2f}")
            font=ImageFont.truetype(BOLD,17);bounds=d.textbbox((0,0),name,font=font);tw=bounds[2]+12
            yy=max(0,y-28);xx=min(x,640-tw)
            d.rectangle((xx,yy,xx+tw,yy+27),fill=c);d.text((xx+5,yy+1),name,font=font,fill='white')
        return im

    # Pick a representative window by persistent confirmed IDs, not by claimed identity accuracy.
    candidates=[]
    for start in range(5,max(6,n-45)):
        ids=[set(r['track_id'] for r in by[k] if r['status']=='CONTINUOUS_CONFIRMED') for k in [start,start+20,start+40]]
        common=set.intersection(*ids)
        min_width=min((int(r['w']) for k in [start,start+20,start+40] for r in by[k]),default=0)
        candidates.append((len(common),min_width,-start))
    start=-max(candidates)[2] if candidates else 0
    selected=[start,min(start+20,n-1),min(start+40,n-1)];hero=selected[1]
    t0=float(frames[0]['timestamp'])

    # Figure 1: image, actual instance masks, segmentation overlay.
    fig=Image.new('RGB',(1984,680),'white')
    label(fig,(24,15),'YOLO11-seg 实例分割可视化',32,bold=True)
    label(fig,(24,64),f"TUM fr3_walking_xyz · 帧 {hero} · t={float(frames[hero]['timestamp'])-t0:.3f} s",22,fill=MUTED)
    masks=Image.new('RGB',(640,480),'#17242c')
    for r in by[hero]:masks.paste(color(r['instance_id']),(0,0,640,480),Image.open(run/r['mask']).convert('L'))
    for x,title,pic in [(16,'(a) 原始 RGB 图像',raw(hero)),(672,'(b) 逐实例分割掩膜',masks),(1328,'(c) 掩膜、检测框与置信度',render(hero,'detection'))]:
        label(fig,(x,105),title,23,bold=True);fig.paste(pic,(x,150))
    label(fig,(20,642),'颜色区分当前帧的检测实例；类别先验不代表目标实际运动状态。',21,fill=MUTED)
    fig.save(output/'01_yolo_instance_segmentation.png',dpi=(300,300))

    # Figure 2: temporal identity examples with actual manager-generated IDs.
    fig=Image.new('RGB',(1984,745),'white')
    label(fig,(24,15),'A3 可信实例身份关联：跨帧一致性展示',32,bold=True)
    label(fig,(24,65),'同一轨迹 ID 使用相同颜色；线段表示最近 19 帧的检测框中心轨迹。',22,fill=MUTED)
    for i,f in enumerate(selected):
        x=16+656*i;label(fig,(x,106),f"帧 {f}  |  t={float(frames[f]['timestamp'])-t0:.3f} s",23,bold=True)
        fig.paste(render(f,trail=True),(x,150))
        details=' / '.join(f"ID {r['track_id']}：{STATUS[r['status']]}" for r in by[f])
        label(fig,(x,640),details,19)
    label(fig,(20,692),'仅展示真实组件输出；局部 ID 连续不等于已证明全序列无身份切换，也不表示运动状态。',21,fill=MUTED)
    fig.save(output/'02_a3_temporal_identity.png',dpi=(300,300))

    # Figure 3: report-ready dashboard snapshot.
    fig=Image.new('RGB',(1600,1000),'#f4f7fa');dd=ImageDraw.Draw(fig)
    dd.rectangle((0,0,1600,125),fill='#183a52')
    label(fig,(30,20),'YOLO 实例分割与 A3 可信身份关联',32,fill='white',bold=True)
    label(fig,(30,73),'真实序列组件回放  /  TUM fr3_walking_xyz  /  A3 关联模式',22,fill='#dce8ee')
    label(fig,(30,144),f"帧 {hero} / {n-1} · 相对时间 {float(frames[hero]['timestamp'])-t0:.3f} s",25,bold=True)
    fig.paste(render(hero,trail=True).resize((960,720)),(30,195))
    label(fig,(1020,150),'当前实例关联结果',27,bold=True)
    for i,r in enumerate(by[hero][:3]):
        y=205+i*225;dd.rounded_rectangle((1015,y,1570,y+208),radius=12,fill='white',outline='#d1dee7')
        label(fig,(1032,y+9),f"轨迹 ID {r['track_id']} · person",25,fill=color(r['track_id']),bold=True)
        label(fig,(1032,y+52),STATUS[r['status']],23)
        cost=float(r['cost']);margin=min(float(r['row_margin']),float(r['column_margin']))
        margin_text=f'{margin:.3f}' if math.isfinite(margin) else '无次优候选'
        label(fig,(1032,y+91),f"关联代价 {cost:.3f}   裕度 {margin_text}",19)
        label(fig,(1032,y+126),f"光流支持 {r['flow_support']}   深度可用 {'是' if r['depth_available']=='1' else '否'}",20)
        label(fig,(1032,y+162),f"状态继承 {'允许' if r['inherit']=='1' else '禁止'}   几何配对 {'允许' if r['geometry_pair']=='1' else '禁止'}",20)
    label(fig,(30,942),'掩膜与 ID 来自实际 YOLO/A3；未运行 B2/B3/B4、相机位姿估计或地图构建。',21,fill=MUTED)
    fig.save(output/'03_yolo_a3_dashboard.png',dpi=(300,300))
    fig.save(output/'03_yolo_a3_dashboard.pdf','PDF',resolution=180)

    # Actual examples of controlled permissions, including a rejected ambiguous match.
    examples=[]
    for status in ['NEW_TRACK','AMBIGUOUS','REACQUIRED']:
        rr=next((r for r in rows if r['status']==status),None)
        if rr:examples.append(rr)
    fig=Image.new('RGB',(1984,790),'white')
    label(fig,(24,15),'A3 关联可信度与历史继承权限控制',32,bold=True)
    label(fig,(24,65),'选择真实出现的新建、歧义和重关联事件，展示保守授权行为。',22,fill=MUTED)
    for i,r in enumerate(examples):
        x=16+656*i;f=int(r['frame_id'])
        label(fig,(x,106),f"帧 {f} · ID {r['track_id']} · {STATUS[r['status']]}",22,bold=True)
        fig.paste(render(f,focus=r['track_id']),(x,150))
        label(fig,(x,642),f"状态继承：{'允许' if r['inherit']=='1' else '禁止'}  |  几何配对：{'允许' if r['geometry_pair']=='1' else '禁止'}",21)
        label(fig,(x,681),r['reason'],18,fill=MUTED)
    label(fig,(20,740),'事件来源：instances.csv。歧义事件的新 ID 及禁止继承均由实际 A3 实现产生。',21,fill=MUTED)
    fig.save(output/'04_a3_permission_events.png',dpi=(300,300))

    # Browser replay: images embedded, no server/network dependency.
    playback=[]
    for f in range(n):
        buf=io.BytesIO();render(f,trail=True).save(buf,format='JPEG',quality=85)
        entries=[]
        for r in by[f]:
            def number(k):
                v=float(r[k]);return round(v,4) if math.isfinite(v) else None
            entries.append({'id':r['track_id'],'color':color(r['track_id']),'status':STATUS[r['status']],
                'confidence':number('confidence'),'cost':number('cost'),'row':number('row_margin'),'column':number('column_margin'),
                'flow':r['flow_support'],'depth':r['depth_available']=='1','inherit':r['inherit']=='1','pair':r['geometry_pair']=='1','reason':r['reason']})
        playback.append({'id':f,'time':round(float(frames[f]['timestamp'])-t0,3),'image':'data:image/jpeg;base64,'+base64.b64encode(buf.getvalue()).decode(),'instances':entries})
    html='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>YOLO 与 A3 实际输出回放</title>
<style>body{margin:0;background:#f4f7fa;color:#243746;font:16px system-ui,sans-serif}header{background:#183a52;color:white;padding:24px 32px}h1{margin:0 0 10px;font-size:26px}main{max-width:1440px;margin:24px auto;padding:0 20px}.layout{display:grid;grid-template-columns:minmax(0,2fr) minmax(280px,1fr);gap:24px}img{width:100%;display:block}article{background:white;padding:16px;margin:0 0 12px;border-radius:10px}h2{font-size:20px;margin:0 0 12px}p{line-height:1.7;margin:6px 0}.controls{display:flex;gap:16px;align-items:center;margin:20px 0}input{flex:1}button{padding:10px 20px;font:inherit;cursor:pointer}small{color:#536977;line-height:1.8}#position{min-width:240px}@media(max-width:800px){.layout{grid-template-columns:1fr}.controls{flex-wrap:wrap}}</style>
<header><h1>YOLO 实例分割与 A3 可信身份关联</h1>真实序列组件回放 · TUM fr3_walking_xyz · A3 模式</header><main>
<div class="controls"><button id="play">播放</button><input id="frame" aria-label="选择图像帧" type="range" min="0" max="MAXFRAME" value="HERO"><span id="position"></span></div>
<div class="layout"><section><img id="image" alt="实际实例掩膜、轨迹ID和检测框中心轨迹"><p>相同颜色表示相同轨迹 ID，线段为最近 19 帧的检测框中心轨迹。</p></section><section><h2>当前实例关联结果</h2><div id="records"></div></section></div>
<small>本页面展示已有 C++ YOLO/A3 组件的实际输出，并非实时摄像头。未运行 B2/B3/B4、位姿估计及建图；关联确认不等于运动判断或人工身份真值。</small></main>
<script>const frames=DATA;const slider=document.getElementById('frame');const yes=v=>v?'允许':'禁止';const num=v=>v===null?'无':v.toFixed(3);function draw(){const f=frames[+slider.value];document.getElementById('position').textContent=`帧 ${f.id} / ${frames.length-1} · ${f.time.toFixed(3)} s`;document.getElementById('image').src=f.image;document.getElementById('records').innerHTML=f.instances.map(r=>`<article><h2 style="color:${r.color}">轨迹 ID ${r.id} · person</h2><p>${r.status} · 检测置信度 ${num(r.confidence)}</p><p>关联代价 ${num(r.cost)}</p><p>行裕度 ${num(r.row)} / 列裕度 ${num(r.column)}</p><p>光流支持 ${r.flow} / 深度可用 ${r.depth?'是':'否'}</p><p>状态继承 ${yes(r.inherit)} / 几何配对 ${yes(r.pair)}</p><small>${r.reason}</small></article>`).join('')||'<article>本帧没有受管理实例</article>';}slider.addEventListener('input',draw);let timer=null;document.getElementById('play').onclick=function(){if(timer){clearInterval(timer);timer=null;this.textContent='播放';}else{this.textContent='暂停';timer=setInterval(()=>{slider.value=(+slider.value+1)%frames.length;draw();},125);}};draw();</script></html>'''
    html=html.replace('MAXFRAME',str(n-1)).replace('HERO',str(hero)).replace('DATA',json.dumps(playback,ensure_ascii=False,allow_nan=False))
    (run/'viewer.html').write_text(html,encoding='utf-8')
    summary={'frames':n,'instance_records':len(rows),'status_counts':dict(Counter(r['status'] for r in rows)),
        'selected_frames':selected,'dashboard_frame':hero,'scope':meta['scope'],'figures':sorted(x.name for x in output.iterdir())}
    (run/'visual_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    print(json.dumps(summary,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
