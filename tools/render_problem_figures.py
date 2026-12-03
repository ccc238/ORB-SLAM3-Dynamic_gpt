"""Chinese PPT figures from exporter CSVs and original RGB-D images only."""
import csv
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import zipfile

import numpy as np
from PIL import Image,ImageDraw,ImageFont,ImageFilter

FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLD='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
NAVY='#173a59';RED='#c92c36';GREEN='#00b95c';GRAY='#586b7c'
def text(im,xy,s,size=32,color=NAVY,bold=False):
    ImageDraw.Draw(im).text(xy,s,font=ImageFont.truetype(BOLD if bold else FONT,size),fill=color)
def load(path):
    with Path(path).open() as f:return list(csv.DictReader(f))
def group(rows,key='frame'):
    out=defaultdict(list)
    for r in rows:out[int(r[key])].append(r)
    return out
def overlay(im,mask,color=RED,alpha=.24):
    im=im.convert('RGBA');layer=Image.new('RGBA',im.size,color);layer.putalpha(mask.point(lambda v:int(v*alpha)))
    return Image.alpha_composite(im,layer).convert('RGB')
def drawkeys(im,rows,method='baseline',excluded=False):
    im=im.copy();d=ImageDraw.Draw(im)
    for r in rows:
        if r['method']!=method or (excluded and r['in_mask']=='1'):continue
        x,y=float(r['u']),float(r['v']);d.ellipse((x-2,y-2,x+2,y+2),fill=GREEN)
    return im
def place(canvas,pic,x,y,w,h):
    scale=min(w/pic.width,h/pic.height)
    resized=pic.resize((round(pic.width*scale),round(pic.height*scale)),Image.Resampling.LANCZOS)
    canvas.paste(resized,(int(x+(w-resized.width)/2),int(y+(h-resized.height)/2)))
def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def render(out):
    out=Path(out);manifest=json.loads((out/'manifest.json').read_text())
    (out/'matplotlib_cache').mkdir(exist_ok=True)
    os.environ['MPLCONFIGDIR']=str((out/'matplotlib_cache').resolve())
    os.environ['MPLBACKEND']='Agg'
    if len(manifest.get('runs',[]))!=2 or any(r.get('exit_code')!=0 for r in manifest['runs']):
        raise RuntimeError('Both actual captures must finish successfully')
    assets=out/'subfigures';assets.mkdir(exist_ok=True)
    metadata={}
    def save(pic,name,info):
        path=out/name;path.parent.mkdir(parents=True,exist_ok=True)
        pic.save(path,dpi=(300,300));info=dict(info)
        info.update({'output':str(path.resolve()),'sha256':digest(path),
            'render_command':f'{sys.executable} tools/create_problem_figures.py --render-only {out.resolve()}',
            'detector_config':str(out/'detector_bgr.yaml'),'manifest':str(out/'manifest.json')})
        path.with_suffix('.json').write_text(json.dumps(info,ensure_ascii=False,indent=2));metadata[name]=info
    runs={r['name']:r for r in manifest['runs']}
    def inputs(run_name,f):
        folder=out/run_name;rows=load(folder/'frames.csv');r=rows[f];run=runs[run_name]
        rgb=Path(run['dataset'])/r['rgb'];dep=Path(run['dataset'])/r['depth']
        return Image.open(rgb).convert('RGB'),{'frame':f,'timestamp':r['timestamp'],'rgb':str(rgb),'depth':str(dep),
            'rgb_sha256':digest(rgb),'depth_sha256':digest(dep),'capture_command':run['command']},r
    def depthplot(info):
        z=np.asarray(Image.open(info['depth']),dtype=float)/5000.
        valid=np.isfinite(z)&(z>0);a=np.clip(z/5,0,1)
        from matplotlib import colormaps
        rgb=(colormaps['viridis'](a)[...,:3]*255).astype('uint8');rgb[~valid]=0
        return Image.fromarray(rgb)

    # Problem 1: actual extractor run, with exact distinction of both filtering definitions.
    folder=out/'problem1_capture';features=group(load(folder/'features.csv'));inst=group(load(folder/'instances.csv'))
    hero=5;raw,info,row=inputs('problem1_capture',hero)
    mask=Image.open(folder/f'masks/{hero:04d}_union.png').convert('L')
    roi=(440,250,570,370)
    b=drawkeys(raw,features[hero]);c=drawkeys(overlay(raw,mask),features[hero],'masked_reextract')
    post=drawkeys(raw,features[hero],excluded=True)
    def local_count(method,postfilter=False):
        return sum(r['method']==method and roi[0]<=float(r['u'])<roi[2] and roi[1]<=float(r['v'])<roi[3]
            and not(postfilter and r['in_mask']=='1') for r in features[hero])
    local=[local_count('baseline'),local_count('baseline',True),local_count('masked_reextract')]
    save(raw,'subfigures/p1_A_rgb.png',dict(info,measurement='Original RGB, unchanged'))
    save(b,'subfigures/p1_B_project_orb.png',dict(info,measurement='Existing project ORBextractor without mask',counts=row))
    save(c,'subfigures/p1_C_masked_reextract.png',dict(info,measurement='Existing project ORBextractor with nonzero-excludes mask before octree',counts=row))
    save(post,'subfigures/p1_postfilter_same_features.png',dict(info,measurement='Offline exclusion of ORIGINAL keypoints by the same union mask; no re-extraction',count=row['postmask_kept']))
    crops=[]
    for name,pic,count in zip(['original','same_features_postfilter','masked_reextract'],[b,post,c],local):
        crop=pic.crop(roi);crops.append(crop)
        save(crop,'subfigures/p1_D_crop_'+name+'.png',dict(info,crop_xyxy=roi,feature_count=count,method=name))
    zoom=Image.new('RGB',(2400,900),'white')
    text(zoom,(35,15),'衣服纹理局部放大：原点集排除与工程掩膜重提取分别计数',39,bold=True)
    for i,(crop,caption) in enumerate(zip(crops,[f'原有 ORB：{local[0]} 点',f'原点集掩膜排除后：{local[1]} 点',f'带掩膜重提取：{local[2]} 点'])):
        x=30+i*790;text(zoom,(x,85),caption,31);place(zoom,crop,x,145,750,650)
    text(zoom,(35,829),'原始ROI为130×120像素；放大仅为显示。特征不等同于已验证的可靠地图观测。',27,color=GRAY)
    save(zoom,'subfigures/p1_D_zoom_comparison.png',dict(info,crop_xyxy=roi,counts=local,measurement='Actual keypoints, display enlargement only'))
    save(depthplot(info),'subfigures/p1_depth_0_to_5m.png',dict(info,measurement='Actual depth, factor=5000, viridis 0..5 m; invalid=black'))
    temporal=Image.new('RGB',(1920,630),'white')
    reviews=[]
    for i,f in enumerate([0,5,10]):
        pic,ii,_=inputs('problem1_capture',f);temporal.paste(pic,(i*640,60));text(temporal,(i*640+12,8),f"帧 {f} · {ii['timestamp']} s",23)
        reviews.append(ii)
    text(temporal,(12,560),'连续帧目视核查：坐姿与躯干位置基本保持，头部和手臂存在局部动作。',26)
    save(temporal,'subfigures/p1_temporal_review.png',{'inputs':reviews,'measurement':'Visual review, no strict per-instance static ground truth'})
    canvas=Image.new('RGB',(3200,1800),'white')
    text(canvas,(45,20),'问题一：语义类别整体剔除会同时排除坐姿人物区域的特征',54,bold=True)
    text(canvas,(45,101),'真实 sitting_static 片段 · 工程原有 ORB 提取器与掩膜过滤 · 非 OpenCV ORB 替代演示',31,color=GRAY)
    for x,title,pic in [(40,'A  真实 RGB 原图',raw),(1100,'B  实际工程 ORB 特征',b),(2160,'C  YOLO 掩膜＋工程带掩膜重提取',c)]:
        text(canvas,(x,168),title,35,bold=True);place(canvas,pic,x,230,1000,750)
    # Red ROI outline is only on the composite, independent B remains the actual overlay.
    d=ImageDraw.Draw(canvas);d.rectangle((1100+roi[0]*1.5625,230+roi[1]*1.5625,1100+roi[2]*1.5625,230+roi[3]*1.5625),outline=RED,width=5)
    text(canvas,(40,994),f"RGB 时间戳：{info['timestamp']} s",27,color=GRAY)
    text(canvas,(1100,994),f"原有 ORB：{row['baseline_orb']} 点；掩膜内：{row['baseline_in_mask']} 点",28)
    text(canvas,(2160,994),f"重提取：{row['reextract_orb']} 点；掩膜内：{row['reextract_in_mask']} 点",28)
    text(canvas,(45,1080),'D  衣服纹理局部放大：严格区分两种过滤口径',36,bold=True)
    labels=[f'原有特征：{local[0]} 点',f'原点集掩膜排除后：{local[1]} 点',f'工程带掩膜重提取：{local[2]} 点']
    for i,(crop,label) in enumerate(zip(crops,labels)):
        x=45+i*565;text(canvas,(x,1140),label,26);place(canvas,crop,x,1200,520,480)
    place(canvas,temporal,1790,1130,1350,500)
    text(canvas,(1790,1640),'红色掩膜覆盖了躯干近静止区域，区域内特征随之减少。',28,color=RED,bold=True)
    text(canvas,(45,1728),'说明：局部静止为连续图像的目视判断；这些特征未被验证为可靠地图观测。本次不拼接其他运行的 B2/B4 状态曲线。',27,color=GRAY)
    p1meta={'inputs':reviews,'main_frame':info,'counts':row,'roi':roi,'roi_counts':dict(zip(['baseline','postfilter','reextract'],local)),
        'evidence':'Actual project extractor output and YOLO segmentation. Torso near-static is local visual review, not rigid-static truth.',
        'core_distinction':'baseline_in_mask is a subset of original ORB; reextract count is independently extracted after FAST exclusion.'}
    save(canvas,'problem1.png',p1meta)
    for key,pic,title,subtitle in [('A',raw,'真实 RGB 原图',f"RGB时间戳 {info['timestamp']} s"),
        ('B',b,'无掩膜的实际工程 ORB 特征',f"全图 {row['baseline_orb']} 点；落入人物掩膜 {row['baseline_in_mask']} 点"),
        ('C',c,'YOLO实例掩膜与工程硬掩膜重提取',f"重新提取 {row['reextract_orb']} 点；掩膜内部 {row['reextract_in_mask']} 点")]:
        panel=Image.new('RGB',(1600,1350),'white');text(panel,(35,15),title,42,bold=True)
        text(panel,(35,85),subtitle,30,color=GRAY);place(panel,pic,35,150,1530,1148)
        save(panel,f'subfigures/p1_{key}_labeled.png',dict(info,title=title,subtitle=subtitle,measurement='Display enlargement of actual image/output'))

    # Problem 2: actual public tracking-output associations from the disabled-policy control.
    folder=out/'problem2_capture';points=group(load(folder/'associations.csv'));instances=group(load(folder/'instances.csv'))
    first=instances[0];target=max(first,key=lambda r:int(r['x'])+int(r['w'])/2)['track_id']
    def annotated(f,show_points=False):
        pic,ii,rr=inputs('problem2_capture',f)
        for r in instances[f]:
            pic=overlay(pic,Image.open(folder/r['mask']).convert('L'),RED,.17)
        dr=ImageDraw.Draw(pic)
        for r in instances[f]:
            x,y,w,h=[int(r[k]) for k in ['x','y','w','h']];dr.rectangle((x,y,x+w,y+h),outline=RED,width=2)
        if show_points:
            for r in points[f]:
                x,y=float(r['u']),float(r['v']);co=RED if r['in_safe_mask']=='1' else GREEN
                dr.ellipse((x-2.5,y-2.5,x+2.5,y+2.5),fill=co)
        return pic,ii
    # Maximize actual persistent MapPoint IDs in the moving plaid-person mask at both times.
    choices=[]
    for f in range(25,111):
        for gap in [3,5,8]:
            aa={r['map_point_id']:r for r in points[f] if r['in_safe_mask']=='1' and r['track_id']==target}
            bb={r['map_point_id']:r for r in points[f+gap] if r['in_safe_mask']=='1' and r['track_id']==target}
            common=sorted(aa.keys()&bb.keys(),key=int)
            choices.append((len(common),gap,-f,common))
    best=max(choices,key=lambda c:c[:3]);f=-best[2];g=f+best[1];shared=best[3]
    if not shared:raise RuntimeError('No actual cross-frame target MapPoint associations; do not fabricate them')
    pair=Image.new('RGB',(1320,560),'white');pfa,ifa=annotated(f,True);pfb,ifb=annotated(g,True)
    pair.paste(pfa,(10,50));pair.paste(pfb,(670,50));dr=ImageDraw.Draw(pair)
    aa={r['map_point_id']:r for r in points[f]};bb={r['map_point_id']:r for r in points[g]}
    # Display a bounded, deterministic subset, but report total shared count.
    selected=shared[::max(1,len(shared)//10)][:10]
    for ident in selected:
        ra,rb=aa[ident],bb[ident];dr.line((float(ra['u'])+10,float(ra['v'])+50,float(rb['u'])+670,float(rb['v'])+50),fill=RED,width=1)
    text(pair,(10,7),f"帧 {f} · {ifa['timestamp']} s",20)
    text(pair,(670,7),f"帧 {g} · {ifb['timestamp']} s",20)
    text(pair,(10,532),f"同一目标内共有 {len(shared)} 个相同 MapPoint ID；仅连接其中 {len(selected)} 个。",19,color=RED)
    save(pair,'subfigures/p2_B_actual_map_associations.png',{'inputs':[ifa,ifb],'shared_map_point_ids':shared,'drawn_ids':selected,
        'scope':'Returned Frame associations with Observations()>0; not optimizer input or guaranteed inliers',
        'source_selection':'Inside a 5-pixel eroded actual instance mask at both frames, valid measured depth 0.3..5m',
        'target_track_id':target,'tracking_config':str(out/'control_mode0.yaml')})
    seqframes=[10,50,90];temporal_inputs=[]
    pics=[]
    for k in seqframes:
        pic,ii=annotated(k);pics.append(pic);temporal_inputs.append(ii)
        save(pic,f'subfigures/p2_A_frame_{k:04d}.png',dict(ii,measurement='Actual RGB with actual YOLO instance masks',instance_rows=instances[k]))
    astrip=Image.new('RGB',(3000,900),'white')
    text(astrip,(30,15),'真实连续片段中的三个时刻：人物运动与YOLO实例掩膜',43,bold=True)
    for i,(k,pic,ii) in enumerate(zip(seqframes,pics,temporal_inputs)):
        x=30+i*990;text(astrip,(x,87),f"帧 {k} · {ii['timestamp']} s",26)
        place(astrip,pic,x,145,950,712)
    save(astrip,'subfigures/p2_A_temporal_triptych.png',{'inputs':temporal_inputs,'measurement':'Actual RGB and masks from the same continuous replay'})
    _,depthinfo,_=inputs('problem2_capture',seqframes[1]);save(depthplot(depthinfo),'subfigures/p2_depth_0_to_5m.png',dict(depthinfo,measurement='Actual depth; units m; display 0..5m'))

    os.environ.setdefault('MPLCONFIGDIR',str(out/'matplotlib_cache'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    cloud=load(folder/'observed_map_subset.csv')
    xyz=np.array([[float(r[k]) for k in ['x','y','z']] for r in cloud]);assert np.isfinite(xyz).all()
    fig=plt.figure(figsize=(10,6));ax=fig.add_subplot(111,projection='3d')
    ax.scatter(xyz[:,0],xyz[:,1],xyz[:,2],s=1.2,c='#657989',alpha=.65)
    ax.set(xlabel='x (m)',ylabel='y (m)',zlabel='z (m)');ax.view_init(elev=22,azim=-60)
    ax.set_title('实际关联点坐标快照集合',fontproperties=FontProperties(fname=BOLD,size=16),color=NAVY)
    fig.tight_layout();buffer=__import__('io').BytesIO();fig.savefig(buffer,format='png',dpi=180);plt.close(fig);buffer.seek(0)
    cloudpic=Image.open(buffer).convert('RGB')
    save(cloudpic,'subfigures/p2_C_observed_map_subset.png',{'source':str(folder/'observed_map_subset.csv'),'points':len(cloud),
        'scope':'Last-observed coordinates per associated MapPoint ID; not complete/final persistent map; gray only; no pollution labels',
        'frames':'0..149','tracking_config':str(out/'control_mode0.yaml'),'capture_command':runs['problem2_capture']['command']})

    canvas=Image.new('RGB',(3200,1800),'white')
    text(canvas,(45,20),'问题二：动态目标区域仍可形成地图点关联，存在干扰传播风险',53,bold=True)
    text(canvas,(45,100),'真实 walking_xyz · 修改版 Mode 0 对照（动态策略关闭）· 掩膜仅用于标注，不参与该次 SLAM',30,color=GRAY)
    text(canvas,(45,160),'A  连续片段中的三个真实时刻：人物运动与实例掩膜',35,bold=True)
    for i,(k,pic,ii) in enumerate(zip(seqframes,pics,temporal_inputs)):
        x=45+i*1055;place(canvas,pic,x,218,1000,680);text(canvas,(x,906),f"帧 {k} · RGB {ii['timestamp']} s",27)
    text(canvas,(45,985),'B  实际跟踪返回的地图点关联',35,bold=True)
    place(canvas,pair,45,1042,2090,610)
    text(canvas,(2200,985),'C  实际关联点快照子集',35,bold=True)
    place(canvas,cloudpic,2190,1042,960,535)
    text(canvas,(2200,1580),'灰点不按“动态污染”着色；非完整或最终地图。',24,color=GRAY)
    text(canvas,(45,1648),'红点：运动人物安全掩膜内、具有效深度的相关观测；绿点：其余地图点关联。关联不等同于最终优化内点。',27,color=RED)
    text(canvas,(45,1700),'机制示意（非实测因果结论）：目标运动 → 静态模型下观测约束可能失配 → 位姿估计与后续地图更新可能受扰。',28,color=NAVY)
    text(canvas,(45,1745),'本图不把杂散点认定为动态污染；未证明动态观测已长期保留，也未据此宣称发生了位姿漂移。',25,color=GRAY)
    save(canvas,'problem2.png',{'inputs':temporal_inputs+[ifa,ifb],'tracking_config':str(out/'control_mode0.yaml'),
        'actual':'RGB-D, YOLO masks, tracked MapPoint associations and last-observed coordinate snapshots.',
        'mechanism_only':'Target motion -> potentially inconsistent static-world constraints -> possible pose/map interference.',
        'not_proven':'No persistent-map pollution classification or causal localization drift proof.'})
    facts={'problem1':p1meta,'problem2':{'selected_rgb_frames':seqframes,'association_frames':[f,g],
        'shared_map_point_ids':len(shared),'target_track_id':target,'observed_snapshot_count':len(cloud)},
        'files':metadata}
    (out/'figure_sources.json').write_text(json.dumps(facts,ensure_ascii=False,indent=2))
    note=f'''开题报告问题说明图——实测依据与边界

输出：problem1.png、problem2.png，均为3200×1800白底PNG，300dpi元数据。原始RGB为640×480，显示放大不增加原始细节。
数据来源：TUM RGB-D，sitting_static前24帧；walking_xyz前150帧。每张独立子图和组合图都有同名JSON，记录路径、时间戳、配置及生成命令。
代码、程序、模型、配置哈希与分支信息见manifest.json；原始逐点数据与运行日志在problem1_capture、problem2_capture。

问题一：
采用当前共享库中的ORBextractor，未用OpenCV ORB替代。主图使用帧5（{info['timestamp']} s）。
无掩膜提取{row['baseline_orb']}个ORB点，其中{row['baseline_in_mask']}个落入YOLO原始联合掩膜。
口径一：从原点集直接排除掩膜内点，剩余{row['postmask_kept']}个；它是离线子集选择，没有重提取。
口径二：工程FAST候选阶段应用同一掩膜后重新提取，得到{row['reextract_orb']}个ORB点，掩膜内{row['reextract_in_mask']}个。
rejected_fast={row['rejected_fast']}是多尺度FAST候选拒绝次数，不是被删除的最终ORB数量。
局部ROI={roi}，三个方法点数依次为{local}。这些点不等同于已验证的可靠地图观测。
已目视核查帧0、5、10：躯干与坐姿基本保持，人物存在头部、手臂局部动作。未宣称全身严格静止，也不提供逐点运动真值。
没有与本次运行配对的B2/B4日志，因此不附加状态曲线，不从其他配置的运行拼接波动。

问题二：
对照为当前修改版共享库的Mode0（不是未经修改原版）；禁用YOLO、B2/B3/B4、粗精过滤和地图准入，使用独立检测器提供标注掩膜。
读取System.GetTrackedMapPoints和GetTrackedKeyPointsUn，保存返回时Frame关联。仅保留非坏点且Observations()>0，不能据此当作最终优化内点。
标红条件为实际人物掩膜腐蚀5像素后的内部、实际有效米制深度、相应MapPoint关联；这是运动人物区域的观测来源标注，并非独立运动真值。
两帧关联示例为帧{f}与{g}，目标track_id={target}，共有{len(shared)}个相同MapPoint ID，绘制其中{len(selected)}个连线。
地图子图为{len(cloud)}个曾关联MapPoint ID的最后采样坐标集合，非完整地图、非最终存活地图。没有将任何杂散点标为动态污染。
缺少最终完整地图及可核验的长期动态点来源链，因此不声称证明长期地图污染；传播文字单独标为机制示意。
本次未绘制位姿漂移图，不编造轨迹或误差。运行轨迹原始文件保留，可另行用真值统一评价。

公共条件：
OpenCV读取BGR，因此仅在独立配置副本中显式设Camera.RGB=0；原配置未改。
使用实际深度，DepthMapFactor=5000，TUM3零畸变；检测与跟踪采用同一RGB和时间戳。
独立检测器同步耗时会改变后台线程调度，本次是问题说明采集，不是受控性能或精度对比。

复现：
{sys.executable} tools/create_problem_figures.py
仅重新制图：
{sys.executable} tools/create_problem_figures.py --render-only {out.resolve()}
'''
    (out/'说明.txt').write_text(note,encoding='utf-8')
    scripts=out/'scripts';scripts.mkdir(exist_ok=True)
    for name in ['export_problem_evidence.cc','create_problem_figures.py','render_problem_figures.py']:
        shutil.copy2(Path(__file__).parent/name,scripts/name)
    manifest['render_scripts']={str(Path(__file__).parent/name):digest(Path(__file__).parent/name) for name in ['export_problem_evidence.cc','create_problem_figures.py','render_problem_figures.py']}
    (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    archive=out/'开题报告_两组问题说明图.zip'
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
        for p in sorted(out.rglob('*')):
            if not p.is_file() or p==archive or 'matplotlib_cache' in p.parts or p.name in ['export.o','export_problem_evidence']:continue
            z.write(p,p.relative_to(out))
    print('Rendered problem1.png and problem2.png; sources and evidence scope recorded.',flush=True)
