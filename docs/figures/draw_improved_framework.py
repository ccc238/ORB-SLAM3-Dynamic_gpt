"""Generate the implemented RGB-D framework as SVG, PNG and PDF."""
from pathlib import Path
from html import escape
from PIL import Image, ImageDraw, ImageFont
import math

OUT = Path(__file__).resolve().parent
W, H = 2000, 1420
S = 2
im = Image.new('RGB', (W*S, H*S), 'white')
d = ImageDraw.Draw(im)
font_path = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
bold_path = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
       '<rect width="100%" height="100%" fill="white"/>']
INK='#243746'; BLUE='#dceefa'; ORANGE='#ffe1c9'; GREEN='#e1efe6'

def text(x,y,lines,size=22,color=INK,bold=False,anchor='mm'):
    if isinstance(lines,str): lines=lines.split('\n')
    f=ImageFont.truetype(bold_path if bold else font_path,size*S)
    line_h=size*1.48
    for i,line in enumerate(lines):
        yy=y+(i-(len(lines)-1)/2)*line_h
        d.text((x*S,yy*S),line,font=f,fill=color,anchor=anchor)
        align='middle' if anchor=='mm' else ('end' if anchor=='rm' else 'start')
        svg.append(f'<text x="{x}" y="{yy}" dominant-baseline="central" text-anchor="{align}" font-family="Noto Sans CJK SC, sans-serif" font-size="{size}" font-weight="{700 if bold else 400}" fill="{color}">{escape(line)}</text>')

def box(x,y,w,h,fill='white',stroke='#80a0b4',r=14,width=1.5):
    d.rounded_rectangle((x*S,y*S,(x+w)*S,(y+h)*S),radius=r*S,fill=fill,outline=stroke,width=max(1,int(width*S)))
    svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{width}"/>')

def panel(x,y,w,h,title,fill,subtitle=None):
    box(x,y,w,h,fill=fill,stroke='#b8cbd5',r=5)
    text(x+22,y+28,title,25,bold=True,anchor='lm')
    if subtitle: text(x+w-22,y+28,subtitle,18,anchor='rm')

def node(x,y,w,h,lines,new=False,size=22):
    box(x,y,w,h,stroke='#da8b59' if new else '#80a0b4',width=2 if new else 1.5)
    text(x+w/2,y+h/2,lines,size)

def arrow(points,color=INK,dash=False,width=2.2,label=None,labelpos=None):
    # Explicit segments keep the PNG and editable SVG geometry identical.
    for (x1,y1),(x2,y2) in zip(points,points[1:]):
        if dash:
            dist=math.hypot(x2-x1,y2-y1)
            for t in range(0,int(dist),16):
                a=t/dist if dist else 0; b=min(t+9,dist)/dist if dist else 0
                d.line(((x1+(x2-x1)*a)*S,(y1+(y2-y1)*a)*S,(x1+(x2-x1)*b)*S,(y1+(y2-y1)*b)*S),fill=color,width=int(width*S))
        else: d.line((x1*S,y1*S,x2*S,y2*S),fill=color,width=int(width*S))
    x,y=points[-1]; px,py=points[-2]; angle=math.atan2(y-py,x-px)
    head=[(x,y),(x-12*math.cos(angle-.42),y-12*math.sin(angle-.42)),(x-12*math.cos(angle+.42),y-12*math.sin(angle+.42))]
    d.polygon([(a*S,b*S) for a,b in head],fill=color)
    path=' '.join(f'{x},{y}' for x,y in points)
    svg.append(f'<polyline points="{path}" fill="none" stroke="{color}" stroke-width="{width}"'+(' stroke-dasharray="9 7"' if dash else '')+'/>')
    svg.append('<polygon points="'+' '.join(f'{a},{b}' for a,b in head)+f'" fill="{color}"/>')
    if label: text(*labelpos,label,18,color)

text(1000,47,'改进 ORB-SLAM3 的动态场景 RGB-D SLAM 完整框架',34,bold=True)
text(1000,94,'第三章：可信运动状态估计  ·  第四章：状态驱动的跟踪与地图准入',22)

panel(255,140,1695,300,'Tracking Thread｜跟踪线程',BLUE,'正常跟踪帧主路径；下方分割与证据模块同步执行')
panel(255,500,565,285,'实例观测与身份准备',ORANGE,'第三章')
panel(845,500,1105,285,'可信运动证据与时序状态估计',ORANGE,'第三章')
panel(1180,815,770,120,'关键帧与地图准入',GREEN,'第四章')
panel(255,985,1695,165,'Local Mapping Thread｜局部建图线程',BLUE)
panel(255,1200,1695,150,'Loop Closing Thread｜回环线程',BLUE)

node(28,205,185,110,['RGB 图像','实例分割 / 主特征'])
node(28,580,185,110,['深度图','米制深度'])
text(120,740,['同步 RGB-D','采集时间戳'],20)

# Main tracking row.
node(290,235,220,140,['主 Frame 全图 ORB','关键点与描述子','保持原特征索引'])
node(555,235,235,140,['语义与状态标注','背景 / 实例 / 边界','历史可用状态'],True)
node(845,235,255,140,['历史状态粗过滤','初始匹配与位姿估计','质量检查 / 安全回退'],True)
node(1190,225,345,160,['当前状态精细跟踪','首次过滤 → 局部地图搜索','二次过滤 → 最终位姿优化','静态支撑与优化入口检查'],True,size=21)
node(1610,235,300,140,['关键帧提交门控','粗阶段可靠 / 精跟踪完成','原关键帧插入判据'],True,size=21)
arrow([(213,260),(290,260)])
arrow([(510,305),(555,305)])
arrow([(790,305),(845,305)])
arrow([(1100,305),(1190,305)],label='粗位姿',labelpos=(1145,280))
arrow([(1535,305),(1610,305)])
text(1360,410,'最终相机位姿 / 跟踪状态',19)

# Observation preparation.
node(285,565,210,100,['YOLO11-seg','逐实例掩膜与类别'])
node(545,565,245,100,['可信实例身份关联','预测 + 全局分配','歧义检查 / 权限控制'],True,size=20)
node(545,700,245,60,['B2 独立候选特征'],True,size=20)
arrow([(120,205),(120,175),(235,175),(235,610),(285,610)])
arrow([(495,615),(545,615)])
arrow([(668,565),(668,375)],label='身份 / 原始掩膜',labelpos=(741,468))
arrow([(668,665),(668,700)])
arrow([(213,635),(235,635),(235,730),(545,730)])

# Evidence pipeline.
node(875,565,295,165,['B2 三维运动证据','相机运动补偿 / 三维残差','背景分箱与 MAD 归一化','证据可靠性 / 三区判定'],True,size=21)
node(1225,585,235,125,['B3 语义几何融合','类别先验 + 几何证据','保留证据不足结果'],True,size=20)
node(1515,565,400,165,['B4 可信时序状态管理','S / P / D 非对称状态转换','继承权限 / 重关联证据重置','可靠证据有效期 / 身份生命周期'],True,size=21)
arrow([(790,730),(830,730),(830,650),(875,650)])
arrow([(1020,375),(1020,565)],label='粗位姿 / 背景参考',labelpos=(1121,465))
arrow([(1170,650),(1225,650)])
arrow([(1460,650),(1515,650)])
arrow([(1715,565),(1715,470),(1455,470),(1455,385)],color='#b05d2c',label='当前状态 → 精细策略',labelpos=(1580,451))
arrow([(1570,565),(1570,485),(925,485),(925,375)],color='#b05d2c',dash=True)

# Admission and asynchronous backend.
node(1210,858,300,57,['特征级准入快照 / 深度建点'],True,size=20)
node(1615,858,300,57,['关键帧与准入元数据入队'],True,size=20)
arrow([(1910,305),(1976,305),(1976,798),(1360,798),(1360,858)])
arrow([(1510,886),(1615,886)])
arrow([(1765,915),(1765,1045)])

node(1655,1045,260,75,['关键帧插入','新增观测准入'],True,size=20)
node(1365,1045,240,75,['近期地图点剔除'],size=20)
node(1010,1045,305,75,['新地图点创建','三角化双端准入'],True,size=20)
node(650,1045,310,75,['邻域融合准入','局部 BA'],True,size=20)
node(290,1045,310,75,['局部关键帧剔除'],size=20)
for right,left in [(1655,1605),(1365,1315),(1010,960),(650,600)]:
    arrow([(right,1082),(left,1082)])
arrow([(445,1120),(445,1175),(275,1175),(275,1285),(290,1285)])

node(290,1248,310,75,['候选查询 / 回环检测'],size=20)
node(650,1248,310,75,['Sim3 估计与验证'],size=20)
node(1010,1248,420,75,['回环融合与直接新增观测准入'],True,size=20)
node(1480,1248,435,75,['本质图优化 / 原有全局优化流程'],size=20)
arrow([(600,1285),(650,1285)])
arrow([(960,1285),(1010,1285)])
arrow([(1430,1285),(1480,1285)])

# Side-channel state outputs and failure semantics, not a separate worker.
box(28,820,190,340,fill='#f5f7f8',stroke='#c7d2d8',r=7)
text(123,854,'运行与失败分支',21,bold=True)
text(123,940,['初始化：','准入后建立首图','不执行正常粗细链路'],18)
text(123,1045,['跟踪失败：','原有恢复 / 重定位','证据不可靠收尾一次'],18)
text(123,1124,'精细失败不恢复 P/D',16)

text(1000,1380,'橙色边框：已实现的新增或修改环节；虚线：下一帧历史状态反馈。分割与 B2/B3/B4 不是独立线程。',20)

svg.append('</svg>')
(OUT/'improved_rgbd_framework.svg').write_text('\n'.join(svg),encoding='utf-8')
im.save(OUT/'improved_rgbd_framework.png',dpi=(300,300))
im.save(OUT/'improved_rgbd_framework.pdf','PDF',resolution=180)
print('Generated SVG, PNG and PDF in',OUT)
