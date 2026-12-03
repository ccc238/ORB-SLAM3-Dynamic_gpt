"""Draw a compact overview while preserving the detailed figure."""
from pathlib import Path
from html import escape
from PIL import Image, ImageDraw, ImageFont
import math

OUT=Path(__file__).resolve().parent
W,H,S=1600,940,2
im=Image.new('RGB',(W*S,H*S),'white'); d=ImageDraw.Draw(im)
svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}"><rect width="100%" height="100%" fill="white"/>']
INK='#243746'; BLUE='#dceefa'; ORANGE='#ffe1c9'; GREEN='#e1efe6'

def txt(x,y,lines,size=23,bold=False,color=INK):
    font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-'+('Bold' if bold else 'Regular')+'.ttc',size*S)
    lines=lines.split('\n')
    for i,line in enumerate(lines):
        yy=y+(i-(len(lines)-1)/2)*size*1.5
        d.text((x*S,yy*S),line,font=font,fill=color,anchor='mm')
        svg.append(f'<text x="{x}" y="{yy}" text-anchor="middle" dominant-baseline="central" font-family="Noto Sans CJK SC,sans-serif" font-size="{size}" font-weight="{700 if bold else 400}" fill="{color}">{escape(line)}</text>')

def rect(x,y,w,h,fill='white',stroke='#a5bac7',r=12):
    d.rounded_rectangle((x*S,y*S,(x+w)*S,(y+h)*S),radius=r*S,fill=fill,outline=stroke,width=3)
    svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')

def node(x,y,w,h,label,new=False):
    rect(x,y,w,h,stroke='#d58a58' if new else '#86a5b9'); txt(x+w/2,y+h/2,label)

def arrow(pts,color=INK,dash=False):
    for (x1,y1),(x2,y2) in zip(pts,pts[1:]):
        length=math.hypot(x2-x1,y2-y1)
        if dash:
            for t in range(0,int(length),16):
                a=t/length; b=min(t+9,length)/length
                d.line(((x1+(x2-x1)*a)*S,(y1+(y2-y1)*a)*S,(x1+(x2-x1)*b)*S,(y1+(y2-y1)*b)*S),fill=color,width=4)
        else: d.line((x1*S,y1*S,x2*S,y2*S),fill=color,width=4)
    x,y=pts[-1]; px,py=pts[-2]; a=math.atan2(y-py,x-px)
    tri=[(x,y),(x-12*math.cos(a-.4),y-12*math.sin(a-.4)),(x-12*math.cos(a+.4),y-12*math.sin(a+.4))]
    d.polygon([(a*S,b*S) for a,b in tri],fill=color)
    svg.append('<polyline points="'+' '.join(f'{a},{b}' for a,b in pts)+f'" fill="none" stroke="{color}" stroke-width="2"'+(' stroke-dasharray="9 7"' if dash else '')+'/>')
    svg.append('<polygon points="'+' '.join(f'{a},{b}' for a,b in tri)+f'" fill="{color}"/>')

txt(800,48,'改进 ORB-SLAM3 的完整流程框架',33,True)
txt(800,92,'可信实例运动状态估计 + 状态驱动的两阶段跟踪与地图准入',22)

rect(220,140,1330,190,BLUE,r=5)
txt(885,170,'跟踪线程：两阶段位姿估计',25,True)
node(250,215,260,85,'ORB 特征提取\n与语义标注',True)
node(580,215,255,85,'历史状态约束\n粗位姿估计',True)
node(930,215,270,85,'当前状态驱动\n精细跟踪与优化',True)
node(1270,215,250,85,'关键帧决策',True)
arrow([(510,257),(580,257)])
arrow([(835,257),(930,257)])
arrow([(1200,257),(1270,257)])

node(20,225,160,100,'RGB-D\n图像输入')
arrow([(180,257),(250,257)])

rect(220,435,1330,205,ORANGE,r=5)
txt(885,465,'实例运动状态估计（在跟踪线程内同步执行）',25,True)
node(250,510,210,90,'YOLO11-seg\n实例分割')
node(510,510,210,90,'可信实例\n身份关联',True)
node(770,510,240,90,'B2 几何证据\n背景参考判别',True)
node(1060,510,200,90,'B3 语义\n几何融合',True)
node(1310,510,210,90,'B4 时序状态\n与证据有效期',True)
for a,b in [(460,510),(720,770),(1010,1060),(1260,1310)]: arrow([(a,555),(b,555)])
arrow([(180,290),(200,290),(200,555),(250,555)])
arrow([(615,510),(615,405),(450,405),(450,300)])
txt(510,386,'实例身份与掩膜',18)
arrow([(790,300),(790,365),(890,365),(890,510)])
txt(935,365,'粗位姿',18)
arrow([(1450,510),(1450,400),(1100,400),(1100,300)],'#aa5d30')
txt(1270,381,'当前运动状态',18,color='#aa5d30')
arrow([(1350,510),(1350,350),(680,350),(680,300)],'#aa5d30',True)
txt(1100,345,'下一帧历史状态',17,color='#aa5d30')

rect(220,705,1330,150,BLUE,r=5)
txt(885,733,'关键帧与地图更新',25,True)
node(1160,765,360,65,'关键帧与地图准入',True)
node(680,765,370,65,'局部建图与融合准入',True)
node(250,765,320,65,'回环检测与观测准入',True)
arrow([(1520,257),(1575,257),(1575,685),(1340,685),(1340,765)])
arrow([(1160,798),(1050,798)])
arrow([(680,798),(570,798)])

txt(800,892,'橙色边框：已实现的新增或修改模块；虚线：跨帧历史状态反馈。',20)
svg.append('</svg>')
stem=OUT/'improved_rgbd_framework_simple'
stem.with_suffix('.svg').write_text('\n'.join(svg),encoding='utf-8')
im.save(stem.with_suffix('.png'),dpi=(300,300))
im.save(stem.with_suffix('.pdf'),'PDF',resolution=180)
print(stem)
