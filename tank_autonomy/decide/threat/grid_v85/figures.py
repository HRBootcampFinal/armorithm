"""Regenerate the study guide's grid figures on Windows with Pillow."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import numpy as np
import json
base=Path(__file__).resolve().parent
results=base/'output_shortdist'
obs={r['n']:r for r in map(json.loads,(base/'sample.jsonl').read_text(encoding='utf8').splitlines())}
ink='#162f3b'
def text(x,y,s,size=22,color=ink,anchor='lm'):
    d.text((x,y),s,font=ImageFont.truetype('C:/Windows/Fonts/malgunbd.ttf',size),fill=color,anchor=anchor)
def marker(x,y,name,c):
    d.ellipse((x-10,y-10,x+10,y+10),fill=c,outline='white',width=3)
    d.rounded_rectangle((x-86,y-17,x-16,y+17),6,fill=c)
    text(x-51,y,name,18,'white','mm')

im=Image.new('RGB',(1100,530),'#f4f7f7')
d=ImageDraw.Draw(im)
text(36,40,'49번  /  한 칸 안에 있는 두 판정 지점',29)
x,y,w=90,98,350
d.rectangle((x,y,x+w,y+w),fill='#ffe098',outline=ink,width=2)
for i in range(5):
    px=x+w*i/4
    py=y+w*i/4
    if 0<i<4:
        d.line((px,y,px,y+w),fill='#e7bf6c')
        d.line((x,py,x+w,py),fill='#e7bf6c')
    if i%2==0:
        text(px,y+w+29,f'{110+i/8:g}',19,anchor='mm')
        text(x-18,py,f'{60.5-i/8:g}',19,anchor='rm')
text(464,478,'X',18)
text(16,99,'Z',18)
for cx,cy,label,c in [(x+w/2,y+w/2,'B','#994900'),(x,y+w*((60.5-obs[49]['info']['playerPos']['z'])*2),'A','#145ab0')]:
    d.ellipse((cx-16,cy-16,cx+16,cy+16),fill=c)
    text(cx,cy,label,19,'white','mm')
text(520,145,'A   실제 아군 위치',24,'#145ab0')
text(520,191,'(110.0000, 60.0014)  →  NONE',26)
text(520,236,'필요 고각 2.954°   >   허용 상한 2.923°',21)
d.line((520,278,1030,278),fill='#bfcdd1')
text(520,322,'B   지도 칸 중심',24,'#994900')
text(520,368,'(110.25, 60.25)  →  L3',26)
text(520,413,'필요 고각 2.914°   <   허용 상한 2.917°',21)
im.save(base/'cell49.png')

im=Image.new('RGB',(1080,1120),'#f4f7f7')
d=ImageDraw.Draw(im)
text(46,44,'53번  /  Shortdist 위협구역',32)
text(1032,44,'V8.5   ·   0.5 m 격자',21,anchor='rm')
m=np.load(base/'shortdist.npz')
h=m['surface'][::-1]
dy,dx=np.gradient(h,.5)
shade=125+65*(1+2*(dx+dy))/np.sqrt(1+8*(dx*dx+dy*dy))+m['dem'][::-1]*2
raster=np.clip(shade[:,:,None]+[-6,2,0],0,255)
g=np.load(results/'53.npz')['level'][::-1]
for i,(code,name,c) in enumerate([(3,'L1 조준','#da1346'),(2,'L2 선회','#fa8120'),(1,'L3 도달','#ffdb40')]):
    mask=g==code
    raster[mask]=.18*raster[mask]+.82*np.array(list(bytes.fromhex(c[1:])))
    t=65+325*i
    d.rectangle((t,86,t+24,110),fill=c)
    text(t+38,97,f'{name}   {mask.sum():,}칸',23)
im.paste(Image.fromarray(raster.astype('uint8')).resize((900,900),Image.Resampling.NEAREST),(94,146))
for u in range(0,301,50):
    text(80,1046-3*u,str(u),18,anchor='rm')
    text(94+3*u,1072,str(u),18,anchor='mm')
text(33,146,'Z',18)
text(1030,1072,'X',18)
a=obs[53]['info']['playerPos']
x,_,z=obs[53]['obs']['pos']
marker(94+3*x,1046-3*z,'적군','#8d1830')
marker(94+3*a['x'],1046-3*a['z'],'아군','#135da9')
im.save(base/'map53.png')

# Show the exact rejected destinations on the same grid, separate from the
# graded map. Colored squares here are NOT impact locations.
mask=np.load(results/'53.npz')['trajectory_collision'][::-1]
d.rectangle((0,0,1080,130),fill='#f4f7f7')
text(46,44,'53번  /  궤적 검사에서 제외한 목표 칸',31)
text(1032,44,'V8.5   ·   0.5 m 격자',21,anchor='rm')
for i,(k,name,col) in enumerate([(1,'지면','#b31253'),(2,'장애물','#3427be')]):
    t=65+325*i
    d.rectangle((t,86,t+24,110),fill=col)
    text(t+38,97,f'{name}   {(mask==k).sum():,}칸',23)
    overlay=Image.fromarray(np.uint8(mask==k)*255).resize((900,900),Image.Resampling.NEAREST)
    im.paste(col,(94,146,994,1046),overlay)
text(1032,97,'색 표시 = 목표 위치, 충돌 지점과 다름',18,anchor='rm')
im.save(base/'excluded53.png')

