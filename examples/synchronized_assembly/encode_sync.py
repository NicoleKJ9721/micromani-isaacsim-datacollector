"""Encode native, synchronized tabletop RGB and contact evidence without generated frames."""
import json,sys
from pathlib import Path
import av
from PIL import Image,ImageDraw,ImageFont
import numpy as np
p=Path(sys.argv[1]);r=list(map(json.loads,(p/'sensors.jsonl').read_text().splitlines()))
success=(p/'completed.json').is_file()
if not success and '--diagnostic' not in sys.argv:raise RuntimeError('no verified completion')
stable=iter(json.loads(s)['depth_m'] for s in (p/'vision_control.jsonl').read_text().splitlines() if json.loads(s)['phase']=='hold') if success else iter(())
cap=av.open(str(p/('table_to_insertion.mp4' if success else 'table_pick_diagnostic.mp4')),'w',options={'movflags':'+faststart'})
v=cap.add_stream('libx264',rate=30);v.width=1600;v.height=900;v.pix_fmt='yuv420p';v.options={'crf':'19','preset':'fast'}
font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
fonts={s:ImageFont.truetype(font,s,index=2) for s in (17,19,22,25,31)}
labels={'Optical feed check':'三相机复核相对进给','Inspect grip stability':'暂停推进，复核两件相对滑移','Set holding force':'双侧夹稳，调节左指保持力','Retract after contact':'检测到金腔移动，套筒退回','Optical correction':'重新对准孔口','Optical sampling':'三相机观察零件轮廓','Table observation':'物料台 · 观察两类零件','Lift sleeve clear':'提起套筒','Turn gold horizontal':'金腔转为水平','Turn sleeve horizontal':'套筒转为水平','Park gold':'左臂持金腔避让','Clear left upwards':'左臂提起避让','Retract right':'右臂持套筒后退','Face parts':'双臂水平相对','Approach observed gap':'根据图像接近孔口','Visual centering':'视觉精对准','Force baseline':'采集推进前力觉基线','Horizontal insertion':'水平插装','Hold insertion':'保持夹持，复核插深'}
verbs=[('Above','移至上方'),('Lower to','下降接近'),('Enter','V 槽进入抓取位'),('Wrist centering','腕相机对准'),('Clamp','两指闭合'),('Grip settle','检查夹持稳定性'),('Lift','提离物料台'),('Check','复核提起状态')]
def phase(s):
 if s in labels:return labels[s]
 for k,title in verbs:
  if s.startswith(k+' '):return ('金腔' if s.endswith('gold') else '套筒')+' · '+title
 return s
def put(x,y,txt,size=19,fill='#eaf0f3'):d.text((x,y),txt,font=fonts[size],fill=fill)
def panel(name,x,y,w,h):
 with Image.open(p/name/f'{j:05d}.jpg') as im:canvas.paste(im.resize((w,h),Image.Resampling.BILINEAR),(x,y))
def label(x,y,s):
 d.rectangle((x,y,x+169,y+35),fill='#19242c');put(x+8,y+2,s,19)
pickup={'Table observation':'物料台 · 两侧备料','Parallel approach':'双臂接近各自工件','Parallel descent':'同步下降','Enter both grooves':'两侧 V 槽进入抓取位','Independent wrist alignment':'左右腕分别对准','Parallel clamp':'同时夹紧','Grips settling':'确认两侧夹持力','Parallel lift':'同步提离物料台','Check both grasps':'复核双侧夹持','Raise both arms':'双臂上升','Separate both arms':'双臂分开避让','Transfer both arms':'双臂转移至装配位','Turn both horizontal':'双臂同步转至水平','Face parts':'双臂水平相对'}
labels.update(pickup)
for j,row in enumerate(r):
 assert row['i']==j and set(row['stamps'])=={'left_wrist','right_wrist','global'}
 assert all(abs(z-row['t'])<1e-6 for z in row['stamps'].values())
 if j:assert abs(row['t']-r[j-1]['t']-1/30)<1e-6
 canvas=Image.new('RGB',(1600,900),'#101922');d=ImageDraw.Draw(canvas)
 put(24,13,'双臂同步取料与水平插装' if success else '物料台取料试验',31)
 put(575,21,phase(row['phase']),25,'#66dbcb');put(1355,24,f'{j/30:06.2f} s   ·   30 fps',19)
 main='left_wrist' if 'gold' in row['phase'] else ('right_wrist' if 'sleeve' in row['phase'] else 'global')
 if row['phase'] in ('Above gold','Above sleeve','Park gold','Clear left upwards','Retract right'):main='global'
 if row['phase'] in ('Visual centering','Optical sampling','Force baseline','Horizontal insertion','Hold insertion','Optical feed check','Inspect grip stability'):main='left_wrist'
 names={'left_wrist':'左腕相机','right_wrist':'右腕相机','global':'全局相机'}
 rest=[n for n in ('global','left_wrist','right_wrist') if n!=main]
 if row['phase'] in pickup:
  for k,(n,c) in enumerate((('left_wrist','左腕相机 · 金腔'),('right_wrist','右腕相机 · 套筒'))):
   x=20+786*k;panel(n,x,73,774,580);label(x,73,c)
  panel('global',20,665,226,169);label(20,665,'全局相机')
 else:
  panel(main,20,73,996,747);label(20,73,names[main])
  for k,n in enumerate(rest):
   y=73+k*292;panel(n,1032,y,376,282);label(1032,y,names[n])
 for k,(side,word) in enumerate((('left','左'),('right','右'))):
  x=300+k*640 if row['phase'] in pickup else 1034
  y=705 if row['phase'] in pickup else 646+88*k
  g=row['grip'][side];w=row['wrist'][side+'_wrist']['wrench']
  put(x,y,f'{word}指接触力  {g["finger_contact_n"][0]*1000:.1f}  /  {g["finger_contact_n"][1]*1000:.1f} mN',22)
  put(x,y+28,f'腕力  {w[0]:+.3f}   {w[1]:+.3f}   {w[2]:+.3f} N',17,'#a0adbb')
  put(x,y+50,f'腕矩  {1000*w[3]:+.2f}   {1000*w[4]:+.2f}   {1000*w[5]:+.2f} N·mm',17,'#a0adbb')
 if success and row['phase']=='Hold insertion':
  put(1040,821,f"视觉插深  {next(stable)*1000:.2f} mm",19,'#82d9ca')
 d.line((20,842,1579,842),fill='#3a4c58')
 put(22,852,'三台原生 RGB 相机  ·  两腕六维力/力矩  ·  四指接触力',19,'#aab6c4')
 put(1320,852,f'{j+1} / {len(r)}',19)
 for pkt in v.encode(av.VideoFrame.from_image(canvas)):cap.mux(pkt)
for pkt in v.encode():cap.mux(pkt)
cap.close()
print('ENCODED',len(r),success)
