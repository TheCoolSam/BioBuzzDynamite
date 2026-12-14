from tail import *
from PIL import Image,ImageDraw,ImageFont
import os
sys.path.insert(0,str(D.parent.parent));sys.path.append(str(D.parents[3]/'ragnar_shooter_dec12/C23'))
import outside06 as dr
os.chdir(D)
C,F,M,T=rear()
def layers():
 for n,v in c.items():
  if not (n.startswith(('R','Block','Motor')) or n in ('F1','F2','CaseBelt')):continue
  if n.startswith(('RVector','RGap','RGecko','RWing','RRim','RClip','RTakeup')):continue
  col=v.get('hex','#a6b6c7')
  if n=='RFoot':col='#536c82'
  if n=='RBridge':col='#569b95'
  if n.startswith(('RBHead','RStop')):col='#849bb0'
  if n in ('RBHead'+str(aim),'RStop'+str(aim)):col='#ffcd52'
  if n.startswith('RPost'):col='#a0c5d4'
  if n=='RArm':col='#e78d4f'
  if n in ('RStem',):col='#ebf6ff'
  if n.endswith('Belt'):col='#468eae'
  if n in ('F1','F2'):col='#85cde3'
  if n.endswith('Retain'):col='#b5becb'
  yield n,'pickup',col,v['X'],vertices(v['ref']),triangles(v['ref'])
dr.layers=layers
W,H=1744,972;pic=Image.new('RGB',(W,H),dr.BG);d=ImageDraw.Draw(pic)
def label(x,y,t,size=22,col='#dce8ef',b=False):d.text((x,y),t,font=dr.ft(size,b),fill=col,anchor='lt')
label(50,31,'9225   /   RAGNAR      •      J211-B    /    P17 BRIDGE    +    REAR TAB',20,dr.SEA,True)
label(50,72,'Same pivot. More leverage at the lower stop.',39,dr.FG,True)
original=dr.rr.RASTER
for aim,(a,cap,sub) in enumerate([(lo,'Pollen pickup   /   89.12 mm','The rear tab rests on the highlighted stop.'),(0.,'Upper travel limit   /   136 mm','The front stop sets the lift limit.')]):
 c=pose(C,a);dr.rr.RASTER=original
 p=dr.render(780,570,(.24,-1.,.18),2);pic.paste(p,(36+868*aim,155));label(55+868*aim,750,cap,27,dr.FG,True);label(55+868*aim,792,sub,23,dr.MUTED)
d.line((872,151,872,832),fill='#2e4256',width=2);d.line((53,857,1692,857),fill='#2e4256',width=2)
label(55,889,'Right side. Gold marks the active stop. Heights are pickup axle centers above the floor.',22,dr.MUTED)
label(55,928,'Outer belt, pickup axle, wheels and chassis hidden for clarity. This is a fit study, not a tested assembly.',22,dr.MUTED)
pic.save('Ragnar-9225-rear-tab.png');pic.resize((872,486),Image.Resampling.LANCZOS).save('preview.png')
