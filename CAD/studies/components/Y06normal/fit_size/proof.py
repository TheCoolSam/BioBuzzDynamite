from split import *
import sys,os
root=Path(__file__).resolve().parent;sys.path.insert(0,str(root.parent));sys.path.append(str(root.parents[2]/'ragnar_shooter_dec12/C23'))
import outside06 as dr
from PIL import Image,ImageDraw,ImageFont
C,F,M,tools=pivot();c=pose(C,-4.);os.chdir(root)
def layer():
 for n,v in c.items():
  if not (n.startswith(('R','Block','Motor')) or n in ('W0','W1','IntakeBelt','F1','F2','CaseBelt')):continue
  if n.startswith(('RVector','RGap','RGecko','RWing','RRim')):continue
  col=v.get('hex','#a6b6c7')
  if n=='RFoot':col='#657b92'
  if n=='RBridge':col='#70cec0'
  if n.startswith(('RBHead','RStop')):col='#ffae58'
  if n.startswith('RPost'):col='#a0c5d4'
  if n=='RArm':col='#da8b52'
  if n in ('RStem','RClip'):col='#ebf6ff'
  if n.endswith('Belt'):col='#468eae'
  if n in ('W0','W1','F1','F2'):col='#85cde3'
  if n.endswith('Retain'):col='#b5becb'
  yield n,'pickup',col,v['X'],vertices(v['ref']),triangles(v['ref'])
dr.layers=layer
if __name__=='__main__':
 base=dr.render(1240,642,(-1.,-.64,.45),2)
 W,H=1312,922;pic=Image.new('RGB',(W,H),dr.BG);pic.paste(base,(36,100));d=ImageDraw.Draw(pic)
 def label(x,y,t,size=22,col='#dce8ef',b=False):d.text((x,y),t,font=dr.ft(size,b),fill=col,anchor='lt')
 label(50,28,'9225    /    RAGNAR      +      P17 INTERFACE STUDY',18,dr.SEA,True)
 label(50,66,'Two fixed bearings on each short pivot',33,dr.FG,True)
 d.line((50,760,1262,760),fill='#2e4256',width=2)
 label(50,786,'Right side    •    3.43 mm bridge in teal    /    Round end stops in amber',23,dr.FG,True)
 label(50,833,'Pickup shaft, wheels and chassis hidden to show the drive. The outer guard carries no bearing.',21,dr.MUTED)
 label(50,866,'Packaging study only. Load, clamp access, keeper screws and handoff remain unverified.',21,dr.MUTED)
 pic.save('Ragnar-9225-bridge.png')
 pic.resize((787,553),Image.Resampling.LANCZOS).save('bridge-preview.png')
