from verify3 import *
import sys,os
root=Path(__file__).resolve().parent;sys.path.insert(0,str(root.parent));sys.path.append(str(root.parents[2]/'ragnar_shooter_dec12/C23'))
import outside06 as dr
from PIL import Image,ImageDraw,ImageFont
C,F,M,tools=update()
c=pose(C,-4.);raw=np.load(root/'shaftparts.npz')
os.chdir(root)
def layer():
 for n,v in c.items():
  X=v['X'].copy();color=v.get('hex','#91a9b8');step=0.
  if n in ('PivotAxle','IntakeAxle'):
   yield n,'pickup','#bcc8da',X,raw['vShaft'],raw['fShaft']
   X=X.copy();X[1,3]-=106.
   yield n+'Clip','pickup','#ff9648',X,raw['vClip'],raw['fClip']
   continue
  if n in ('IntakeBelt','W0','W1'):step=-61.
  if n in ('F1','F2','CaseBelt'):step=87.
  if n in ('LPivotStay','LInboard'):step=89.
  if n.startswith('LArm'):step=107.
  if n.startswith(('SwingLock','LTakeup')):step=143.
  if n in ('W0','W1','F1','F2'):color='#80dcdf'
  if n in ('CaseBelt','IntakeBelt'):color='#3eaeae'
  if n.endswith('Foot'):color='#657f94'
  if n.endswith('Arm'):color='#e08c49'
  if 'Retain'in n:color='#a8bac7'
  if n.startswith(('SwingLock','LTakeup','LPivotStay','LInboard')):color='#f5b165'
  X[1,3]+=step
  yield n,'pickup',color,X,vertices(v['ref']),triangles(v['ref'])
dr.layers=layer
if __name__=='__main__':
 base=dr.render(1744,580,(1.05,.47,.44),2)
 base.save('service-single.png')
 W,H=1824,1030;pic=Image.new('RGB',(W,H),dr.BG);pic.paste(base,(40,122));d=ImageDraw.Draw(pic)
 def label(x,y,t,size=22,col='#dce8ef',b=False): d.text((x,y),t,font=dr.ft(size,b),fill=col,anchor='lt')
 def line(x,y,xx,yy):d.line((x,y,xx,yy),fill='#2e4256',width=2)
 label(60,37,'9225   /   RAGNAR     +     J211     /     SINGLE-PIVOT PICKUP',20,'#75d8d5',True)
 label(60,80,'What comes off to replace each belt?',40,dr.FG,True)
 label(1433,86,'Exploded at −4°  •  Front view',21,dr.MUTED)
 line(60,729,1764,729);line(874,760,874,890)
 label(60,762,'ROBOT RIGHT     /     Swing belt',25,dr.SEA,True)
 label(60,810,'Remove both E-clips. Slide both pulleys and',24)
 label(60,846,'the belt off together. The arm stays installed.',24)
 label(924,762,'ROBOT LEFT     /     Motor belt',25,dr.SEA,True)
 label(924,810,'Remove two collars, the arm and the inner pivot',24)
 label(924,846,'collar before sliding the pulleys and belt off.',24)
 line(60,914,1764,914)
 label(60,953,'Unloaded service pose, not the starting position.  Belt envelopes shown; keeper screws and cable routing still open.',22,dr.MUTED)
 pic.save('Ragnar-9225-intake-service.png')
 pic.resize((912,515),Image.Resampling.LANCZOS).save('service-preview.png')
