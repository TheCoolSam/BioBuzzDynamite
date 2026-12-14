"""R98 joined editable assembly. Coordinates identical to Astra. All drawing and hardware outputs on HOLD.
No STL is used to rebuild solids. old H12 and all inherited cable envelopes remain available as a separate named clash case.
"""
from hood97 import *
from localorigin import alter
import json,sys,os,collections,argparse,csv
from localview import data
from pathlib import Path
from functools import lru_cache
@lru_cache(None)
def part(sku):
 return src(sku)
def center(s):
 v=s.bounding_box().center()
 return mv(s,T(-v.X,-v.Y,-v.Z))
def cylinder(p,a,r,w):
 return b.Plane(origin=tuple(p),z_dir=tuple(a)).location*b.Cylinder(r,w)
@lru_cache(None)
def gecko(sku,ax):
 # The verified goBILDA 32 and 48 STEP origins are their axle midpoints, with source axis +Y.
 # The original R98 native bounding-box recenter is zero. Independent check via OEM face extrema in datums99.py.
 assert sku in ('3632-4008-0032','3632-4008-0048')and ax in (1,2)
 return part(sku) if ax==1 else mv(part(sku),X(90.))
@lru_cache(None)
def R53belt():
 def form(r,w):
  return cylinder((0,0,134.585),(1,0,0),r,w)+cylinder((0,0,114.585),(1,0,0),r,w)+b.Pos(0,0,124.585)*b.Box(w,2*r,20.)
 return form(14.415,9.)-form(11.47,10.)
@lru_cache(None)
def R53cheek(h):
 z0,z1=114.585,134.585
 o=b.Pos(0.,h*4.,124.585)*b.Box(3.43,14.,34.)
 for z in [z0,z1]:o+=cylinder([0,0,z],[1,0,0],9.2,3.43)
 o+=cylinder([0,h*10,115.4],[0,1,0],5.,10.)
 for z in [z0,z1]:o-=cylinder([0,0,z],[1,0,0],7.,7.)
 o-=cylinder([0,h*10,115.4],[0,1,0],3.05,15.)
 assert held(o)
 return o
def feeders(f=0.,legacy=False):
 # R53 fixed assembly, including all stock placements, guide rod and shaft envelopes.
 # R66 first-shaft Y21 variation, R62 second. No connection or motor hidden in these envelopes.
 out={};r=35.56+f*(45.974-35.56)
 def add(n,s,a,sku,ident,group,col='#81a0b7'):
  out[n]=dict(s=mv(s,a),A=a,master=s,sku=sku,ref=ident,unit=group,col=col)
 pulley=part('3417-4008-0016').rotate(b.Axis.Y,90)
 brg=center(part('1611-0514-4008').rotate(b.Axis.Z,-90))
 tbelt=R53belt()
 for sg in [-1,1]:
  y=sg*(r-6.5+14.415);prefix=f'F/{sg}_'
  for z in [114.585,134.585]:
   add(prefix+'16T_'+str(z),pulley,T(0,y,z),'3417-4008-0016','pulley','stator')
   add(prefix+'REX_'+str(z),cylinder([0,0,0],[1,0,0],4.66,50),T(0,y,z),'REX swept shaft envelope','rex50','stator')
   for h in [-1,1]:add(prefix+f'bearing{h}_'+str(z),brg,T(h*20,y,z),'1611-0514-4008','flanged','stator')
  add(prefix+'120_5M_9',tbelt,T(0,y,0),'R53 belt blank including tooth zone','loop53','stator','#c9a257')
  cheek=R53cheek(sg)
  for h in [-1,1]:
   add(prefix+f'cheek{h}',cheek,T(h*20.,y,0),'R53 sliding cheek seat study',f'cheek53_{sg}','stator','#4eb7b1')
   add(prefix+f'rod{h}',cylinder([0,0,0],[0,1,0],3.,24.414),T(h*20,sg*(40.767-6.5+14.415+10.),115.4),'R53 guide rod envelope','rod53','stator')
 w0=gecko('3632-4008-0032',1);w1=gecko('3632-4008-0048',2)
 A0=alter(0.,169.,r,90.,0.,16.,7.2);A1=alter(7.,200.,r,118.-4.*f,45.,24.,8.)
 for h in [-1,1]:
  for j,Q in enumerate([A0[h],A1[h]]):
   x,a=Q['at'],Q['axis'];t=mat(b.Plane(origin=tuple(x),z_dir=tuple(a)).location)
   pref=f'R/{32 if j==0 else 48}_{h}_';code='3632-4008-'+('0032' if j==0 else '0048')
   add(pref+'Gecko',w0 if j==0 else w1,T(*x) if j==0 else t,code,'g'+str(j),'receiver','#e3a155' if j else '#61b1d5')
   d,L,bs=(13.,24.,21.) if j==0 and not legacy else (14.,26.,24.)
   add(pref+'REX',cylinder([0,0,0],[0,0,1],4.66,L),t@T(0,0,d),'REX provisional cylinder','axle'+str(int(L)),'receiver')
   add(pref+'bearing',cylinder([0,0,0],[0,0,1],7.5,5.),t@T(0,0,bs),'15 x 5 bearing allowance','bearing75','receiver')
 return out
def packfeed(fd):
 cache={}
 for n,g in fd.items():cache[g['ref']]={**g,'sku':'Envelope record '+g['sku']}
 refs=packed(cache,'98')
 return {n:{**refs[q['ref']],'T':q['A'],'sku':q['sku']} for n,q in fd.items()}
def transform(group,m):
 return {n:rig.placed(q,m@q['T']) for n,q in group.items()}
class Joined:
 def __init__(self):
  self.v,self.M,self.R,self.H,self.C=candidate();self.feed={}
  self.masters={g['key']:m[n]['master']for m,t in ((self.M,self.R),(self.H,self.C))for n,g in t.items()}
 def feed_at(self,f=0.):
  if f not in self.feed:
   fd=feeders(f);r=packfeed(fd);self.masters.update({q['key']:fd[n]['master']for n,q in r.items()});self.feed[f]=r
  return self.feed[f]
 def solid(self,t):
  k=t['key']
  return mv(self.masters[k] if k in self.masters else restore(k),t['T'])
 def group(self,tag='Pollen',pitch=-20.,yaw=0.,arm=None,legacy=False,travel=None,f=None):
  if f is None:f=float(tag=='Nectar')
  if travel is None:travel=28*f
  feed=self.feed_at(f);u=Z(yaw)
  d=scene(self.v,tag,pitch,yaw,arm,slide=20.7*f)
  fr={n:q for n,q in d.items() if n!='Y/Deck' and not n.startswith('H/')}
  tower={n:q for n,q in fr.items()if n.startswith('Y/')and q['unit']=='tower'}
  world={n:q for n,q in fr.items()if n not in tower}
  if legacy:hood={n:q for n,q in scene(self.v,tag,pitch,yaw,arm).items()if n.startswith('H/')}
  else:
   _,s,a,c,_=assemble(self.v,self.R,self.C,tag,pitch,s=20.7*f,travel=travel)
   hood=transform({**s,**a,**c},u)
  land=transform({'I/'+k:q for k,q in moved(self.R,travel).items()},u)
  stat={n:q for n,q in feed.items()if n.startswith('F/')}
  recv=transform({n:q for n,q in feed.items()if n.startswith('R/')},u)
  return dict(frame=world,tower=tower,hood=hood,land=land,fixed=stat,receiver=recv)
 def scene(self,*args,**kwargs):
  groups=self.group(*args,**kwargs)
  return {n:t for g in groups.values()for n,t in g.items()}
def passport(a):
 p=a.group();old=a.group(legacy=True);q=a.scene()
 z=rig.size_report(q,False)
 totals={n:len(c) for n,c in p.items()}
 print('R98 groups',totals,'total',len(q),z,flush=True)
 outs={n:k['key']for n,k in old['hood'].items()if n not in p['hood'] or k['key']!=p['hood'][n]['key']}
 wires={n:t['info'] if 'info'in t else '' for n,t in q.items()if 'Cable' in n or 'lead'in n}
 assert len(wires)==9
 fq={k:v for k,v in q.items()if k.startswith('F/')}
 print('fixed',len(fq),'bounds',rig.size_report(fq)['minmax'],flush=True)
 report(D/'state98.json',dict(totals=totals,mesh_pollen_start=z,omitted_or_replaced_H12=outs,existing_cables=wires,
  unmodeled=['fixed transfer bracket, powertrain, nuts and wire routes','actual receiver bearing plates and shaft retention','complete harnesses, slack, wire covers and connections','Flower ramp and deployment','Limelight and odometry unless separately supplied','size actuators','full roller train between front pickup and R53']))
 with (D/'assembly98.csv').open('w')as fp:
  wr=csv.writer(fp);wr.writerow(['name','SKU or description','key','unit','4x4 row-major pose mm','disposition'])
  for n,t in q.items():wr.writerow([n,t['sku'],t['key'],t['unit'],' '.join(f'{k:.10g}'for k in t['T'].ravel()),'HOLD'])
 view(q,'R98  /  Integrated Pollen start study','R53 throat     •     R66 receiver     •     Raised hood at −20°     /     Unpowered feed and incomplete mounts', 'R98-Pollen.png',eye=(1.24,-1.45,.89),dim=(1550,1150))
if __name__=='__main__':passport(Joined())
