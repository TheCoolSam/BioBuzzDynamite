from pathlib import Path
import sys
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parent/'tail17'))
from tail import *
from functools import lru_cache
K=Path(__file__).resolve().parent
C,F,M,T=rear();c=pose(C,-4.)
O={**c,**M,**F};V={k:v['B'] for k,v in O.items()}
# Continuous cylinders as conservative proxies for intake rollers, exposed shafts and large OEM meshes at their service pose.
@lru_cache(None)
def get(n):
 v=O[n];ctr=v['B'].mean(0);span=np.ptp(v['B'],0)
 if 'Vector' in n or 'Gecko' in n or n in ('FL_wheel','FR_wheel'):
  R=48.15 if n.endswith('_wheel')else 24.01
  if n.endswith('_wheel'):ctr[0]=212.;ctr[2]=48.15
  else:ctr[0]=211.+82.5*cos(radians(-4));ctr[2]=136+82.5*sin(radians(-4))
  return fcl.CollisionObject(fcl.Cylinder(R,span[1]),fcl.Transform(np.array([[1.,0.,0.],[0.,0.,1.],[0.,-1.,0.]]),ctr))
 # Body and hub reach; otherwise no huge triangles unless necessary
 if n in ('Motor',) or n.endswith('barrel')or n in ('IntakeAxle','RStem','LStem') or v['model']=='h09':
  return fcl.CollisionObject(fcl.Box(*np.maximum(span,.01)),fcl.Transform(ctr))
 p=points(v);f=triangles(v['ref']).astype('int32');s=fcl.BVHModel();s.beginModel(len(f),len(p));s.addSubModel(p,f);s.endModel();return fcl.CollisionObject(s)
def probe(n,local,orient,u,L=105,H=45,r=1.9,h=6.):
 v=O[n];m=v['X'];d=m[:,:3]@orient;a=radians(u)
 R=np.array([[cos(a),0.,-sin(a)],[0.,1.,0.],[sin(a),0.,cos(a)]])
 d=R@d;datum=np.array([211.,0.,136.])
 if n=='F2':datum=np.array([247.,0.,136.+sqrt(82.5**2-36.**2)])
 if n=='W1':datum=np.array([211.+82.5*cos(radians(-4.)),0.,136.+82.5*sin(radians(-4.))])
 start=R@(m[:,:3]@local+m[:,3]-datum)+datum
 mat=np.array([np.cross(np.array([0.,1.,0.]),d),[0.,1.,0.],d]).T
 for j,(b,e,rad)in enumerate(((0.,L,r),(L,L+H,h))):
  mid=start+d*((b+e)/2);low=mid-abs(d)*(e-b)/2-rad;high=mid+abs(d)*(e-b)/2+rad
  tool=fcl.CollisionObject(fcl.Cylinder(rad,e-b),fcl.Transform(mat,mid))
  for k,bb in V.items():
   if k==n or np.any(low>bb[1]) or np.any(high<bb[0]):continue
   if fcl.collide(tool,get(k),fcl.CollisionRequest(),fcl.CollisionResult()):return ('bit' if not j else 'handle')+':'+k
 return ''
def scan(tag):
 from collections import Counter
 out={}
 for n in ['RHub','RPivotStay','F1','F2','W0','W1']:
  if n in ('RHub','RPivotStay'):
   axes=[(np.array([-36.1047,-5.5583,12.8614]),np.array([-1.,0.,0.]))]
  else:
   v=[np.array([0.,-1.,0.]),np.array([-sqrt(3)/2,.5,0.])]
   axes=[(r*9.5,r)for r in v]
  out[n]=[]
  for j,(p,d)in enumerate(axes):
   vals=[probe(n,p,d,u)for u in range(0,360,5)]
   ok=np.array([i*5 for i,v in enumerate(vals)if not v]);es=[str(i)+'…'+str(k)for i,k in [(a[0],a[-1]) for a in np.split(ok,np.where(np.diff(ok)>5)[0]+1)if len(a)]]
   print(tag,n,j,es,Counter(vals).most_common(4),flush=True);out[n].append(es)
 (K/('access_'+tag+'.json')).write_text(json.dumps(out,indent=2))
scan('on')
O={**c,**M};V={k:v['B']for k,v in O.items()}
scan('off')
