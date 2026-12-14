"""H12 against exact H09 replay. Local movement never releases a deck or a chassis."""
from pathlib import Path
import sys,os,json,math,numpy as np,fcl
os.environ['OUT_H09']=os.environ.get('OUT_H12','/tmp/rgn_h12')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'H10'))
from poses import *
from functools import lru_cache
from itertools import product
Y=json.loads((Path(os.environ.get('OUT_Y06','/tmp/rgn_y06'))/'parts.json').read_text())
K=json.loads((Path(os.environ.get('OUT_K03','/tmp/rgn_k03'))/'parts.json').read_text())
D=json.loads((Path(os.environ.get('OUT_P12','/tmp/rgn_p12'))/'parts.json').read_text())
def delta(n):return n.startswith(('Shoe_','Bridge','GuideFix_','Guide_rod_','Bronze_','Front_shoe_','Rear_shoe_','CapBolt_','Gray_','Orange_','Embed'))
def bb(x):return np.array([x.min(0),x.max(0)])
@lru_cache(62)
def verts(j):return L['v'+j]
@lru_cache(14)
def data(j):
 x=verts(j);f=L['f'+j];g=fcl.BVHModel();g.beginModel(len(f),len(x));g.addSubModel(x,f);g.endModel();return g
def mesh(k,A):return verts(P[k]['id'])@A[:3,:3].T+A[:3,3]
def obj(k,A):return fcl.CollisionObject(data(P[k]['id']),fcl.Transform(np.ascontiguousarray(A[:3,:3]),np.ascontiguousarray(A[:3,3])))
def distance(a,b):return fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
def overlap(a,b):return bool(fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult()))
def near(B,C):return np.linalg.norm(np.maximum(0,np.maximum(B[0]-C[1],C[0]-B[1])))
def xy(a):
 b=np.array(a);return np.linalg.norm(np.maximum(0,np.maximum(b[0,:2],-b[1,:2])))
def bound():
 c=[k for k in P if delta(k)]
 # Angle product bound conservative for each vertex, including endpoints.
 x0,x1=np.radians([3.5,47.5]);R=float('-inf');low=float('inf');high=float('-inf');w={}
 for k in c:
  pts=mesh(k,np.linalg.inv(m0)@neutral[k]);x,y,z=bb(pts).T.copy()
  if P[k]['unit']=='slide':x+=np.array([-40,2])
  else:assert P[k]['unit']=='fixed'
  def pr(x,c):
   a=np.outer(x,c);return np.array([a.min(),a.max()])
  u=np.cos([x0,x1]);v=np.sin([x0,x1])
  X=pivot[0]+pr(x,u)+pr(z,v);Z=pivot[2]+pr(-x,v)+pr(z,u)
  R0=math.hypot(abs(X).max(),abs(y).max())
  if R0>R:R=R0;w['r']=k
  if Z.min()<low:low=Z.min();w['low']=k
  if Z.max()>high:high=Z.max();w['high']=k
 rlim=min(xy(q[p+'_bounds'])for p in ('Pollen','Nectar','Stowed')for q in D.values())
 return dict(delta=namer(c),pivot=pivot.tolist(),Z_min=low,Z_max=high,r=R,witness=w,P12_radial=rlim-R,K03_vertical=low-max(q['bounds'][1][2]for q in K.values()),Y06_vertical=low-max(q['bounds'][1][2]for q in Y.values()))
def namer(c):return list(c)
def sweep():
 src=[k for k in P if delta(k)]
 ext=[k for k,q in P.items()if q['unit']not in ('fixed','slide','arm','follower')]
 nominal={}; hits={};count=0;broad=0
 # Exclude only exact hinge stack intended pairs, but report all contacts separately.
 for p in range(-22,23):
  a=setup(0,p);ea={k:bb(mesh(k,a[k]))for k in ext}
  eo={}
  for s in (0.,-2.,21.6976768075,37.5,40.):
   a=setup(s,p)
   for k in src:
    if s!=0 and P[k]['unit']=='fixed':continue
    B=bb(mesh(k,a[k]));o=None
    for n,C in ea.items():
     count+=1
     if np.max(np.maximum(B[0]-C[1],C[0]-B[1]))>3.:continue
     if n not in eo:eo[n]=obj(n,a[n])
     if o is None:o=obj(k,a[k])
     h=eo[n];broad+=1;key=k+'/'+n
     if overlap(o,h):hits.setdefault(key,[]).append([p,s])
     elif p in (-22,-20,0,20,22):
      d=distance(o,h)
      if d<3. and (key not in nominal or d<nominal[key][0]):nominal[key]=[d,p,s]
  if p%5==0:print('p',p,count,broad,list(hits))
 return dict(count=count,broad=broad,hits=hits,nearest=nominal)
if __name__=='__main__':
 b=bound();print('bound',b);Path('bound.json').write_text(json.dumps(b,indent=1))
 v=sweep();print(len(v['hits']),v['nearest']);Path('exterior.json').write_text(json.dumps(v,indent=1))
