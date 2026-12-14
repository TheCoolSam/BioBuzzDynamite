import numpy as np,json,fcl,sys
from pathlib import Path
from scipy.spatial import ConvexHull
from functools import lru_cache
from math import *
files={}
def load(st):
 out={}
 for m in ('k03','h09','p12','y06'):
  base=Path('/tmp/rgn_'+m);files[m]=np.load(base/'display.npz')
  for n,q in json.load(open(base/'parts.json')).items():
   q['name']=n;q['model']=m;q['X']=np.array(q.get(st,q.get('M')));q['B']=np.array(q.get(st+'_bounds',q.get('bounds')));q['ref']=(m,q['id']);out[n]=q
 return out
@lru_cache(maxsize=4)
def vertices(k):return files[k[0]]['v'+k[1]]
@lru_cache(maxsize=4)
def triangles(k):return files[k[0]]['f'+k[1]]
def points(q):
 M=q['X'];return vertices(q['ref'])@M[:,:3].T+M[:,3]
def model(q,low,high):
 V=points(q);faces=triangles(q['ref']);msk=np.ones(len(faces),dtype='bool')
 for k in range(3):
  x=V[:,k][faces];msk&=(x.min(axis=1)<=high[k])&(x.max(axis=1)>=low[k])
  if not msk.any():return
 i,f=np.unique(faces[msk].ravel(),return_inverse=True);V=V[i];f=f.reshape(-1,3).astype('int32')
 s=fcl.BVHModel();s.beginModel(len(f),len(V));s.addSubModel(V,f);s.endModel()
 return fcl.CollisionObject(s)
def pair(A,B,margin=.0):
 low=np.maximum(A['B'][0],B['B'][0])-margin-.001;high=np.minimum(A['B'][1],B['B'][1])+margin+.001
 if np.any(low>high):return None
 a=model(A,low,high)
 if a is None:return None
 b=model(B,low,high)
 if b is None:return None
 if fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult()):return -1.
 if margin>0.:return round(fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult()),4)
 return None
def shift(v,delta):
 d=dict(v);d['B']=v['B']+delta;d['X']=v['X'].copy();d['X'][:,3]+=delta;return d
def square(x):
 pts=[]
 for n,v in x.items():
  b=v['B']
  if b[0,0]>-135 and b[1,0]<240 and b[0,1]>-200 and b[1,1]<200:continue
  if 'Vector' in n:continue
  vv=points(v)[:,:2];pts.append(vv[ConvexHull(vv).vertices])
 pts=np.vstack(pts);pts=pts[ConvexHull(pts).vertices];th=np.linspace(0,np.pi/2,9001)
 sw=np.maximum(np.ptp(pts@np.array([np.cos(th),np.sin(th)]),axis=0),np.ptp(pts@np.array([-np.sin(th),np.cos(th)]),axis=0))
 err=np.linalg.norm(np.ptp(pts,0))*radians(.005);print('min side lower bound',float(sw.min()-err),'at grid yaw',np.degrees(th[sw.argmin()]),'grid min',float(sw.min()),flush=True)
def screen(x):
 f={n:v for n,v in x.items() if v['model']!='p12'};p={n:shift(v,[-68.,0,0])for n,v in x.items()if v['model']=='p12'}
 hits=[]
 for n,v in p.items():
  if 'Vector'in n:continue
  for n1,b in f.items():
   if np.any(np.minimum(v['B'][1],b['B'][1])<np.maximum(v['B'][0],b['B'][0])):continue
   if pair(v,b)==-1.:
    hits.append([n,n1]);print('hit',n,n1,flush=True)
 print('total',len(hits),flush=True)
 return hits
if __name__=='__main__':
 x=load('Pollen');square(x);w=load('Nectar');square(w)
 for st in ('Pollen','Nectar'):
  x=load(st);print(st,flush=True);res=screen(x);Path('fit_size/'+st+'_206.json').write_text(json.dumps(res,indent=1))
