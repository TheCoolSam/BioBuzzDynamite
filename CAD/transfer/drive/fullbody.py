"""Forward paddle: 2-pulley offset motor packaging against exact retained baseline meshes. HOLD."""
import json,itertools
from pathlib import Path
import numpy as np, build123d as b
from rig import gap,base,scene,sep
from updateframe import updated
from diagonal_feed import atlas,ob,cyl,box
U=Path(__file__).parent
v=updated(base()); z0=37.;x0=-39.5
keep=lambda n:n.startswith(('K/','Y/','P/','H/'))
world={}
for mode in ('Pollen','Nectar'):
 d=atlas({n:g for n,g in scene(v,mode,pitch=-20).items()if keep(n)},[-135,-140,4],[110,140,115])
 world[mode]=d
def span(A,B,py,r,h):
 D=np.array([B[0]-A[0],0.,B[1]-A[1]]); l=np.linalg.norm(D); t=D/l;y=np.array([0.,1.,0.]);w=np.cross(t,y)
 T=np.column_stack([t,y,w]);mid=np.array([(A[0]+B[0])/2,py,(A[1]+B[1])/2])+r*w
 q=np.array([l,9.,h]);e=abs(T)@q/2
 return fcl.CollisionObject(fcl.Box(*q),fcl.Transform(T,mid)), np.array([mid-e,mid+e])
import fcl
def layout(x,z,s,y,inboard):
 a=[0.,1.,0.]; sy=s*y; ss=s*(-1 if inboard else 1); py=sy+ss*14.
 return [
 ('motor shell',cyl([x,py+ss*58.275,z],a,18.75,116.55)),
 ('motor plate envelope',box([x,py,z],[43.,4.,43.])),
 ('motor pinion',cyl([x,sy,z],a,14.9,12.)),
 ('lift shaft pulley',cyl([x0,sy,z0],a,14.9,12.)),
 ('shaft extension',cyl([x0,s*(y+13)/2,z0],a,4.66,y-13.+10.)),
 ('outboard bearing reserve',cyl([x0,sy+s*10.,z0],a,7.5,5.)),
 ('belt straight span A',span([x0,z0],[x,z],sy,13.35,2.3)),
 ('belt straight span B',span([x0,z0],[x,z],sy,-13.35,2.3))]
# Reuse local exact triangles, only build the nearby BVH fixtures once.
boxscreen={}
for mode,r in world.items():
 ix=[(n,B,g) for n,B,g in r if np.any(np.isfinite(B))]
 boxscreen[mode]=ix
from functools import lru_cache
@lru_cache(maxsize=128)
def get(mode,n):
 return ob(n,next(g for name,B,g in boxscreen[mode] if name==n))
def check(items):
 count=0;best=(4.,'capped ≥4; no closer pair',None,None)
 for k,(o,A) in items:
  if A[0,2]<8.:return (-1.,'below Z8 trial floor',k,None),count
  for mode,seq in boxscreen.items():
   for n,B,_ in seq:
    if sep(B,A)>=best[0]:continue
    d=gap(o,get(mode,n));count+=1
    best=min(best,(float(d),n,k,mode))
    if d<2.0:return best,count
 return best,count
rows=[]
for s,y,L,deg,ib in itertools.product((-1,1),(30.,33.,36.,39.,45.),(180,190,200,205,210,215,220,225,230),(35,40,45,47,49,50,51,53,55,60,65),(True,False)):
 C=(L-80)/2;t=np.deg2rad(deg);x=x0+C*np.cos(t);z=z0+C*np.sin(t)
 if x>78 or z>102:continue
 p=layout(x,z,s,y,ib); d,N=check(p)
 rows.append(dict(inboard=ib,side=s,plane=y,nominal_belt_mm=L,angle=deg,center=[float(x),float(z)],nearest=d,comparisons=N))
good=sorted((r for r in rows if r['nearest'][0]>=2.),key=lambda r:(-r['nearest'][0],r['nominal_belt_mm'],r['plane'],r['angle']))
out=dict(options=len(rows),pass_count=len(good),shortlist=good[:40],all=rows,scene_parts={k:len(d)for k,d in world.items()})
(U/'fullbody.json').write_text(json.dumps(out,indent=1))
print(out['options'],out['pass_count'],good[:5],flush=True)
