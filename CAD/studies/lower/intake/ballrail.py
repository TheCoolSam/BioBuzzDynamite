"""Exact mesh layout screen of centered-cargo travel, not feed/contact proof."""
import itertools
from pathlib import Path
import numpy as np
from rig import *
W=Path(__file__).resolve().parent
def atlas(d,lo,hi):
 rows=[]
 for n,q in d.items():
  b=bound(q)
  if ((b[1]<lo)|(b[0]>hi)).any():continue
  rows.append((n,b,obj(q)))
 return rows
def sphere(x,y,z,r,rows,cutoff):
 xyz=np.array([x,y,z]);M=abs
 p=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(xyz.astype(float)))
 vals=[]
 for n,b,q in rows:
  z=np.maximum(0,np.maximum(b[0]-xyz,xyz-b[1]))
  if (z@z)>(r+cutoff)**2:continue
  vals.append((gap(p,q),n))
 return min(vals,default=(cutoff,'>cutoff'))
def scan():
 v=base()
 out={}
 for size,r in RADII.items():
  d=scene(v,size,pitch=-20.0)
  d={n:q for n,q in d.items() if n.startswith(('K/','Y/','P/'))}
  rows=atlas(d,[-65.,-51.,0.],[264.,51.,220.])
  print(size,'fixtures',len(rows),flush=True)
  case={}
  for x in [216,208,204,200,195,190,185,180,175,170,165,160,155,150,145,140,135,130,120,110,100,90,80,70,60,50,45,40,35,30,25,20,15,10,8,5,2.5,0]:
   qs=[]
   for z in np.arange(np.ceil(r+1.5),170.1,1.):
    a=min(sphere(x,y,z,r,rows,6.) for y in [-5.,0.,5.])
    if a[0]>=1.5:qs.append((float(z),float(a[0]),a[1]))
   groups=[]
   for q in qs:
    if len(groups) and q[0]-groups[-1][-1][0]<1.1:groups[-1].append(q)
    else:groups.append([q])
   case[str(x)]=[[g[0],g[-1],max(g,key=lambda a:a[1])]for g in groups]
   print(size,x,[(g[0],g[-1])for g in groups],flush=True)
  out[size]=case
 report(str(W/'ballrail.json'),out)
scan()
