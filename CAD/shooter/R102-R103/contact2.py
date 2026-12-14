import math,json
import numpy as np
from pathlib import Path
P=Path(__file__).parent
R=json.loads((P/'search.json').read_text())
def route(z0,t,dist):
 th=math.radians(t);ws=np.array([math.cos(th),math.sin(th)])
 advance=np.arange(0.,dist,.25)
 return np.r_[np.c_[np.zeros(25),np.linspace(z0-6,z0,25)],(np.array([0.,z0])+advance[:,None]*ws)]
def score(q,tag,z0, t, yoff=.6):
 d,x,z,deg,delta,*_=q
 r=35.56 if tag=='Pollen' else 45.974; rad=d/2.
 u=math.radians(deg)
 a=np.array([-math.sin(u),math.cos(u)])
 p=route(z0,t,65.)
 off=p-[x,z]
 s=33.+rad+(delta if tag=='Nectar' else 0)
 axial=off@a
 tx=np.sqrt(np.maximum(0,(off**2).sum(1)-axial**2))
 rr=np.hypot(np.maximum(0,np.hypot(s+yoff,tx)-rad+.6),np.maximum(0,np.abs(axial)-7.8))
 W=r-.65-rr
 c=r+48.-np.linalg.norm(p-[90.,248.],axis=1)
 reaches=np.flatnonzero(c>=2.)
 ends=int(reaches[0]) if len(reaches) else len(p)-1
 path=p[:ends+1]
 good=W[:ends+1]
 return min(good[24:]), max(W),np.around(path[-1],3).tolist(),W[24],c[ends],path.tolist()
res=[]
for q in R:
 if q[5]<2. or q[4]!=6:continue
 for zp in (210.,212.,214.):
  for dh in (4.,7.,10.):
   zn=zp+dh
   if zn>224.974:continue
   for a in (35,40,45,50,55,60,65,70):
    if abs(a-q[3])>10:continue
    ss=[score(q,s,b,a)for s,b in zip(('Pollen','Nectar'),(zp,zn))]
    if any(v[-2]<1.99 for v in ss):continue
    res.append([min(v[0]for v in ss),q,zp,zn,a,ss])
res.sort(reverse=True,key=lambda q:q[0])
for q in res[:8]:print(q[:5],[(k[0],k[2],k[3],k[4])for k in q[-1]])
(P/'contact2.json').write_text(json.dumps(res[:40],indent=1))
