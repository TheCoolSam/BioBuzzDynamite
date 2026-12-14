import numpy as np, fcl,json
from math import *
from pathlib import Path
def scene(q):
 m=Path('/tmp/rgn_'+q);a=json.load(open(m/'parts.json'));b=np.load(m/'display.npz');c={}
 for n,p in a.items():
  j=p['id']
  if j not in c:c[j]=(b['v'+j].astype('float64'),b['f'+j].astype('int32'))
  M=np.array(p['M']);p['obj']=(*c[j],M)
 return a
def solid(p,M=None):
 v,f,A=p['obj'];m=A if M is None else M
 s=fcl.BVHModel();s.beginModel(len(f),len(v));s.addSubModel(v,f);s.endModel()
 return fcl.CollisionObject(s,fcl.Transform(m[:3,:3],m[:3,3]))
def yawz(t):
 x=radians(t);return np.array([[cos(x),-sin(x),0.],[sin(x),cos(x),0.],[0.,0.,1.]])
def multi():
 k=scene('k02');d=scene('y05')
 m=solid(d['GLR'])
 crew={n:solid(v)for n,v in k.items() if not n.startswith(('Inner','Guard'))}
 drive={n:solid(v)for n,v in d.items() if n.startswith('Y')and not n.startswith(('YawGear','YawBase','YawBolt'))}
 def close(m,crew):
  ans=[]
  for n,v in crew.items():
   r=fcl.DistanceResult();dist=fcl.distance(m,v,fcl.DistanceRequest(),r)
   if dist<4.:ans.append((round(dist,3),n))
  return sorted(ans)
 for sx in (1,-1):
  for x in (-57.,-56.5,-56.,-55.,-54.,-53.,-44.,-43.,-42.,-41.,-40.,-38.,60.):
   m.setTransform(fcl.Transform(np.array([[0.,sx,0.],[-sx,0.,0.],[0.,0.,1.]]),np.array([x-3.5*sx,132.*sx,104.57])))
   poses={}
   if sx==1:
    for j in (17,16,15,14,13):
     R=yawz((17.-j)*360/140.)
     for n,v in drive.items():
      M=R@d[n]['obj'][2];v.setTransform(fcl.Transform(M[:,:3],M[:,3]))
     poses[j]=close(m,drive)
   print(sx,x,close(m,crew),poses,flush=True)
if __name__=='__main__':multi()
