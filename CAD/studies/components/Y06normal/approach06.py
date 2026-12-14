"""Nominal insertion in an otherwise empty chassis at the original deck datum.
Uses conservative yaw tooth tip envelopes; rigid profile alignment checked separately in meshpath06.
"""
from fast06 import *
from functools import lru_cache
def go():
 d=scene('y06');d.update({n:v for n,v in scene('k03').items()if n in ('Inner_L','Inner_R')})
 c={n:v for n,v in d.items()if (n=='YawPin' or (n.startswith('Y')and not n.startswith(('YBar','YAttach','Yaw'))))}
 s={n:v for n,v in d.items()if n not in c and n!='Deck'and not n.startswith(('YawBolt','YBar','YAttach'))}
 u=np.array([-cos(radians(17*360/140)),sin(radians(17*360/140)),0.])
 @lru_cache(maxsize=8)
 def body(n):return solid(s[n])
 def dist(a,b):
  return fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
 def boxgap(a,b):return np.linalg.norm(np.maximum(0.,np.maximum(a[0]-b[1],b[0]-a[1])))
 ans=[]
 for n,v in c.items():
  o=solid(v);M=v['obj'][2]
  b=np.array(v['bounds'])+u*4.5
  b[1,2]+=80.
  for key,p in s.items():
   if key=='YawBase'and n=='YBridge':continue # seated feet, move vertically away from plane
   if boxgap(b,np.array(p['bounds']))>4.:continue
   zmax=min(80.,np.ceil((np.array(p['bounds'])[1,2]-b[0,2]+4.)*2.)*.5)
   if zmax<0:continue
   B=body(key);vals=[]
   for z in np.arange(0.,zmax+.001,.5):
    o.setTransform(fcl.Transform(M[:3,:3],M[:,3]+u*4.5+[0.,0.,z]))
    vals.append(dist(o,B))
   mn=min(vals)
   if mn<4.1:
    ans.append([round(mn,5),n,key,vals.index(mn)*.5])
    print(ans[-1],flush=True)
 Path('approach06.json').write_text(json.dumps(dict(method='Mesh distance at every 0.5 mm Z + AABB elimination; open working area before attaching the upper assembly. YBridge foot seats on plate intentionally. Clamp bars and their four bolts are off, cabling, hands and loads excluded.',unit=u.tolist(),poses='up to 80 mm vertical approach at +4.5 mm outward',closest=sorted(ans)),indent=1))
if __name__=='__main__':go()
