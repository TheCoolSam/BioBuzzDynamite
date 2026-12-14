from fast06 import *
from functools import lru_cache
def screen():
 k=scene('k03');d=scene('y06')
 @lru_cache(maxsize=24)
 def one(n):return solid((d if n in d else k)[n])
 out=[];drivers=[];drop=[]
 for n,u in d.items():
  b=np.array(u['bounds']);B=b.copy();B[1,2]+=200
  for m,v in k.items():
   p=np.array(v['bounds'])
   g=float(np.linalg.norm(np.maximum(np.maximum(b[0]-p[1],p[0]-b[1]),0)))
   if g<5.:
    r=fcl.DistanceResult();x=fcl.distance(one(n),one(m),fcl.DistanceRequest(enable_nearest_points=True),r)
    out.append((round(x,4),n,m,round(g,4)))
    if x<.001:print('touch',n,m,flush=True)
   if not n.startswith('G') and u['unit']!='tower' and m.startswith(('Inner_', 'RL_', 'RR_', 'FL_', 'FR_', 'Across')) and (B[0]<=p[1]).all()and(B[1]>=p[0]).all():drop.append([n,m])
   if not n.startswith('G') or not ('_Top' in n or '_Side' in n):continue
   a=np.array(u['M']);h=a[:3,3];f=h+a[:3,2]*105
   if any(np.minimum(h,f)>p[1]+5)or any(np.maximum(h,f)<p[0]-5):continue
   c=fcl.CollisionObject(fcl.Cylinder(3.85,105.),fcl.Transform(a[:3,:3],a[:3,3]+a[:3,2]*52.5))
   x=fcl.distance(c,one(m),fcl.DistanceRequest(),fcl.DistanceResult()) 
   if x<1.:drivers.append((round(x,4),n,m))
 print('near',sorted([o for o in out if not (o[1].startswith('G')and o[2].startswith('Inner'))])[:16],flush=True)
 print('drop',drop,flush=True);print('drivers',drivers,flush=True)
 Path('screen06.json').write_text(json.dumps(dict(distances=sorted(out),drop=drop,drivers=drivers),indent=2))
if __name__=='__main__':screen()
