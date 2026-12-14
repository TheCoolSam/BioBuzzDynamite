from fast06 import *
from functools import lru_cache
def screen():
 d=scene("y06")
 @lru_cache(maxsize=18)
 def one(n):return solid(d[n])
 out=[];tip=[]
 for n,u in d.items():
  if not n.startswith('G'):continue
  b=np.array(u['bounds'])
  for m,v in d.items():
   if n==m:continue
   if m.startswith('G') and ('_' not in m or ('_' not in n and m.startswith(n+'_'))):continue
   if m=='YawBase' and '_Side' not in n:continue
   p=np.array(v['bounds'])
   g=float(np.linalg.norm(np.maximum(np.maximum(b[0]-p[1],p[0]-b[1]),0)))
   if g>5:continue
   r=fcl.DistanceResult()
   x=fcl.distance(one(n),one(m),fcl.DistanceRequest(enable_nearest_points=True),r)
   if x<5:out.append((round(x,4),n,m,round(g,4)))
 print('near',sorted(out),flush=True)
 # A complete rotation of every tower part has minimum Z given by its tight mesh axis bounds.
 # For the only lowest moving body, verify radial bound jointly.
 rotor=[]
 for n,u in d.items():
  if u['unit']!='tower':continue
  V,F,M=u['obj'];p=V@M[:,:3].T+M[:,3];r=np.linalg.norm(p[:,:2],axis=1)
  rotor.append((round(float(p[:,2].min()),4),n,round(float(r.min()),4),round(float(r.max()),4)))
 print(sorted(rotor)[:8],flush=True)
 Path('internal06.json').write_text(json.dumps(dict(near=sorted(out),rotor=sorted(rotor)),indent=1))
if __name__=='__main__':screen()
