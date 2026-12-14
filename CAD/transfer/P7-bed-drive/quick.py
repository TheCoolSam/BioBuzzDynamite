"""Conservative broad phase for P7. Positive separation proves separation for modeled pairs only; overlapping AABBs are inconclusive."""
from bed_drive import *
import numpy as np
def quick():
 v=updated(base()); d={}
 for size in ('Pollen','Nectar'):
  d[size]=atlas({k:g for k,g in scene(v,size,pitch=0.).items() if k.startswith(('P/','K/','Y/'))},[20,-130,-5],[253,130,155])
 out=[]
 for name,p in [('front',F),('rear',R)]:
  for y in YPLANES:
   xs=[]
   for s,c in d.items():
    for n,B,_ in c:
     # A union of short boxes around the belt centerline safely encloses the two spans plus wheels.
     if B[0,1] > y+BW/2+2 or B[1,1]<y-BW/2-2:continue
     N=64
     ctr=np.linspace(A,p,N+1)
     dist=[]
     for t,z in zip(ctr[:-1],ctr[1:]):
      Q=np.array([[min(t[0],z[0])-RW,y-BW/2.,min(t[1],z[1])-RW],[max(t[0],z[0])+RW,y+BW/2.,max(t[1],z[1])+RW]])
      dist.append(sep(Q,B))
     if min(dist)<2.:xs.append([s,n])
   out.append(dict(output=name,offset=y,broadphase_pairs=xs))
 report(D/'quick.json',out)
 for name in ('front','rear'):
  ranks=sorted((len(x['broadphase_pairs']),x['offset']) for x in out if x['output']==name)
  print(name,ranks,flush=True)
if __name__=='__main__':quick()
