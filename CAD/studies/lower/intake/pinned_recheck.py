"""Fast full ROI replay of pinned straight+tail coordinates, not optimization."""
from direct33 import *
def recheck():
 prev=loadjson(D/'direct33.json');v=updated(base());out={}
 for tag,r in RADII.items():
  d=scene(v,tag)
  q=atlas({n:g for n,g in d.items() if n.startswith(('K/','Y/','P/'))},[-48.,-100.,-3.],[315.,100.,200.])
  pa=path(r);h=.442 if tag=='Pollen'else .713
  m=[];last=None
  for name,phiAdj in (('straight',68.),('elbow_and_throat',None)):
   for i,c,ang,old,_ in prev[tag][name]:
    x,_,z=c;phi=old if phiAdj is None else phiAdj
    t=record(r,pa,x,z,q,phi=phi,theta=ang,hole=h,finish=list(nose(r).values())if phiAdj is None else None)
    if t is None:
     m.append([name,'FAIL',x,z,phi]);continue
    # Check adjacent hardware with same nominal active path in each size.
    w='PASS' if last is None or (last[4][1]>=t[4][0] and not clash(last[-1],t[-1])) else 'ADJACENCY FAIL'
    m.append([name,w,x,z,phi,t[4]])
    last=t
  print(tag,m,flush=True)
  out[tag]=m
 report(str(D/'pinned_recheck.json'),out)
if __name__=='__main__':recheck()
