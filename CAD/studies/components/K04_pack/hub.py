"""Trace nominal hub and wheel contact using exact OEM BRep. Does not alter K04A."""
from variant import *
def body():
 m=new_body();results={}
 for c,s in [('FL',1),('FR',-1)]:
  w=m[c+'_wheel'];h=m[c+'_hub'];outer=[]
  for j,b in enumerate(w.solids()):
   p=k.bo(b)
   if np.min(p[:,1]*s)>160.1:continue
   for i,a in enumerate(h.solids()):
    q=k.bo(a)
    if not k.inter(q,p):continue
    common=k.common(a,b)
    if common<.000001:continue
    overlap=a.intersect(b)
    bnd=[k.bo(e,True).round(5).tolist()for e in overlap.solids()]
    print(c,j,i,common,bnd,flush=True)
    outer.append(dict(wheel=j,hub=i,volume=common,boxes=bnd))
  results[c]=outer
 Path('hub.json').write_text(json.dumps(results,indent=1))
if __name__=='__main__':body()
