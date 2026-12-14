"""Face-pair prefiltered OCCT check of rail button head to motor under K04B, no triangulated contact assumptions."""
from edge import *
def AABBgap(bounds1,bounds2):
 return np.linalg.norm(np.maximum(np.maximum(bounds1[0]-bounds2[1],bounds2[0]-bounds1[1]),0))
def test(a,b,bound,tag):
 ba=k.bo(a,True)
 # Motor may have a thread-rich interior. Only exact boundary distances within the previously measured +0.2 search limit can be minimal.
 cand=[]
 for s in b.solids():
  if AABBgap(ba,k.bo(s,True))>bound+1e-4:continue
  for p in s.faces():
   box=k.bo(p,True)
   if AABBgap(ba,box)>bound+1e-4:continue
   cand.append((p,box))
 ac=[(f,k.bo(f,True)) for f in a.faces()]
 pairs=[(AABBgap(x,y),f,g) for f,x in ac for g,y in cand if AABBgap(x,y)<=bound+.0001]
 print(tag,'narrow pairs',len(pairs),flush=True)
 upper=bound;tested=0
 for threshold,f,g in sorted(pairs,key=lambda t:t[0]):
  if threshold>upper+.0001:break
  tested+=1
  upper=min(k.dist(f,g),upper)
 assert upper<bound
 print(tag,'min',upper,'tested',tested,flush=True)
 return dict(distance=upper,bound=bound,tested=tested,candidates=len(pairs))
if __name__=='__main__':
 m=build();reports={}
 for which,axis,limit in [(0,'R',2.61),(2,'F',4.11)]:
  for side in 'RL':
   a='Rail'+side+str(which)+'_I1';b=axis+side+'_barrel'
   reports[a]=test(m[a],m[b],limit,a)
   Path(B/'face_distances.json').write_text(json.dumps(reports,indent=1))
