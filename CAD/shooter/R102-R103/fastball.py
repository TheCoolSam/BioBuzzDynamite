from assembly98 import Joined
from rig import *
from pathlib import Path
D=Path(__file__).parent
a=Joined()
route=json.loads((D/'contact2.json').read_text())[2][-1]; result={}
for mode,idx in [('Pollen',0),('Nectar',1)]:
 hist=[]
 for pitch in (-20.,0.,20.):
  groups=a.group(mode,pitch)
  pool=[(n,bound(g),g) for k in ('hood','tower','frame') for n,g in groups[k].items()]
  rows=[]
  for x,z in route[idx][-1][24::3]:
   r=35.56 if idx==0 else 45.974
   c=np.array([x,0.,z]);bb_=(c-r,c+r)
   f=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(c))
   hit=[n for n,B,g in pool if sep(B,bb_)<.1 and gap(f,obj(g))<0]
   rows.append([x,z,hit])
  hist.append([pitch,rows]);print(mode,pitch,sorted({n for x,z,N in rows for n in N}),flush=True)
 result[mode]=hist
(D/'fastball.json').write_text(json.dumps(result,indent=2))
