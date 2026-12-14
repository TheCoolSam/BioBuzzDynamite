from rig import *
from updateframe import updated
from pair_util57 import cyl
from pathlib import Path
import json
D=Path(__file__).parent
V=updated(base());s=scene(V)
rows={}
for n,q in s.items():
 if not n.startswith('P/') or not ('Block' in n or 'StopBolt' in n) or n=='P/Block':continue
 B=bound(q);x,_,z=B.mean(0);sign=np.sign(B[0,1]);head=B[0,1]if sign<0 else B[1,1]
 end=sign*232.;g,G=cyl([x,(head+end)/2,z],[0,1,0],4.5,abs(end-head))
 candidates=[]
 for k,v in s.items():
  if k==n or not k.startswith(('K/','P/')):continue
  C=bound(v)
  if sep(C,G)<1:candidates.append((gap(g,obj(v)),k))
 rows[n]={'head_y':head,'state':'Pollen-upstream access only','clashes':[r for r in sorted(candidates)if r[0]<0],'tested_pairs':len(candidates)}
(D/'service.json').write_text(json.dumps(rows,indent=2))
print(rows)
