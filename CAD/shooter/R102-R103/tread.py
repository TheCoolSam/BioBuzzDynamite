from rig import *
from pathlib import Path
import build123d as b
D=Path(__file__).parent
route=json.loads((D/'contact2.json').read_text())[2][-1]
out={}
for mi,mode in enumerate(('Pollen','Nectar')):
 C=b.import_brep(str(D/f'R102-{mode}-SHORTCAP-HOLD.brep'))
 W=[]
 for s in C.solids():
  B=box(s)
  if min(B[1]-B[0])<8:continue
  if s.volume<1800:continue
  v,f,_=mesh(s,.55,.60);m=fcl.BVHModel();m.beginModel(len(f),len(v));m.addSubModel(v.astype(float),f);m.endModel()
  W.append(fcl.CollisionObject(m))
 assert len(W)==2,(mode,len(W))
 pts=[]
 for i,(x,z) in enumerate(route[mi][-1]):
  row=[]
  for y in (-.6,0.,.6):
   O=fcl.CollisionObject(fcl.Sphere(.01),fcl.Transform(np.array([x,y,z])))
   d=max(gap(O,w)+.01 for w in W)
   row.append((35.56 if mi==0 else 45.974)-d)
  pts.append([i,x,z,min(row)])
 print(mode,len(W),'turnover-start and remainder',min(pts[24:],key=lambda q:q[-1]),'entry',pts[24],flush=True)
 out[mode]=pts
(D/'tread.json').write_text(json.dumps(out,indent=2))
