from assembly98 import Joined
import build123d as b
from rig import *
from pathlib import Path
D=Path(__file__).parent;A=Joined(); route=json.loads((D/'contact2.json').read_text())[2][-1]
ms={}
for side in (-1,1):
 n=f'H/Outlet_{side}';t=A.group('Pollen',-20.,0.)['hood'][n]['T'];S=b.import_brep(str(D/f'R103-rear-outlet-{side}-HOLD.brep'))
 G=mv(S,np.linalg.inv(mat(t)))
 xyz,f,_=mesh(G,.10,.34);h=fcl.BVHModel();h.beginModel(len(f),len(xyz));h.addSubModel(xyz.astype(float),f);h.endModel()
 ms[n]=(h, G.volume)
out={}
for mi,mode in enumerate(('Pollen','Nectar')):
 hist=[]
 for pitch in np.arange(-20.,20.01,2.5):
  g=A.group(mode,float(pitch),0.)['hood']
  vv={n:fcl.CollisionObject(h,Ftr(g[n]['T']))for n,(h,vol) in ms.items()}
  a=np.array(route[mi][-1]);r=35.56 if mi==0 else 45.974
  closest=min([(gap(fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(np.array([x,0,z]))),o),i,n) for n,o in vv.items() for i,(x,z) in enumerate(a)])
  hist.append((float(pitch),*closest))
 out[mode]=hist
 print(mode,min(hist,key=lambda a:a[1]),flush=True)
(D/'recheck.json').write_text(json.dumps(out,indent=2))
