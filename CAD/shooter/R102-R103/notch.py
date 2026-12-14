from assembly98 import Joined,cylinder
from rig import *
from pathlib import Path
import build123d as b
D=Path(__file__).parent; A=Joined()
route=json.loads((D/'contact2.json').read_text())[2][-1]
def capsule(a,k,r):
 d=k-a;l=np.linalg.norm(d);p=(a+k)/2
 return (b.Pos(*a)*b.Sphere(r)).fuse(b.Pos(*k)*b.Sphere(r),cylinder(p,d/l,r,l))
sets={}; out={}
for side in (-1,1):
  key=f'H/Outlet_{side}';src=A.group('Pollen',-20.,0.)['hood'][key];S=A.masters[src['key']]
  for mi,mode in enumerate(('Pollen','Nectar')):
   R=35.56 if mi==0 else 45.974
   e=A.group(mode,-20.,0.)['hood'][key];H=np.linalg.inv(mat(e['T']))
   rows=np.array(route[mi][-1]);w=np.c_[rows[:,0],np.zeros(len(rows)),rows[:,1],np.ones(len(rows))]
   u=(w@H.T)[:,:3]
   # Sweep approach and forward motion. +1 nominal running reserve, not an FDM qualification.
   sets[mode]=capsule(u[0],u[24],R+1).fuse(capsule(u[24],u[-1],R+1))
  n=S.cut(*sets.values())
  print(side,S.volume,n.volume,len(n.solids()),n.is_valid,flush=True)
  if not n.is_valid or len(n.solids())!=1:continue
  o=mv(n,src['T']);f=D/f'R103-rear-outlet-{side}-HOLD.brep';b.export_brep(o,str(f))
  out[side]=dict(old_volume=S.volume,remaining=n.volume,bbox=box(o).tolist(),cut_intersections={k:sum(g.volume for g in (n.intersect(t).solids() if n.intersect(t) is not None else [])) for k,t in sets.items()})
(D/'notch.json').write_text(json.dumps(out,indent=2))
