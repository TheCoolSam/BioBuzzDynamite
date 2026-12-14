"""Under-study U31 guide rail bodies, not the side-belt drive, screened as a candidate replacement to conflicting H12 parts."""
from pair_util57 import *
import sys
sys.path.insert(0,'/opt/ragnar-workbench/ragnar_native_upper_dec13')
from u31_parts import rails
from cadbank import mesh
def model(x):
 u,f,z=mesh(x,.10,.35);m=fcl.BVHModel();m.beginModel(len(f),len(u));m.addSubModel(u.astype(float),f);m.endModel()
 return fcl.CollisionObject(m),bb(u),z
out={}
for tag,r in RADII.items():
 R=[(-20.,rails(tag,-20.)),(0.,rails(tag,0.)),(20.,rails(tag,20.))]
 theta=118. if tag=='Pollen'else 114.
 X=alter(0,169,r,90,0,16.,7.2);Y=alter(7,200,r,theta,45.,24.,8.)
 parts=[(f'{g}/{side}/{k}',o)for g,s in (('first',X),('second',Y))for side,v0 in s.items()for k,o in v0.items()if k in ('wheel','axle','brg')]
 z=np.arange(147.,(212.5 if tag=='Pollen'else 207.5)+.01,.1)
 xx=np.interp(z,[147.,170.,188.,201.,z[-1]],[0.,0.,0.,4.,16. if tag=='Pollen'else 7.])
 for p,rails_ in R:
  mm={n:model(k)for n,k in rails_.items()};got={}
  for k,(o,B) in parts:
   for n,(f,b,m) in mm.items():
    if sep(b,B)>3.:continue
    e=gap(o,f)
    if e<2:got[f'{k}/{n}']=e
  # Nominal contact exposure near the inlet track must be reviewed so lateral guides don't scrub the game pieces.
  rball=[(q,float(X),float(Z),gap(o,fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(np.array([X,0,Z])))))for X,Z in zip(xx[::3],z[::3])for q,(o,B,m) in mm.items()if np.linalg.norm(np.maximum(0,np.maximum(B[0]-[X,0,Z],[X,0,Z]-B[1])))<r+1]
  out[f'{tag}/{p}']=dict(part_clashes=got,ball_center_overlap_count=sum(w[-1]<0 for w in rball),ball_contact_probe_ends=rball[:1]+rball[-1:])
  print(tag,p,out[f'{tag}/{p}'],flush=True)
(U/'pitch65_rail.json').write_text(json.dumps(out,indent=2))
