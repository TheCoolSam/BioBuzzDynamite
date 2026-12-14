"""Confirm actual wheel surface contact with represented vertical P4 ball trajectory."""
from pathlib import Path
from rig import *
import numpy as np, build123d as b
D=Path(__file__).parent
R=[]
for diam in (96,120):
 s=b.import_brep(str(D/f'Rhino{diam}.brep'))
 a,f,_=mesh(s,.15,.35)
 m=fcl.BVHModel();m.beginModel(len(f),len(a));m.addSubModel(a.astype(float),f);m.endModel()
 for x in ((90,78,74,72)if diam==96 else (90,87)):
  obj=[fcl.CollisionObject(m,Ftr(T(x,0.,248.)@X(ang)))for ang in (-90,90)]
  for name,r in [('Pollen',35.56),('Nectar',45.974)]:
   ztop=182.5+r
   for y in (-1.,0.,1.):
    rows=[]
    zs=list(np.arange(ztop-22.,ztop,.25))+[ztop]
    for z in zs:
     c=fcl.CollisionObject(fcl.Sphere(r),fcl.Transform(np.array([0.,y,float(z)])))
     q=[gap(c,o)for o in obj];rows.append((float(z),q))
    R.append(dict(diam=diam,x=x,mode=name,y=y,top=rows[-1],last_precontact=[z for z,q in rows if min(q)>0][-1:] ,bilateral_contact_count=sum(max(q)<0 for z,q in rows)))
for a in R:
 if a['y']==0:print(a,flush=True)
(D/'contact_mesh.json').write_text(json.dumps(R,indent=2))
