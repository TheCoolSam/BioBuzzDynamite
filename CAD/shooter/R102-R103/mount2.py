from assembly98 import Joined,cylinder
from rig import *
from pathlib import Path
import build123d as b
D=Path(__file__).parent
A=Joined()
def pad(x,y,z,a,c,d):return b.Pos(x,y,z)*b.Box(a,c,d)
def arm(y):
 # R102 bearing bridge for fixed Pollen fit first. The +7.5 mm Nectar displacement requires
 # different brackets or one positively retained selector. Do not label as an actuated solution.
 a=np.array([-np.sin(np.deg2rad(55)),0.,np.cos(np.deg2rad(55))])
 c=np.array([10.,y,217.])+a*23.
 u=np.sign(y)
 # Counterbore on the exact axle, with keeper lip left out for visibility: seat hardware pending.
 seat=cylinder(c,a,11.,6.)-cylinder(c,a,7.55,8.)
 # Flat cheek bridge on Y plane, stock bolt reference at X35/Z163.43 and X35/Z187.43.
 stations=[(-18.,234.),(10.,234.),(44.,194.),(44.,155.),(24.,155.),(24.,180.),(-18.,214.)]
 w=b.Wire.make_polygon([(x,u*79.43,z)for x,z in stations],close=True)
 p=b.Solid.extrude(b.Face(w),(0,u*3.43,0))
 for z in (163.43,187.43):p-=cylinder([35.,u*81.145,z],[0,1,0],2.2,8.)
 # Rectangular tie from bearing boss back to flat side stay, no attempt to install axle through tower wall.
 tie=pad(c[0],(y+u*81.14)/2,c[2]-6,16.,abs(81.14-abs(y))+3,8.)
 return [seat,p,tie]
p=[e for y in (-47.5,47.5) for e in arm(y)]
assert all(k.is_valid for k in p)
C=b.Compound(children=p);b.export_brep(C,str(D/'R103-mount-outboard-HOLD.brep'))
b.export_step(C,str(D/'R103-mount-outboard-HOLD.step'))
G=A.group('Pollen',-20.,0.)
keep={n:g for k in ('frame','tower','hood') for n,g in G[k].items()}
O={}
for i,o in enumerate(p):
 v,f,_=mesh(o,.16,.35);m=fcl.BVHModel();m.beginModel(len(f),len(v));m.addSubModel(v.astype(float),f);m.endModel();q=fcl.CollisionObject(m);bs=bb(v)
 hits=[]
 for n,g in keep.items():
  if sep(bs,bound(g))<=1:
   d=gap(q,obj(g))
   if d<0:hits.append(n)
 O[i]=hits
print(O,flush=True)
(D/'mount2.json').write_text(json.dumps(O,indent=2))
