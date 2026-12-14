"""Exact OEM wheel meshes for R62 against original retained chassis, rotor and shooter body."""
from pair_util57 import *
import build123d as b
from cadbank import mesh
wheel=b.import_brep('/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache/3632-4008-0048.brep')
c=wheel.bounding_box().center();wheel=wheel.moved(b.Location((-c.X,-c.Y,-c.Z)))
s=wheel.bounding_box().size
if s.X<20:wheel=wheel.rotate(b.Axis.Y,90)
elif s.Y<20:wheel=wheel.rotate(b.Axis.X,90)
v0,f0,missing=mesh(wheel,.12,.35)
bm=fcl.BVHModel();bm.beginModel(len(f0),len(v0));bm.addSubModel(v0.astype(float),f0);bm.endModel()
out={}
for tag,r in RADII.items():
 theta=(118. if tag=='Pollen' else 114.);phi=45.
 T=np.deg2rad(theta);P=np.deg2rad(phi)
 t=np.array([-np.cos(T),0,np.sin(T)]);w=np.array([np.sin(T),0,np.cos(T)])
 n=w*np.cos(P)+np.array([0.,1,0])*np.sin(P);m=np.cross(t,n)
 d=scene(v,tag);q=atlas({n:g for n,g in d.items()if stock_parts(n)},[-98,-111,150],[105,111,283])
 vv=alter(0.,169.,r,90.,0.,16.,7.2)
 first=[]
 for x in vv.values():
  first.append(('wheel',x['wheel']))
  first.append(('axle',cyl(x['at']+13.*x['axis'],x['axis'],4.66,24.)))
  first.append(('brg candidate Y21',cyl(x['at']+21.*x['axis'],x['axis'],7.5,5.)))
 C=[]
 for sign in (-1,1):
  x=np.array([7.,0.,200.])+sign*(r+24.-8.)*n;a=sign*m
  W=b.Plane(origin=tuple(x),z_dir=tuple(a)).location
  h=mat(W);Th=Ftr(h)
  objW=fcl.CollisionObject(bm,Th);P=points(v0,h);B=bb(P)
  gap0=sorted((gap(objW,ob(k,g)),k)for k,s,g in q if sep(B,s)<12)[:6]
  gap1=sorted((gap(objW,C),n)for n,(C,D0) in first)
  C.append(dict(sign=sign,actual_bounds=B.tolist(),closest_retained=gap0,first_pair_proxy=gap1,mesh_missing=missing))
 print(tag,C,flush=True);out[tag]=C
(U/'mixed66_audit.json').write_text(json.dumps(out,indent=2))
