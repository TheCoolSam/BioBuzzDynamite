"""R62 local CAD evidence. Nominal staged ball control only; no full robot or magazine release."""
import json,sys,math
from pathlib import Path
import numpy as np,build123d as b
D=Path(__file__).parent
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from cadbank import box as bounds
p='/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache/3632-4008-0048.brep'
wheel=b.import_brep(p)
c=wheel.bounding_box().center()
wheel=wheel.moved(b.Location((-c.X,-c.Y,-c.Z)))
s=wheel.bounding_box().size
if s.X<20:wheel=wheel.rotate(b.Axis.Y,90)
elif s.Y<20:wheel=wheel.rotate(b.Axis.X,90)
assert wheel.bounding_box().size.Z<22
def cyl(p,a,r,w):return b.Plane(origin=tuple(p),z_dir=tuple(a)).location*b.Cylinder(r,w)
for tag,r,theta in [('Pollen',35.56,118.),('Nectar',45.974,114.)]:
 C=b.import_brep(str(D/f'R56-{tag}-first-contact-with-throat-HOLD.brep'))
 yaw=math.radians(theta); phi=math.pi/4
 t=np.array([-math.cos(yaw),0,math.sin(yaw)]);w=np.array([math.sin(yaw),0,math.cos(yaw)])
 n=w*math.cos(phi)+np.array([0.,1.,0.])*math.sin(phi);m=np.cross(t,n)
 extra=[]
 for s in (-1,1):
  x=np.array([7,0,200])+s*(r+24-8)*n;a=s*m
  W=b.Plane(origin=tuple(x),z_dir=tuple(a)).location*wheel;W.label='OEM 48mm Gecko transfer roller';W.color=b.Color('#e2a55b')
  extra.append(W);extra.append(cyl(x+14*a,a,4.66,26));extra.append(cyl(x+24*a,a,7.5,5))
 J=b.Compound(children=[C]+extra)
 b.export_brep(J,str(D/f'R62-{tag}-mixed-pairs-HOLD.brep'))
 print(tag,bounds(J).tolist(),flush=True)
