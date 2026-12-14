"""D35 flat roller drive coupon, not a cut release. Vendor 20T teeth are represented by an envelope."""
import math,json,sys
from pathlib import Path
import numpy as np,build123d as b
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from cadbank import mv,box,mesh
D=Path(__file__).parent
C=Path('/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache')
def shift(o,v):return o.moved(b.Location(v))
def center(s):
 p=s.bounding_box().center()
 return shift(s,(-p.X,-p.Y,-p.Z))
gear24=center(b.import_step('/opt/ragnar-workbench/staging/ragnar_native_lower_products/gears/2303-4008-0024 assembly.STEP'))
wheel=center(b.import_brep(str(C/'3632-4008-0032.brep'))).rotate(b.Axis.X,90)
# Bearing begins along +Y in the vendor; align center in local Z.
bearing=center(b.import_brep(str(C/'1611-0514-4008.brep'))).rotate(b.Axis.X,90)
op=math.sqrt(17.6**2-17**2)
S=(110,144,178)
I=(127,161)
opts=[]
def face(a):
 # local XY (ball length, offset of idler from gear line); Z follows shaft.
 f=b.Pos(0,-2.75,0)*b.Box(86,26,3.43)
 for x,y in [*((e-144,0) for e in S),*((e-144,-op) for e in I)]:
  f=f-b.Pos(x,y,0)*b.Cylinder(7,5)
 for x in I:
  f=f-b.Pos(x-144,6.5,0)*b.Cylinder(2.2,5)
 return f
def tagged(a,label,color,pose,parts):
 a=mv(a,pose);a.label=label;a.color=b.Color(color);parts.append(a)
cube=b.Cylinder(4.66,47)
stub=b.Cylinder(4.66,25)
mock=b.Cylinder(8.8,14)-b.Cylinder(4.66,20)
rail=face(None)
for tag,r in [('Pollen',35.56),('Nectar',45.974)]:
 parts=[]
 for s in (-1,1):
  phi=math.radians(68);N=np.array([0.,math.sin(phi),math.cos(phi)]);M=np.array([0.,math.cos(phi),-math.sin(phi)])
  a=s*M;k=-s*N
  T=np.eye(4);T[:3,:3]=np.column_stack(([1,0,0],k,a))
  A=np.array([144,0,r+7])+s*(r+16-7.2)*N
  def part(a_,label,col,x,p,h):
   T2=T.copy();T2[:3,3]=A+(x-144)*T[:,0][:3]+p*k+h*a
   tagged(a_,label,col,T2,parts)
  for x in S:
   part(wheel,'OEM 32 mm wheel','#657686',x,0,0)
   part(gear24,'OEM 24T main spur','#9cabbd',x,0,32)
   part(cube,'REX shaft clearance','#536477',x,0,20.5)
   part(bearing,'OEM 1611 inner bearing','#bbc5d0',x,0,21)
   part(bearing,'OEM 1611 outer bearing','#bbc5d0',x,0,43)
  for x in I:
   part(mock,'20T outer envelope only','#d7aa58',x,-op,32)
   part(stub,'Idler REX clearance','#536477',x,-op,32)
   part(bearing,'OEM 1611 inner bearing','#bbc5d0',x,-op,21)
   part(bearing,'OEM 1611 outer bearing','#bbc5d0',x,-op,43)
  for h in (21,43):part(rail,'Drilled support plate, unqualified seats','#368991',144,0,h)
 c=b.Compound(children=parts)
 metric=dict(mode=tag,placements=len(parts),solids=len(c.solids()),bounds=box(c).tolist(),rail_volume=rail.volume,valid_shapes=all(x.is_valid for x in parts))
 assert metric['valid_shapes']
 print(metric,flush=True);opts.append(metric)
 b.export_brep(c,str(D/f'D35-coupon-{tag}-HOLD.brep'))
(D/'coupon.json').write_text(json.dumps(dict(cases=opts,warning='Mid-span geometric cassette. No rigid mount, physical bearing tolerances, final idler, retention, force or motor drive. Asymmetric 26 mm rail is tested separately from 22–24 mm envelope.'),indent=2))
