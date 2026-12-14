"""R52 exact OEM 16T/16T timing wheels, standard 120-mm nominal loop. Actual cheek/guide CAD, HOLD."""
import json,sys,math
from pathlib import Path
import numpy as np,build123d as b
sys.path.insert(0,'/opt/ragnar-workbench/staging/ragnar_9225_dec13')
from cadbank import box as bounds
D=Path(__file__).parent
cache=Path('/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache')
drive=b.import_brep(str(cache/'3417-4008-0016.brep')).rotate(b.Axis.Y,90)
B=b.import_brep(str(cache/'1611-0514-4008.brep')).rotate(b.Axis.Z,-90)
bb=B.bounding_box().center()
B=B.moved(b.Location((-bb.X,-bb.Y,-bb.Z)))
Rs={'Pollen':35.56,'Nectar':45.974}
def cy(c,axis,r,L):return b.Plane(origin=tuple(c),z_dir=tuple(axis)).location*b.Cylinder(r,L)
H=134.585;L=114.585;X0=19.;G=115.4
def belt(y):
 def form(r,wide):
  return cy((0,y,H),(1,0,0),r,wide)+cy((0,y,L),(1,0,0),r,wide)+b.Pos(0,y,(H+L)/2)*b.Box(wide,2*r,H-L)
 return form(14.415,9.)-form(11.47,10.)
def cheek(sg,y,s):
 xc=sg*X0
 part=b.Pos(xc,y+s*4.,(H+L)/2)*b.Box(3.43,14.,34.)
 part+=cy([xc,y,H],[1,0,0],9.2,3.43)
 part+=cy([xc,y,L],[1,0,0],9.2,3.43)
 part+=cy([xc,y+s*10,G],[0,1,0],5.,10.)
 # Seats are geometric 14 mm and must be qualified on real material; no printing prescription.
 part-=cy([xc,y,H],[1,0,0],7.,7.)
 part-=cy([xc,y,L],[1,0,0],7.,7.)
 part-=cy([xc,y+s*10,G],[0,1,0],3.05,15.)
 return part
kk={}
for tag,r in Rs.items():
 yy=r-6.5+14.415
 rows=[]
 for s in (-1,1):
  y=s*yy
  for z in (H,L):
   d=b.Pos(0,y,z)*drive;d.label=f'{s} OEM 3417-4008-0016';d.color=b.Color('#8499b6');rows.append(d)
   a=cy([0,y,z],[1,0,0],4.66,50.);a.label='REX shaft envelope';rows.append(a)
   for ss in (-1,1):
    j=b.Pos(ss*X0,y,z)*B;j.label='OEM 1611 flange bearing';j.color=b.Color('#8ea1b9');rows.append(j)
  j=belt(y);j.label='120-5M-9 pitch and backing envelope; no detailed teeth';j.color=b.Color('#d9ad58');rows.append(j)
  for ss in (-1,1):
   p=cheek(ss,y,s)
   assert p.is_valid and len(p.solids())==1
   p.label=f'{s}/{ss} one-body guide cheek mockup';p.color=b.Color('#4eb7b1');rows.append(p)
   pos=np.mean(list(Rs.values()))-6.5+14.415+10
   rod=cy([ss*X0,s*pos,G],[0,1,0],3.,24.414);rod.label='Fixed Y guide rod clearance';rows.append(rod)
 C=b.Compound(children=rows)
 f=D/f'R52-{tag}-centered-throat-HOLD.brep';b.export_brep(C,str(f))
 fresh=b.import_brep(str(f))
 err=float(abs(bounds(C)-bounds(fresh)).max())
 kk[tag]=dict(placements=len(rows),solids=len(fresh.solids()),roundtrip_box_error_mm=err,bounds=bounds(fresh).tolist())
 print(tag,kk[tag],flush=True)
(D/'fixed52_cad.json').write_text(json.dumps(kk,indent=2))
