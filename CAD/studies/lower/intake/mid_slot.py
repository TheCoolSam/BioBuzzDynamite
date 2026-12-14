"""Editable two-station diagonal slot coupon, independent of model build.
Full OEM wheels, generic gauge shaft/press retention/plates. HOLD, not CAD release.
"""
from pathlib import Path
import json, math, sys, os
import numpy as np
import build123d as bd
from OCP.gp import gp_Trsf
from OCP.TopLoc import TopLoc_Location
D=Path(__file__).resolve().parent
STORE=Path(os.environ.get('RAGNAR_STOCK','/opt/ragnar-workbench/staging/ragnar_9225_dec13/cache'))
OUT=Path('/opt/ragnar-workbench/staging/ragnar_native_lower_products');OUT.mkdir(exist_ok=True)
SUB={'Pollen':35.56,'Nectar':45.974}
X=np.array([1.,0.,0.])
CAST=bd.Shape.cast
def setup(p,ax):
 ax=np.asarray(ax,dtype=float);R=np.column_stack([X,ax,np.cross(X,ax)])
 t=gp_Trsf();t.SetValues(*np.column_stack([R,p]).ravel())
 return TopLoc_Location(t)
def pose(b,p,ax):
 S=bd.Compound.cast(b.wrapped.Moved(setup(p,ax)))
 return S
def oem(tag):
 f=STORE/(tag+'.brep')
 return bd.import_brep(str(f)) if f.is_file() else bd.import_step(str(STORE/(tag+'.step')))
def axial_cylinder(rad,length):
 return bd.Cylinder(rad,length,rotation=(-90,0,0))
def seat_plate(which):
 # 3.43 plate paired bores on 34 centers; bearing shoulder/keeper not assumed. Gauge only.
 # Two extra M4 clearance holes are stand attachment candidates, not registered chassis drill data.
 p=bd.Box(56,3.43,24)
 for dx in [-17,17]:
  p-=bd.Pos(dx,0,0)*axial_cylinder(7.0,10)
 for dx in [-23,23]:
  p-=bd.Pos(dx,0,-7.5)*axial_cylinder(2.2,10)
 assert p.is_valid and len(p.solids())==1
 return p
def one(size,zlabel):
 r=SUB[size];z,label=zlabel
 squeeze=7.2
 A=math.radians(64.)
 n=np.array([0,math.sin(A),math.cos(A)])
 m=np.array([0,math.cos(A),-math.sin(A)])
 wheel=oem('3632-4008-0032')
 bearing=oem('1611-0514-4008')
 bbo=bearing.bounding_box()
 bearing=bd.Pos(0,-(bbo.min.Y+bbo.max.Y)/2,0)*bearing
 all=[]
 records=[]
 def notice(name,p,bb):
  q=bb.bounding_box()
  records.append(dict(name=name,at=p.tolist(),bbox=[[q.min.X,q.min.Y,q.min.Z],[q.max.X,q.max.Y,q.max.Z]],volume=bb.volume))
  all.append(bb)
 for i in (-1,1):
  a=i*m
  c0=np.array([97.,0.,z])+i*(r+16.-squeeze)*n
  for k in ('inboard','outboard'):
   away=11. if k=='inboard' else 23.
   p=c0+away*a
   notice('plate_'+k+'_bank'+str(i),p,pose(seat_plate(i),p,a))
  for dx in (-17.,17.):
   w=c0+dx*X
   notice('OEM_Gecko_'+str(i)+'_'+str(dx),w,pose(wheel,w,a))
   for q in (11.,23.):
    seat=w+q*a
    notice('OEM_1611_'+str(i)+'_'+str(q)+'_'+str(dx),seat,pose(bearing,seat,a))
   # Bored 8 REX OEM dummy used only as shaft radial reserve, mount orientation from axle.
   c=w+14.5*a
   notice('axle_gauge_'+str(i)+'_'+str(dx),c,pose(axial_cylinder(4.66,44.),c,a))
 compound=bd.Compound(all)
 assert len(compound.solids())>=len(all)
 report={'nominal_size':size,'sampled_ball_center_z':z,'mode_label':label,'lower_envelope_minZ':min(a['bbox'][0][2]for a in records),'upper_envelope_maxZ':max(a['bbox'][1][2]for a in records),'components':records,
  'caveat':'Stock wheel and bearings original STEP; custom plates and axle are HOLD gauges. No pulley, assembly/access, rocket, load or release; contains intentional shaft/bearing and seat occupancy.'}
 (D/('mid_'+size+'.json')).write_text(json.dumps(report,indent=1)+'\n')
 # Native Build123d shape binary avoids very large duplicated STEP work and is regenerable from this editable source.
 target=OUT/('Ragnar-D29-'+size+'-HOLD.brep');bd.export_brep(compound,str(target))
 out=bd.import_brep(str(target))
 assert len(out.solids())==len(compound.solids())
 return [size,len(out.solids()),report['lower_envelope_minZ'],report['upper_envelope_maxZ'],str(target)]
if __name__=='__main__':
 for label,r in SUB.items():print(one(label,(r+7,'same centered ball in X/Y; mean height above ground +7.0')),flush=True)
