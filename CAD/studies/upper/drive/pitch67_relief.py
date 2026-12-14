"""Trim only the interfering U31 inlet guide, NOT a side-belt substitution and NOT a legacy H12 cutter.
Experimental non-load-bearing guide backup for R62, other hood parts still require redesign.
"""
from pair_util57 import *
import sys
sys.path.insert(0,'/opt/ragnar-workbench/ragnar_native_upper_dec13')
from u31_parts import rails
import build123d as b
from cadbank import mesh,box as cb
def B(o):
 vv,f,mi=mesh(o,.1,.32);m=fcl.BVHModel();m.beginModel(len(f),len(vv));m.addSubModel(vv.astype(float),f);m.endModel()
 return fcl.CollisionObject(m),bb(vv)
def ky(Q,k,r,w):
 return b.Plane(origin=tuple(Q['at']+Q['axis']*k),z_dir=tuple(Q['axis'])).location*b.Cylinder(r,w)
out={}
for tag,r in RADII.items():
 th=118. if tag=='Pollen' else 114.
 q=alter(7.,200.,r,th,45.,24.,8.)
 n=rails(tag,0.)
 s=n['inlet_-1'];v=q[-1]
 # Inflate rolling and shaft envelopes by 2.5 mm; remove only from non-load-bearing inlet body.
 relieved=s-ky(v,0,26.5,21.)-ky(v,14,7.16,31.)-ky(v,24,10.,10.)
 if not hasattr(relieved,"is_valid"):relieved=b.Compound(children=list(relieved))
 assert relieved.is_valid
 bs=s.volume;E=[]
 for z in (0.,):
  mn=99.
  for k in b.Compound(relieved.solids()).solids():
   O,W=B(k)
   for k0,A in v.items():
    if k0 in ('wheel','axle','brg'):mn=min(mn,gap(O,A[0]))
  E.append(mn)
 cont=relieved.volume/bs
 b.export_brep(relieved,str(U/f'R67-{tag}-relieved-inlet-HOLD.brep'))
 out[tag]=dict(volume_fraction_remaining=cont,retained_solids=len(relieved.solids()),moving_clear_mm=E,initial_volume=bs,residual=b.Compound(relieved.solids()).volume)
 print(tag,out[tag],flush=True)
(U/'pitch67_relief.json').write_text(json.dumps(out,indent=2))
